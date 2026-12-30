// SPDX-License-Identifier: GPL-2.0-only
/*
 * AS1630 (Kylin630) SLIC SPI probe driver for ZTE G7615AV5.
 *
 * Debug-only: a spi_driver bound to "saisi,as1630" that exposes /proc/as1630
 *          rd <reg>          read 8-bit register  (60 reg 00)
 *          wr <reg> <val>    write 8-bit register (20 reg val)
 *          rr <addr>         read 32-bit RAM
 *          rw <addr> <val>   write 32-bit RAM
 *          reset             toggle reset-gpios if present
 *          clear             clear the output buffer
 * Register/RAM protocol from vendor usrline_sai.ko (see G7615AV5-VoipRE docs/reverse/04).
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/printk.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define AS1630_CMD_READ		0x60
#define AS1630_CMD_WRITE	0x20

struct as1630 {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct mutex lock;
	char out[8192];
	size_t out_len;
};

static void as1630_emit(struct as1630 *a, const char *fmt, ...)
{
	va_list ap;
	int n;

	if (a->out_len >= sizeof(a->out) - 1)
		return;
	va_start(ap, fmt);
	n = vscnprintf(a->out + a->out_len, sizeof(a->out) - a->out_len, fmt, ap);
	va_end(ap);
	if (n > 0)
		a->out_len += n;
}

static int as1630_reg_read(struct as1630 *a, u8 reg, u8 *val)
{
	u8 tx0 = AS1630_CMD_READ, tx1 = reg, tx2 = 0, rx2 = 0;
	struct spi_transfer x[3] = {
		{ .tx_buf = &tx0, .len = 1, .delay.value = 10, .delay.unit = SPI_DELAY_UNIT_USECS },
		{ .tx_buf = &tx1, .len = 1, .delay.value = 10, .delay.unit = SPI_DELAY_UNIT_USECS },
		{ .tx_buf = &tx2, .rx_buf = &rx2, .len = 1 },
	};
	struct spi_message m;
	int ret;

	spi_message_init(&m);
	spi_message_add_tail(&x[0], &m);
	spi_message_add_tail(&x[1], &m);
	spi_message_add_tail(&x[2], &m);
	ret = spi_sync(a->spi, &m);
	if (!ret)
		*val = rx2;
	return ret;
}

static int as1630_reg_write(struct as1630 *a, u8 reg, u8 val)
{
	u8 tx0 = AS1630_CMD_WRITE, tx1 = reg, tx2 = val;
	struct spi_transfer x[3] = {
		{ .tx_buf = &tx0, .len = 1, .delay.value = 10, .delay.unit = SPI_DELAY_UNIT_USECS },
		{ .tx_buf = &tx1, .len = 1, .delay.value = 10, .delay.unit = SPI_DELAY_UNIT_USECS },
		{ .tx_buf = &tx2, .len = 1 },
	};
	struct spi_message m;

	spi_message_init(&m);
	spi_message_add_tail(&x[0], &m);
	spi_message_add_tail(&x[1], &m);
	spi_message_add_tail(&x[2], &m);
	return spi_sync(a->spi, &m);
}

/* poll reg 0x50 until (v >> 4) == want, up to 200 times */
static int as1630_wait_status(struct as1630 *a, u8 want)
{
	int i;
	u8 v = 0;

	for (i = 0; i < 200; i++) {
		if (as1630_reg_read(a, 0x50, &v))
			return -EIO;
		if ((v >> 4) == want)
			return 0;
		udelay(50);
	}
	return -ETIMEDOUT;
}

static int as1630_ram_read(struct as1630 *a, u32 addr, u32 *val)
{
	u8 b[4];
	int i, ret;

	ret = as1630_wait_status(a, 0xa);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++)
		if (as1630_reg_write(a, 0x48 + i, (addr >> (8 * i)) & 0xff))
			return -EIO;
	if (as1630_reg_write(a, 0x50, 0xa8))
		return -EIO;
	ret = as1630_wait_status(a, 0x9);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++)
		if (as1630_reg_read(a, 0x60 + i, &b[i]))
			return -EIO;
	*val = ((u32)b[0] << 24) | ((u32)b[1] << 16) | ((u32)b[2] << 8) | b[3];
	as1630_reg_write(a, 0x50, 0x90);
	return 0;
}

static int as1630_ram_write(struct as1630 *a, u32 addr, u32 val)
{
	u8 b[4];
	int i, ret;

	ret = as1630_wait_status(a, 0xa);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++)
		if (as1630_reg_write(a, 0x48 + i, (addr >> (8 * i)) & 0xff))
			return -EIO;
	for (i = 0; i < 4; i++)
		if (as1630_reg_write(a, 0x60 + i, (val >> (24 - 8 * i)) & 0xff))
			return -EIO;
	if (as1630_reg_write(a, 0x50, 0xa9))
		return -EIO;
	ret = as1630_wait_status(a, 0xa);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++)
		if (as1630_reg_read(a, 0x60 + i, &b[i]))
			return -EIO;
	as1630_reg_write(a, 0x50, 0x90);
	return 0;
}

static int as1630_do_reset(struct as1630 *a)
{
	if (!a->reset)
		return -ENODEV;
	gpiod_set_value_cansleep(a->reset, 0);
	msleep(5);
	gpiod_set_value_cansleep(a->reset, 1);
	msleep(5);
	return 0;
}

static int as1630_parse_and_run(struct as1630 *a, char *input)
{
	char *argv[4];
	char *p = input;
	int argc = 0, ret;
	unsigned int reg, val, addr;

	while (argc < 4 && (argv[argc] = strsep(&p, " \t\n\r")))
		if (*argv[argc])
			argc++;

	if (argc == 0)
		return -EINVAL;
	if (!strcmp(argv[0], "clear")) {
		a->out_len = 0;
		return 0;
	}
	if (!strcmp(argv[0], "reset")) {
		ret = as1630_do_reset(a);
		as1630_emit(a, "reset: %d\n", ret);
		return 0;
	}
	if (!strcmp(argv[0], "rd") && argc >= 2) {
		u8 v;
		kstrtouint(argv[1], 0, &reg);
		ret = as1630_reg_read(a, reg, &v);
		as1630_emit(a, "rd %02x = %02x (ret %d)\n", reg, v, ret);
		return 0;
	}
	if (!strcmp(argv[0], "wr") && argc >= 3) {
		kstrtouint(argv[1], 0, &reg);
		kstrtouint(argv[2], 0, &val);
		ret = as1630_reg_write(a, reg, val);
		as1630_emit(a, "wr %02x <- %02x (ret %d)\n", reg, val, ret);
		return 0;
	}
	if (!strcmp(argv[0], "rr") && argc >= 2) {
		u32 v = 0;
		kstrtouint(argv[1], 0, &addr);
		ret = as1630_ram_read(a, addr, &v);
		as1630_emit(a, "rr %08x = %08x (ret %d)\n", addr, v, ret);
		return 0;
	}
	if (!strcmp(argv[0], "rw") && argc >= 3) {
		kstrtouint(argv[1], 0, &addr);
		kstrtouint(argv[2], 0, &val);
		ret = as1630_ram_write(a, addr, val);
		as1630_emit(a, "rw %08x <- %08x (ret %d)\n", addr, val, ret);
		return 0;
	}
	as1630_emit(a, "usage: rd <reg> | wr <reg> <val> | rr <addr> | rw <addr> <val> | reset | clear\n");
	return 0;
}

static ssize_t as1630_proc_read(struct file *f, char __user *buf, size_t len, loff_t *ppos)
{
	struct as1630 *a = pde_data(file_inode(f));
	size_t n;

	mutex_lock(&a->lock);
	if (*ppos >= a->out_len) {
		mutex_unlock(&a->lock);
		return 0;
	}
	n = min(len, a->out_len - *ppos);
	if (copy_to_user(buf, a->out + *ppos, n)) {
		mutex_unlock(&a->lock);
		return -EFAULT;
	}
	*ppos += n;
	mutex_unlock(&a->lock);
	return n;
}

static ssize_t as1630_proc_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
	struct as1630 *a = pde_data(file_inode(f));
	char *tmp;
	int ret;

	if (len > 200)
		len = 200;
	tmp = memdup_user_nul(buf, len);
	if (IS_ERR(tmp))
		return PTR_ERR(tmp);
	mutex_lock(&a->lock);
	ret = as1630_parse_and_run(a, tmp);
	mutex_unlock(&a->lock);
	kfree(tmp);
	return ret ? ret : len;
}

static const struct proc_ops as1630_proc_ops = {
	.proc_read = as1630_proc_read,
	.proc_write = as1630_proc_write,
};

static int as1630_probe(struct spi_device *spi)
{
	struct as1630 *a;
	struct proc_dir_entry *de;

	a = devm_kzalloc(&spi->dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->spi = spi;
	mutex_init(&a->lock);
	a->reset = devm_gpiod_get_optional(&spi->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(a->reset))
		a->reset = NULL;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;

	de = proc_create_data("as1630", 0666, NULL, &as1630_proc_ops, a);
	if (!de)
		return -ENOMEM;
	as1630_emit(a, "as1630 probe: spi=%s mode=%d speed=%d reset=%s\n",
		    dev_name(&spi->dev), spi->mode, spi->max_speed_hz,
		    a->reset ? "yes" : "no");
	dev_info(&spi->dev, "as1630 probe ok (%s)\n", dev_name(&spi->dev));
	return 0;
}

static void as1630_remove(struct spi_device *spi)
{
	remove_proc_entry("as1630", NULL);
}

static const struct of_device_id as1630_of_match[] = {
	{ .compatible = "saisi,as1630" },
	{ }
};
MODULE_DEVICE_TABLE(of, as1630_of_match);

static struct spi_driver as1630_driver = {
	.driver = {
		.name = "as1630",
		.of_match_table = as1630_of_match,
	},
	.probe = as1630_probe,
	.remove = as1630_remove,
};
module_spi_driver(as1630_driver);

MODULE_DESCRIPTION("AS1630 SLIC SPI probe (debug)");
MODULE_LICENSE("GPL");
