// SPDX-License-Identifier: GPL-2.0
/*
 * catapult: Linux glue for the Catapult v3 "Longs Peak" card running our own Arria 10 bitstreams (PCI 1172:ca7a).
 * It exposes the Avalon I2C master(s) in the bitstream as Linux I2C adapters (so the standard sensor drivers and
 * i2c-dev can use them) and the FPGA's temperature sensing diode as a hwmon device.
 * Which blocks exist depends on the bitstream, selected by the PCI subsystem device ID:
 *   0x0002 telemetry: I2C bus 2 (sensors) at BAR0+0x100, I2C bus 1 (retimer/QSFP) at +0x200, die temperature at +0x60
 *   0x0007 qsfp40am:  I2C bus 2 (sensors) at BAR0+0x300, I2C bus 1 (retimer/QSFP) at +0x200, die temperature at +0x180
 *   0x0009 nic40am:   same map, qsfp40am revision on the NIC lanes
 *   0x000A bitw:      same map, bump-in-the-wire (both links)
 *   0x0005 qsfp40, 0x0006 qsfp40am: I2C bus 1 at +0x200
 *   0x0030 ddr4:      I2C bus 2 (sensors) at +0x100, die temperature at +0x60
 * Userspace keeps mmap access to BAR0 (sysfs resource0); only the I2C cores should not be driven from both sides.
 */
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/i2c.h>
#include <linux/hwmon.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/io.h>

#define DRV_NAME "catapult"
#define MAGIC_OFF 0x10
#define MAGIC_VAL 0xCA7A0001u
#define SYSID_OFF 0x40

/* Avalon I2C master CSR, 32-bit word offsets */
#define I2C_TFR_CMD   0x00
#define I2C_RX_DATA   0x04
#define I2C_CTRL      0x08
#define I2C_ISER      0x0C
#define I2C_ISR       0x10
#define I2C_STATUS    0x14
#define I2C_TFR_LVL   0x18
#define I2C_RX_LVL    0x1C
#define I2C_SCL_LOW   0x20
#define I2C_SCL_HIGH  0x24
#define I2C_SDA_HOLD  0x28
#define CMD_STA  BIT(9)
#define CMD_STO  BIT(8)
#define ISR_NACK BIT(2)
#define ISR_ARB  BIT(3)
#define ISR_RXOV BIT(4)
#define ISR_ERR  (ISR_NACK | ISR_ARB | ISR_RXOV)
#define FIFO_DEPTH 16

struct cat_i2c {
	struct i2c_adapter adap;
	void __iomem *regs;
	const char *label;
};

struct cat_layout {
	const char *name;
	unsigned int i2c_off[2];	/* 0 = absent */
	const char *i2c_label[2];
	unsigned int tsd_off;		/* 0 = absent */
	unsigned int i2c_clk_hz;	/* clock of the Avalon I2C cores */
	const char *client_type;	/* instantiated on i2c core 0 */
	unsigned short client_addr;
};

static const struct cat_layout layout_telemetry = {
	.name = "telemetry", .i2c_off = { 0x100, 0x200 }, .i2c_label = { "bus 2 sensors", "bus 1 retimer/QSFP" },
	.tsd_off = 0x60, .client_type = "tmp411", .client_addr = 0x4c, .i2c_clk_hz = 250000000,
};
static const struct cat_layout layout_qsfp40am = {
	.name = "qsfp40am", .i2c_off = { 0x300, 0x200 }, .i2c_label = { "bus 2 sensors", "bus 1 retimer/QSFP" },
	.tsd_off = 0x180, .client_type = "tmp411", .client_addr = 0x4c, .i2c_clk_hz = 100000000,
};
static const struct cat_layout layout_nic40am = {	/* qsfp40am revision on the NIC lanes: same register map */
	.name = "nic40am", .i2c_off = { 0x300, 0x200 }, .i2c_label = { "bus 2 sensors", "bus 1 retimer/QSFP" },
	.tsd_off = 0x180, .client_type = "tmp411", .client_addr = 0x4c, .i2c_clk_hz = 100000000,
};
static const struct cat_layout layout_bitw = {		/* bump-in-the-wire: same sensor map as qsfp40am */
	.name = "bitw", .i2c_off = { 0x300, 0x200 }, .i2c_label = { "bus 2 sensors", "bus 1 retimer/QSFP" },
	.tsd_off = 0x180, .client_type = "tmp411", .client_addr = 0x4c, .i2c_clk_hz = 100000000,
};
static const struct cat_layout layout_ddr4 = {		/* DDR4 bring-up: sensors as in telemetry, no bus 1 */
	.name = "ddr4", .i2c_off = { 0x100, 0 }, .i2c_label = { "bus 2 sensors", NULL },
	.tsd_off = 0x60, .client_type = "tmp411", .client_addr = 0x4c, .i2c_clk_hz = 250000000,
};
static const struct cat_layout layout_qsfp = {
	.name = "qsfp40", .i2c_off = { 0x200, 0 }, .i2c_label = { "bus 1 retimer/QSFP", NULL }, .i2c_clk_hz = 250000000,
};

struct cat_dev {
	struct pci_dev *pdev;
	void __iomem *bar;
	const struct cat_layout *lay;
	struct cat_i2c i2c[2];
	struct i2c_client *client;
};

/* ---------------- I2C master, polled ---------------- */
static inline u32 i2c_rd(struct cat_i2c *c, u32 off) { return ioread32(c->regs + off); }
static inline void i2c_wr(struct cat_i2c *c, u32 off, u32 v) { iowrite32(v, c->regs + off); }

static int cat_i2c_wait_tfr_space(struct cat_i2c *c)
{
	unsigned long t = jiffies + msecs_to_jiffies(200);
	while (i2c_rd(c, I2C_TFR_LVL) >= FIFO_DEPTH - 1) {
		if (time_after(jiffies, t)) return -ETIMEDOUT;
		usleep_range(20, 50);
	}
	return 0;
}

static void cat_i2c_drain(struct cat_i2c *c, u8 **dst, int *left)
{
	while (i2c_rd(c, I2C_RX_LVL)) {
		u8 v = i2c_rd(c, I2C_RX_DATA) & 0xff;
		if (*left > 0) { *(*dst)++ = v; (*left)--; }
	}
}

static int cat_i2c_wait_idle(struct cat_i2c *c, u8 **dst, int *left)
{
	unsigned long t = jiffies + msecs_to_jiffies(300), tb = jiffies + msecs_to_jiffies(20);
	for (;;) {
		cat_i2c_drain(c, dst, left);
		if (i2c_rd(c, I2C_TFR_LVL) == 0 && (!(i2c_rd(c, I2C_STATUS) & 1) || time_after(jiffies, tb)))
			break;
		if (time_after(jiffies, t)) return -ETIMEDOUT;
		usleep_range(20, 50);
	}
	cat_i2c_drain(c, dst, left);
	return 0;
}

static int cat_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct cat_i2c *c = i2c_get_adapdata(adap);
	int i, j, ret;
	u32 isr;

	while (i2c_rd(c, I2C_RX_LVL)) i2c_rd(c, I2C_RX_DATA);
	i2c_wr(c, I2C_ISR, ISR_ERR);
	for (i = 0; i < num; i++) {
		struct i2c_msg *m = &msgs[i];
		bool last_msg = (i == num - 1);
		u8 *dst = m->buf;
		int left = (m->flags & I2C_M_RD) ? m->len : 0;

		if (m->flags & I2C_M_TEN) return -EOPNOTSUPP;
		ret = cat_i2c_wait_tfr_space(c);
		if (ret) return ret;
		i2c_wr(c, I2C_TFR_CMD, CMD_STA | (m->addr << 1) | ((m->flags & I2C_M_RD) ? 1 : 0));
		if (m->len == 0) {		/* quick command (probe): STOP right after the address */
			ret = cat_i2c_wait_tfr_space(c);
			if (ret) return ret;
			i2c_wr(c, I2C_TFR_CMD, CMD_STO);
		}
		for (j = 0; j < m->len; j++) {
			u32 cmd = (last_msg && j == m->len - 1) ? CMD_STO : 0;
			if (m->flags & I2C_M_RD) cat_i2c_drain(c, &dst, &left);
			ret = cat_i2c_wait_tfr_space(c);
			if (ret) return ret;
			i2c_wr(c, I2C_TFR_CMD, cmd | ((m->flags & I2C_M_RD) ? 0 : m->buf[j]));
		}
		if (m->flags & I2C_M_RD) {
			ret = cat_i2c_wait_idle(c, &dst, &left);
			if (ret) return ret;
			isr = i2c_rd(c, I2C_ISR);
			if (isr & ISR_ERR) { i2c_wr(c, I2C_ISR, isr & ISR_ERR); return (isr & ISR_NACK) ? -ENXIO : -EIO; }
			if (left) return -EIO;
		}
	}
	ret = cat_i2c_wait_idle(c, NULL, &(int){0});
	if (ret) return ret;
	isr = i2c_rd(c, I2C_ISR);
	if (isr & ISR_ERR) { i2c_wr(c, I2C_ISR, isr & ISR_ERR); return (isr & ISR_NACK) ? -ENXIO : -EIO; }
	return num;
}

static u32 cat_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm cat_i2c_algo = { .master_xfer = cat_i2c_xfer, .functionality = cat_i2c_func };

static int cat_i2c_add(struct cat_dev *cd, int idx, unsigned int off, const char *label)
{
	struct cat_i2c *c = &cd->i2c[idx];
	u32 hz = cd->lay->i2c_clk_hz, half = hz / 100000 / 2;

	c->regs = cd->bar + off;
	c->label = label;
	i2c_wr(c, I2C_CTRL, 0);
	i2c_wr(c, I2C_SCL_LOW, half);
	i2c_wr(c, I2C_SCL_HIGH, half);
	i2c_wr(c, I2C_SDA_HOLD, hz / 1000000 * 3);	/* ~300 ns */
	i2c_wr(c, I2C_ISER, 0);
	i2c_wr(c, I2C_ISR, ISR_ERR);
	i2c_wr(c, I2C_CTRL, 1);

	c->adap.owner = THIS_MODULE;
	c->adap.algo = &cat_i2c_algo;
	c->adap.dev.parent = &cd->pdev->dev;
	c->adap.timeout = msecs_to_jiffies(500);
	snprintf(c->adap.name, sizeof(c->adap.name), "catapult %s %s", cd->lay->name, label);
	i2c_set_adapdata(&c->adap, c);
	return i2c_add_adapter(&c->adap);
}

/* ---------------- FPGA temperature sensing diode ---------------- */
static umode_t tsd_is_visible(const void *d, enum hwmon_sensor_types t, u32 attr, int ch) { return 0444; }
static int tsd_read(struct device *dev, enum hwmon_sensor_types type, u32 attr, int ch, long *val)
{
	struct cat_dev *cd = dev_get_drvdata(dev);
	u32 raw;
	if (type != hwmon_temp || attr != hwmon_temp_input) return -EOPNOTSUPP;
	raw = ioread32(cd->bar + cd->lay->tsd_off) & 0x3ff;
	*val = (long)raw * 693 * 1000 / 1024 - 265000;	/* Arria 10 TSD: T = raw * 693 / 1024 - 265 degC */
	return 0;
}
static const struct hwmon_channel_info *const tsd_info[] = { HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT), NULL };
static const struct hwmon_ops tsd_ops = { .is_visible = tsd_is_visible, .read = tsd_read };
static const struct hwmon_chip_info tsd_chip = { .ops = &tsd_ops, .info = tsd_info };

/* ---------------- PCI ---------------- */
static int cat_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct cat_dev *cd;
	u32 magic, sysid;
	int i, ret;

	cd = devm_kzalloc(&pdev->dev, sizeof(*cd), GFP_KERNEL);
	if (!cd) return -ENOMEM;
	cd->pdev = pdev;
	cd->lay = (const struct cat_layout *)id->driver_data;
	ret = pcim_enable_device(pdev);
	if (ret) return ret;
	cd->bar = pcim_iomap_region(pdev, 0, DRV_NAME);
	if (IS_ERR(cd->bar)) return PTR_ERR(cd->bar);
	pci_set_master(pdev);
	magic = ioread32(cd->bar + MAGIC_OFF);
	sysid = ioread32(cd->bar + SYSID_OFF);
	if (magic != MAGIC_VAL) { dev_err(&pdev->dev, "bad magic 0x%08x\n", magic); return -ENODEV; }
	dev_info(&pdev->dev, "bitstream %s, sysid 0x%08x\n", cd->lay->name, sysid);
	pci_set_drvdata(pdev, cd);

	for (i = 0; i < 2; i++) {
		if (!cd->lay->i2c_off[i]) continue;
		ret = cat_i2c_add(cd, i, cd->lay->i2c_off[i], cd->lay->i2c_label[i]);
		if (ret) { dev_err(&pdev->dev, "i2c adapter %d failed: %d\n", i, ret); goto err; }
		dev_info(&pdev->dev, "i2c-%d: %s\n", cd->i2c[i].adap.nr, cd->i2c[i].adap.name);
	}
	if (cd->lay->client_type) {
		struct i2c_board_info bi = { .addr = cd->lay->client_addr };
		strscpy(bi.type, cd->lay->client_type, sizeof(bi.type));
		cd->client = i2c_new_client_device(&cd->i2c[0].adap, &bi);
		if (IS_ERR(cd->client)) { dev_warn(&pdev->dev, "no %s at 0x%02x\n", bi.type, bi.addr); cd->client = NULL; }
	}
	if (cd->lay->tsd_off) {
		struct device *h = devm_hwmon_device_register_with_info(&pdev->dev, "catapult_fpga", cd, &tsd_chip, NULL);
		if (IS_ERR(h)) dev_warn(&pdev->dev, "hwmon failed: %ld\n", PTR_ERR(h));
	}
	return 0;
err:
	while (--i >= 0) if (cd->lay->i2c_off[i]) i2c_del_adapter(&cd->i2c[i].adap);
	return ret;
}

static void cat_remove(struct pci_dev *pdev)
{
	struct cat_dev *cd = pci_get_drvdata(pdev);
	int i;
	if (cd->client) i2c_unregister_device(cd->client);
	for (i = 1; i >= 0; i--) if (cd->lay->i2c_off[i]) i2c_del_adapter(&cd->i2c[i].adap);
}

static const struct pci_device_id cat_ids[] = {
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0002), .driver_data = (kernel_ulong_t)&layout_telemetry },
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0005), .driver_data = (kernel_ulong_t)&layout_qsfp },
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0006), .driver_data = (kernel_ulong_t)&layout_qsfp },
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0007), .driver_data = (kernel_ulong_t)&layout_qsfp40am },
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0009), .driver_data = (kernel_ulong_t)&layout_nic40am },
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x000a), .driver_data = (kernel_ulong_t)&layout_bitw },
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0030), .driver_data = (kernel_ulong_t)&layout_ddr4 },
	{ }
};
MODULE_DEVICE_TABLE(pci, cat_ids);

static struct pci_driver cat_driver = { .name = DRV_NAME, .id_table = cat_ids, .probe = cat_probe, .remove = cat_remove };
module_pci_driver(cat_driver);

MODULE_DESCRIPTION("Catapult v3 Longs Peak card: Avalon I2C adapters and FPGA temperature for our bitstreams");
MODULE_LICENSE("GPL");
