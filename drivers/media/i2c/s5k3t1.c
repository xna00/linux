// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K3T1 20MP raw camera sensor driver
 *
 * The register set is close to the S5K3T2 (same 20MP family, chip ID 0x3141
 * instead of 0x3142), so this driver is derived from the mainline S5K3T2
 * driver by Armandas Kvietkus with the register tables taken from the
 * Xiaomi Mi 9 Pro 5G (crux) vendor sensor module blob.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K3T1_LINK_FREQ_1094P4MHZ	(1094400000ULL)
/*
 * Sensor pixel clock from the VT PLL:
 *   MCLK / 0x0304 * 0x0306 / 0x0300 * 2
 * = 19.2 MHz / 3 * 312 / 5 * 2 = 798.72 MHz
 * The MIPI link (0x030e/0x0310) is over-provisioned at 1094.4 MHz
 * (875.52 Mpix/s at 10 bpp), so V4L2_CID_PIXEL_RATE must report the
 * real pixel clock instead of the link throughput.
 */
#define S5K3T1_PIXEL_RATE_798P72MHZ	(798720000ULL)
#define S5K3T1_MCLK_FREQ		19200000
#define S5K3T1_DATA_LANES		4

#define S5K3T1_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3T1_CHIP_ID			0x3141

/* Both streaming and flipping settings are controlled at the same time */
#define S5K3T1_REG_CTRL_MODE		CCI_REG16(0x0100)
#define S5K3T1_MODE_STREAMING		BIT(8)
#define S5K3T1_VFLIP			BIT(1)
#define S5K3T1_HFLIP			BIT(0)

#define S5K3T1_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3T1_EXPOSURE_MIN		8
#define S5K3T1_EXPOSURE_STEP		1
#define S5K3T1_EXPOSURE_MARGIN		4

#define S5K3T1_REG_AGAIN		CCI_REG16(0x0204)
#define S5K3T1_AGAIN_MIN		1
#define S5K3T1_AGAIN_MAX		16
#define S5K3T1_AGAIN_STEP		1
#define S5K3T1_AGAIN_DEFAULT		1
#define S5K3T1_AGAIN_SHIFT		5

#define S5K3T1_REG_VTS			CCI_REG16(0x0340)
#define S5K3T1_VTS_MAX			0xffff

#define S5K3T1_REG_HTS			CCI_REG16(0x0342)

#define S5K3T1_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5K3T1_NATIVE_WIDTH		5192
#define S5K3T1_NATIVE_HEIGHT		3888

#define S5K3T1_DEFAULT_WIDTH		5184
#define S5K3T1_DEFAULT_HEIGHT		3880

#define to_s5k3t1(_sd)			container_of(_sd, struct s5k3t1, sd)

static const s64 s5k3t1_link_freq_menu[] = {
	S5K3T1_LINK_FREQ_1094P4MHZ,
};

static const u32 s5k3t1_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

struct s5k3t1_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k3t1_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure;
	struct v4l2_rect crop;
	const struct s5k3t1_reg_list reg_list;
};

static const char * const s5k3t1_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

static const char * const s5k3t1_supply_names[] = {
	"vdda",		/* Analog power */
	"vddd",		/* Digital core power */
	"vddio",	/* Digital I/O power */
};

#define S5K3T1_NUM_SUPPLIES	ARRAY_SIZE(s5k3t1_supply_names)

struct s5k3t1 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K3T1_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	const struct s5k3t1_mode *mode;
};

static const struct cci_reg_sequence s5k3t1_init_setting[] = {
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0a02), 0x007c },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x5128 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0449 },
	{ CCI_REG16(0x6f12), 0x0348 },
	{ CCI_REG16(0x6f12), 0x044a },
	{ CCI_REG16(0x6f12), 0x0860 },
	{ CCI_REG16(0x6f12), 0x101a },
	{ CCI_REG16(0x6f12), 0x8880 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcfb8 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x5404 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4540 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x6a00 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x754c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xb021 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfff8 },
	{ CCI_REG16(0x6f12), 0x208d },
	{ CCI_REG16(0x6f12), 0xe18c },
	{ CCI_REG16(0x6f12), 0x411a },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfef8 },
	{ CCI_REG16(0x6f12), 0x608d },
	{ CCI_REG16(0x6f12), 0xa189 },
	{ CCI_REG16(0x6f12), 0x411a },
	{ CCI_REG16(0x6f12), 0x6f48 },
	{ CCI_REG16(0x6f12), 0xa0f8 },
	{ CCI_REG16(0x6f12), 0x1a13 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x1a13 },
	{ CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x6f12), 0xfbd1 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf047 },
	{ CCI_REG16(0x6f12), 0x9046 },
	{ CCI_REG16(0x6f12), 0x0e46 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x1ee0 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xeff8 },
	{ CCI_REG16(0x6f12), 0x8146 },
	{ CCI_REG16(0x6f12), 0x7d03 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x05f5 },
	{ CCI_REG16(0x6f12), 0x0055 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xd8ff },
	{ CCI_REG16(0x6f12), 0x6349 },
	{ CCI_REG16(0x6f12), 0x7020 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0x0e03 },
	{ CCI_REG16(0x6f12), 0xc4f3 },
	{ CCI_REG16(0x6f12), 0x0c01 },
	{ CCI_REG16(0x6f12), 0xae42 },
	{ CCI_REG16(0x6f12), 0x00d2 },
	{ CCI_REG16(0x6f12), 0x3546 },
	{ CCI_REG16(0x6f12), 0x2d1b },
	{ CCI_REG16(0x6f12), 0x2b46 },
	{ CCI_REG16(0x6f12), 0x4246 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xdef8 },
	{ CCI_REG16(0x6f12), 0x2c44 },
	{ CCI_REG16(0x6f12), 0xa844 },
	{ CCI_REG16(0x6f12), 0x4946 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xddf8 },
	{ CCI_REG16(0x6f12), 0x670b },
	{ CCI_REG16(0x6f12), 0x01d1 },
	{ CCI_REG16(0x6f12), 0xb442 },
	{ CCI_REG16(0x6f12), 0xdcd3 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf087 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x5648 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4168 },
	{ CCI_REG16(0x6f12), 0x0d0c },
	{ CCI_REG16(0x6f12), 0x8eb2 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd1f8 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd3f8 },
	{ CCI_REG16(0x6f12), 0x34f8 },
	{ CCI_REG16(0x6f12), 0x660f },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0xa080 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc4b8 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x4948 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x8268 },
	{ CCI_REG16(0x6f12), 0x140c },
	{ CCI_REG16(0x6f12), 0x97b2 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb7f8 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x434d },
	{ CCI_REG16(0x6f12), 0x4010 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0xe860 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xabf8 },
	{ CCI_REG16(0x6f12), 0xe868 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xe860 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf047 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x3a48 },
	{ CCI_REG16(0x6f12), 0x9146 },
	{ CCI_REG16(0x6f12), 0x8846 },
	{ CCI_REG16(0x6f12), 0xc068 },
	{ CCI_REG16(0x6f12), 0x1e46 },
	{ CCI_REG16(0x6f12), 0x87b2 },
	{ CCI_REG16(0x6f12), 0x050c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0x3346 },
	{ CCI_REG16(0x6f12), 0x4a46 },
	{ CCI_REG16(0x6f12), 0x4146 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa0f8 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x8bf8 },
	{ CCI_REG16(0x6f12), 0x3048 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xd100 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x04d1 },
	{ CCI_REG16(0x6f12), 0x2068 },
	{ CCI_REG16(0x6f12), 0xc107 },
	{ CCI_REG16(0x6f12), 0x01d0 },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x2c48 },
	{ CCI_REG16(0x6f12), 0x6188 },
	{ CCI_REG16(0x6f12), 0xa0f8 },
	{ CCI_REG16(0x6f12), 0x4013 },
	{ CCI_REG16(0x6f12), 0x2168 },
	{ CCI_REG16(0x6f12), 0x090c },
	{ CCI_REG16(0x6f12), 0xa0f8 },
	{ CCI_REG16(0x6f12), 0x4213 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x98e7 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x2848 },
	{ CCI_REG16(0x6f12), 0x0088 },
	{ CCI_REG16(0x6f12), 0x40b1 },
	{ CCI_REG16(0x6f12), 0x2449 },
	{ CCI_REG16(0x6f12), 0x096e },
	{ CCI_REG16(0x6f12), 0x4843 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x7a71 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf1f0 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x7ef8 },
	{ CCI_REG16(0x6f12), 0x1e48 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x0169 },
	{ CCI_REG16(0x6f12), 0x0c0c },
	{ CCI_REG16(0x6f12), 0x8db2 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x61f8 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x78f8 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x58b8 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x6311 },
	{ CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6ff8 },
	{ CCI_REG16(0x6f12), 0x114c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x1d11 },
	{ CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x1548 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x67f8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xf901 },
	{ CCI_REG16(0x6f12), 0x6060 },
	{ CCI_REG16(0x6f12), 0x1248 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x60f8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xcd01 },
	{ CCI_REG16(0x6f12), 0xa060 },
	{ CCI_REG16(0x6f12), 0x1048 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x59f8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x7b01 },
	{ CCI_REG16(0x6f12), 0xe060 },
	{ CCI_REG16(0x6f12), 0x0d48 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x52f8 },
	{ CCI_REG16(0x6f12), 0x2061 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4f80 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x8000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x53f0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x42b0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4580 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xc000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x6a00 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xf66f },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x8f23 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x72f5 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xdb2d },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x6de3 },
	{ CCI_REG16(0x6f12), 0x4ff2 },
	{ CCI_REG16(0x6f12), 0x992c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4ff2 },
	{ CCI_REG16(0x6f12), 0x2d3c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4ff2 },
	{ CCI_REG16(0x6f12), 0x1b2c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4ff2 },
	{ CCI_REG16(0x6f12), 0x554c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4ff2 },
	{ CCI_REG16(0x6f12), 0x8f2c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0xe71c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f6 },
	{ CCI_REG16(0x6f12), 0x237c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x47f2 },
	{ CCI_REG16(0x6f12), 0xf52c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4df6 },
	{ CCI_REG16(0x6f12), 0x2d3c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4cf6 },
	{ CCI_REG16(0x6f12), 0x114c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x46f6 },
	{ CCI_REG16(0x6f12), 0xe35c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x43f6 },
	{ CCI_REG16(0x6f12), 0x756c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x5122 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x5112 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6a00 },
	{ CCI_REG16(0x6f12), 0x0f00 },
	{ CCI_REG16(0x602a), 0x1d66 },
	{ CCI_REG16(0x6f12), 0xad10 },
	{ CCI_REG16(0x602a), 0x1d60 },
	{ CCI_REG16(0x6f12), 0x006f },
	{ CCI_REG16(0x602a), 0x1d2e },
	{ CCI_REG16(0x6f12), 0x1310 },
	{ CCI_REG16(0x602a), 0x1d32 },
	{ CCI_REG16(0x6f12), 0x0605 },
	{ CCI_REG16(0x602a), 0x1d36 },
	{ CCI_REG16(0x6f12), 0x0305 },
	{ CCI_REG16(0x602a), 0x1d3a },
	{ CCI_REG16(0x6f12), 0x0305 },
	{ CCI_REG16(0x602a), 0x1d52 },
	{ CCI_REG16(0x6f12), 0x6819 },
	{ CCI_REG16(0x602a), 0x1d56 },
	{ CCI_REG16(0x6f12), 0x01ff },
	{ CCI_REG16(0xf262), 0x0001 },
	{ CCI_REG16(0xf404), 0x0fff },
	{ CCI_REG16(0xf42a), 0x0080 },
	{ CCI_REG16(0xf430), 0x84a1 },
	{ CCI_REG16(0xf432), 0x7542 },
	{ CCI_REG16(0xf464), 0x000e },
	{ CCI_REG16(0xf466), 0x000e },
	{ CCI_REG16(0xf468), 0x0018 },
	{ CCI_REG16(0xf46a), 0x0010 },
	{ CCI_REG16(0xf474), 0x0014 },
	{ CCI_REG16(0xf476), 0x000a },
	{ CCI_REG16(0xf478), 0x0000 },
	{ CCI_REG16(0xf484), 0x0000 },
	{ CCI_REG16(0xf4b6), 0x003c },
	{ CCI_REG16(0xf4b8), 0x0044 },
	{ CCI_REG16(0xf4be), 0x0fac },
	{ CCI_REG16(0xf4c0), 0x0fbc },
	{ CCI_REG16(0xf4c2), 0x0fad },
	{ CCI_REG16(0xf4c4), 0x0fbd },
	{ CCI_REG16(0xf4c6), 0x0fb4 },
	{ CCI_REG16(0xf4c8), 0x0fc4 },
	{ CCI_REG16(0xf4ca), 0x0fb5 },
	{ CCI_REG16(0xf4cc), 0x0fc5 },
	{ CCI_REG16(0xf48e), 0x0200 },
	{ CCI_REG16(0xf42e), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x106e },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x1086 },
	{ CCI_REG16(0x6f12), 0x0005 },
	{ CCI_REG16(0x602a), 0x10e6 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x602a), 0x10ee },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x602a), 0x10f6 },
	{ CCI_REG16(0x6f12), 0x0006 },
	{ CCI_REG16(0x602a), 0x110e },
	{ CCI_REG16(0x6f12), 0x0014 },
	{ CCI_REG16(0x602a), 0x113e },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x126e },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x1276 },
	{ CCI_REG16(0x6f12), 0x0032 },
	{ CCI_REG16(0x602a), 0x13d6 },
	{ CCI_REG16(0x6f12), 0x0017 },
	{ CCI_REG16(0x602a), 0x15ee },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1068 },
	{ CCI_REG16(0x6f12), 0x0009 },
	{ CCI_REG16(0x602a), 0x1070 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x602a), 0x1080 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x1088 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x602a), 0x1090 },
	{ CCI_REG16(0x6f12), 0x0014 },
	{ CCI_REG16(0x602a), 0x10e8 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x602a), 0x10f0 },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x602a), 0x10f8 },
	{ CCI_REG16(0x6f12), 0x0014 },
	{ CCI_REG16(0x602a), 0x1108 },
	{ CCI_REG16(0x6f12), 0x0129 },
	{ CCI_REG16(0x602a), 0x1110 },
	{ CCI_REG16(0x6f12), 0x0014 },
	{ CCI_REG16(0x602a), 0x1140 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1148 },
	{ CCI_REG16(0x6f12), 0x0009 },
	{ CCI_REG16(0x602a), 0x1150 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x602a), 0x1160 },
	{ CCI_REG16(0x6f12), 0x001e },
	{ CCI_REG16(0x602a), 0x1268 },
	{ CCI_REG16(0x6f12), 0x0007 },
	{ CCI_REG16(0x602a), 0x1270 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x1278 },
	{ CCI_REG16(0x6f12), 0x0032 },
	{ CCI_REG16(0x602a), 0x13d0 },
	{ CCI_REG16(0x6f12), 0x0014 },
	{ CCI_REG16(0x602a), 0x13d8 },
	{ CCI_REG16(0x6f12), 0x008c },
	{ CCI_REG16(0x602a), 0x13e0 },
	{ CCI_REG16(0x6f12), 0x008c },
	{ CCI_REG16(0x602a), 0x1d08 },
	{ CCI_REG16(0x6f12), 0x0330 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0202), 0x0200 },
	{ CCI_REG16(0x0226), 0x0400 },
	{ CCI_REG16(0x0704), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0fec },
	{ CCI_REG16(0x6f12), 0x2020 },
	{ CCI_REG16(0x602a), 0x1000 },
	{ CCI_REG16(0x6f12), 0x14b0 },
	{ CCI_REG16(0x6f12), 0x0058 },
	{ CCI_REG16(0x6f12), 0x1008 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x602a), 0x100e },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x0fe6 },
	{ CCI_REG16(0x6f12), 0x0006 },
	{ CCI_REG16(0x602a), 0x0fe4 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x602a), 0x0fe2 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x602a), 0x0ff8 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x0ffe },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x0fce },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x602a), 0x2f88 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x2e6c },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x2f90 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x602a), 0x2f8c },
	{ CCI_REG16(0x6f12), 0x8010 },
	{ CCI_REG16(0x602a), 0x2070 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x2c02 },
	{ CCI_REG16(0x6f12), 0x1010 },
	{ CCI_REG16(0x6f12), 0x1010 },
	{ CCI_REG16(0x602a), 0x2b0c },
	{ CCI_REG16(0x6f12), 0x0030 },
	{ CCI_REG16(0x6f12), 0x0081 },
	{ CCI_REG16(0x602a), 0x2b78 },
	{ CCI_REG16(0x6f12), 0x02c0 },
	{ CCI_REG16(0x6f12), 0xc0c0 },
	{ CCI_REG16(0x602a), 0x2b4a },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x2bfc },
	{ CCI_REG16(0x6f12), 0x0d00 },
	{ CCI_REG16(0x0bc0), 0x0040 },
	{ CCI_REG16(0x0bce), 0x0040 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x00ae },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x005c },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x0b06), 0x0100 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x00b4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x03ff },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x03ff },
	{ CCI_REG16(0x602a), 0x0060 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x05b4 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x4226 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x0108 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x8000 },
	{ CCI_REG16(0x6f12), 0xc000 },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x602a), 0x036a },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x0398 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x03c6 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x03f4 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x0422 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x0fe8), 0x0b41 },
	{ CCI_REG16(0x3036), 0x0000 },
	{ CCI_REG16(0x0d00), 0x0001 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3000 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x602a), 0x39c4 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0fda },
	{ CCI_REG16(0x6f12), 0x0006 },
	{ CCI_REG16(0x3070), 0x0300 },
	{ CCI_REG16(0x306e), 0x0004 },
	{ CCI_REG16(0xb13c), 0x0c80 },
	{ CCI_REG16(0x6592), 0x0010 },
	{ CCI_REG16(0x3026), 0x0001 },
	{ CCI_REG16(0x602a), 0x2bee },
	{ CCI_REG16(0x6f12), 0x143c },
	{ CCI_REG16(0x602a), 0x2bf2 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
};

static const struct cci_reg_sequence s5k3t1_5184x3880_mode[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0136), 0x1333 },
	{ CCI_REG16(0x013e), 0x0001 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x0138 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x030e), 0x0002 },
	{ CCI_REG16(0x0310), 0x00e4 },
	{ CCI_REG16(0x030c), 0x0001 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x3004), 0x0005 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1d50 },
	{ CCI_REG16(0x6f12), 0x0096 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x1447 },
	{ CCI_REG16(0x034a), 0x0f2f },
	{ CCI_REG16(0x034c), 0x1440 },
	{ CCI_REG16(0x034e), 0x0f28 },
	{ CCI_REG16(0x0350), 0x0004 },
	{ CCI_REG16(0x0352), 0x0004 },
	{ CCI_REG16(0x0342), 0x26e0 },
	{ CCI_REG16(0x0340), 0x0faa },
	{ CCI_REG16(0x0702), 0x0000 },
	{ CCI_REG16(0x0900), 0x0111 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0bc6), 0x0000 },
	{ CCI_REG16(0x0400), 0x1010 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1056 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0fc0 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6f12), 0x0a58 },
	{ CCI_REG16(0x6f12), 0x0804 },
	{ CCI_REG16(0x6f12), 0x1448 },
	{ CCI_REG16(0x6f12), 0x0f30 },
	{ CCI_REG16(0x602a), 0x2bfc },
	{ CCI_REG16(0x6f12), 0x0f00 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x1010 },
	{ CCI_REG16(0x3030), 0x0101 },
	{ CCI_REG16(0x3034), 0x0001 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0fa0 },
	{ CCI_REG16(0x6f12), 0xffff },
	{ CCI_REG16(0x303c), 0x0000 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x5110 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x5116 },
	{ CCI_REG16(0x6f12), 0x0044 },
	{ CCI_REG16(0x6f12), 0x0044 },
	{ CCI_REG16(0x6f12), 0x0044 },
	{ CCI_REG16(0x602a), 0x1d16 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1d10 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1d54 },
	{ CCI_REG16(0x6f12), 0x00bd },
	{ CCI_REG16(0x602a), 0x3900 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x3904 },
	{ CCI_REG16(0x6f12), 0x005f },
	{ CCI_REG16(0x602a), 0x390a },
	{ CCI_REG16(0x6f12), 0x005f },
	{ CCI_REG16(0x602a), 0x3910 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x6f12), 0xf42e },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0xf482), 0x019c },
};

static const struct s5k3t1_mode s5k3t1_supported_modes[] = {
	{
		.width = S5K3T1_DEFAULT_WIDTH,
		.height = S5K3T1_DEFAULT_HEIGHT,
		.hts = 9952,
		.vts = 4010,
		.exposure = 1000,
		.crop = {
			.left = 0,
			.top = 0,
			.width = S5K3T1_DEFAULT_WIDTH,
			.height = S5K3T1_DEFAULT_HEIGHT,
		},
		.reg_list = {
			.regs = s5k3t1_5184x3880_mode,
			.num_regs = ARRAY_SIZE(s5k3t1_5184x3880_mode),
		},
	},
};

static int s5k3t1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3t1 *s5k3t1 = container_of(ctrl->handler, struct s5k3t1,
					     ctrl_handler);
	const struct s5k3t1_mode *mode = s5k3t1->mode;
	s64 exposure_max;
	int ret;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The orientation settings are applied along with streaming */
		return 0;
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mode->height + ctrl->val - S5K3T1_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k3t1->exposure,
					 s5k3t1->exposure->minimum,
					 exposure_max,
					 s5k3t1->exposure->step,
					 s5k3t1->exposure->default_value);
		break;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k3t1->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k3t1->regmap, S5K3T1_REG_AGAIN,
				ctrl->val << S5K3T1_AGAIN_SHIFT, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k3t1->regmap, S5K3T1_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k3t1->regmap, S5K3T1_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5k3t1->regmap, S5K3T1_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k3t1->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k3t1_ctrl_ops = {
	.s_ctrl = s5k3t1_set_ctrl,
};

static int s5k3t1_init_controls(struct s5k3t1 *s5k3t1)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k3t1->ctrl_handler;
	const struct s5k3t1_mode *mode = s5k3t1->mode;
	s64 pixel_rate, hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 11);

	s5k3t1->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5k3t1_ctrl_ops,
					V4L2_CID_LINK_FREQ,
					ARRAY_SIZE(s5k3t1_link_freq_menu) - 1,
					0, s5k3t1_link_freq_menu);
	if (s5k3t1->link_freq)
		s5k3t1->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = S5K3T1_PIXEL_RATE_798P72MHZ;
	s5k3t1->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       0, pixel_rate, 1, pixel_rate);

	hblank = mode->hts - mode->width;
	s5k3t1->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5k3t1->hblank)
		s5k3t1->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k3t1->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K3T1_VTS_MAX - mode->height, 1,
					   vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K3T1_AGAIN_MIN, S5K3T1_AGAIN_MAX,
			  S5K3T1_AGAIN_STEP, S5K3T1_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5K3T1_EXPOSURE_MARGIN;
	s5k3t1->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3T1_EXPOSURE_MIN,
					     exposure_max,
					     S5K3T1_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5k3t1_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3t1_test_pattern_menu) - 1,
				     0, 0, s5k3t1_test_pattern_menu);

	s5k3t1->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k3t1->hflip)
		s5k3t1->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k3t1->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3t1_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k3t1->vflip)
		s5k3t1->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = v4l2_fwnode_device_parse(s5k3t1->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k3t1_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	s5k3t1->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5k3t1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);
	const struct s5k3t1_reg_list *reg_list = &s5k3t1->mode->reg_list;
	int ret;

	dev_dbg(s5k3t1->dev, "enable_streams: start, mode %ux%u\n",
		 s5k3t1->mode->width, s5k3t1->mode->height);

	ret = pm_runtime_resume_and_get(s5k3t1->dev);
	if (ret) {
		dev_err(s5k3t1->dev, "enable_streams: pm_runtime resume failed: %d\n",
			ret);
		return ret;
	}

	/* Page pointer */
	cci_write(s5k3t1->regmap, CCI_REG16(0x6028), 0x4000, &ret);

	/* Sensor identification / reset sequence from vendor probe settings */
	cci_write(s5k3t1->regmap, CCI_REG16(0x0000), 0x0005, &ret);
	cci_write(s5k3t1->regmap, CCI_REG16(0x0000), S5K3T1_CHIP_ID, &ret);
	cci_write(s5k3t1->regmap, CCI_REG16(0x6010), 0x0001, &ret);
	if (ret) {
		dev_err(s5k3t1->dev, "enable_streams: probe sequence failed: %d\n",
			ret);
		goto error;
	}

	usleep_range(3 * USEC_PER_MSEC, 4 * USEC_PER_MSEC);

	/* Sensor init settings */
	dev_dbg(s5k3t1->dev, "enable_streams: writing %zu init regs\n",
		 ARRAY_SIZE(s5k3t1_init_setting));
	cci_multi_reg_write(s5k3t1->regmap, s5k3t1_init_setting,
			    ARRAY_SIZE(s5k3t1_init_setting), &ret);
	dev_dbg(s5k3t1->dev, "enable_streams: writing %u mode regs\n",
		 reg_list->num_regs);
	cci_multi_reg_write(s5k3t1->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret) {
		dev_err(s5k3t1->dev, "enable_streams: table write failed: %d\n",
			ret);
		goto error;
	}

	dev_dbg(s5k3t1->dev, "enable_streams: setting up controls\n");
	ret = __v4l2_ctrl_handler_setup(s5k3t1->sd.ctrl_handler);

	dev_dbg(s5k3t1->dev, "enable_streams: starting streaming, ctrl=0x%lx\n",
		 S5K3T1_MODE_STREAMING |
		 (s5k3t1->vflip->val ? S5K3T1_VFLIP : 0) |
		 (s5k3t1->hflip->val ? S5K3T1_HFLIP : 0));
	cci_write(s5k3t1->regmap, S5K3T1_REG_CTRL_MODE,
		  S5K3T1_MODE_STREAMING |
		  (s5k3t1->vflip->val ? S5K3T1_VFLIP : 0) |
		  (s5k3t1->hflip->val ? S5K3T1_HFLIP : 0), &ret);
	if (ret) {
		dev_err(s5k3t1->dev, "enable_streams: stream on write failed: %d\n",
			ret);
		goto error;
	}

	dev_dbg(s5k3t1->dev, "enable_streams: done\n");
	return 0;

error:
	dev_err(s5k3t1->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k3t1->dev);

	return ret;
}

static int s5k3t1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);
	int ret;

	dev_dbg(s5k3t1->dev, "disable_streams: start\n");

	ret = cci_write(s5k3t1->regmap, S5K3T1_REG_CTRL_MODE, 0, NULL);
	if (ret)
		dev_err(s5k3t1->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5k3t1->dev);

	return ret;
}

static u32 s5k3t1_get_format_code(struct s5k3t1 *s5k3t1)
{
	unsigned int i;

	i = (s5k3t1->vflip->val ? 2 : 0) | (s5k3t1->hflip->val ? 1 : 0);

	return s5k3t1_mbus_formats[i];
}

static void s5k3t1_update_pad_format(struct s5k3t1 *s5k3t1,
				     const struct s5k3t1_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k3t1_get_format_code(s5k3t1);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k3t1_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);
	s64 hblank, vblank, exposure_max;
	const struct s5k3t1_mode *mode;

	mode = v4l2_find_nearest_size(s5k3t1_supported_modes,
				      ARRAY_SIZE(s5k3t1_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k3t1_update_pad_format(s5k3t1, mode, &fmt->format);

	/* Format code could be updated with respect to flip controls */
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k3t1->mode == mode)
		goto set_format;

	/* Update limits and set FPS and exposure to default values */
	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(s5k3t1->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(s5k3t1->vblank, vblank,
				 S5K3T1_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s5k3t1->vblank, vblank);

	exposure_max = mode->vts - S5K3T1_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(s5k3t1->exposure, S5K3T1_EXPOSURE_MIN,
				 exposure_max, S5K3T1_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(s5k3t1->exposure, mode->exposure);

	if (s5k3t1->sd.ctrl_handler->error)
		return s5k3t1->sd.ctrl_handler->error;

	s5k3t1->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	return 0;
}

static int s5k3t1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);

	if (code->index > 0)
		return -EINVAL;

	code->code = s5k3t1_get_format_code(s5k3t1);

	return 0;
}

static int s5k3t1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);

	if (fse->index >= ARRAY_SIZE(s5k3t1_supported_modes))
		return -EINVAL;

	if (fse->code != s5k3t1_get_format_code(s5k3t1))
		return -EINVAL;

	fse->min_width = s5k3t1_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k3t1_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k3t1_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K3T1_NATIVE_WIDTH;
		sel->r.height = S5K3T1_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = s5k3t1->mode->crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3t1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k3t1->mode->width,
			.height = s5k3t1->mode->height,
		},
	};

	return s5k3t1_set_pad_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k3t1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3t1_pad_ops = {
	.set_fmt = s5k3t1_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k3t1_get_selection,
	.enum_mbus_code = s5k3t1_enum_mbus_code,
	.enum_frame_size = s5k3t1_enum_frame_size,
	.enable_streams = s5k3t1_enable_streams,
	.disable_streams = s5k3t1_disable_streams,
};

static const struct v4l2_subdev_ops s5k3t1_subdev_ops = {
	.video = &s5k3t1_video_ops,
	.pad = &s5k3t1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3t1_internal_ops = {
	.init_state = s5k3t1_init_state,
};

static int s5k3t1_identify_sensor(struct s5k3t1 *s5k3t1)
{
	u64 val;
	int ret;

	dev_dbg(s5k3t1->dev, "identify: reading chip id\n");
	ret = cci_read(s5k3t1->regmap, S5K3T1_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(s5k3t1->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5K3T1_CHIP_ID) {
		dev_err(s5k3t1->dev, "chip id mismatch: %x!=%llx\n",
			S5K3T1_CHIP_ID, val);
		return -ENODEV;
	}

	dev_dbg(s5k3t1->dev, "identify: chip id=0x%llx\n", val);

	return 0;
}

static int s5k3t1_check_hwcfg(struct s5k3t1 *s5k3t1)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k3t1->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5K3T1_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	dev_dbg(s5k3t1->dev,
		 "check_hwcfg: bus_type=%u lanes=%u link_freqs=%u\n",
		 bus_cfg.bus_type, bus_cfg.bus.mipi_csi2.num_data_lanes,
		 bus_cfg.nr_of_link_frequencies);

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3T1_DATA_LANES) {
		dev_err(s5k3t1->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k3t1->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3t1_link_freq_menu,
				       ARRAY_SIZE(s5k3t1_link_freq_menu),
				       &freq_bitmap);
	dev_dbg(s5k3t1->dev, "check_hwcfg: link_freq bitmap=0x%lx ret=%d\n",
		 freq_bitmap, ret);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k3t1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);
	int ret;

	dev_dbg(s5k3t1->dev, "power_on: enabling regulators\n");
	ret = regulator_bulk_enable(S5K3T1_NUM_SUPPLIES, s5k3t1->supplies);
	if (ret) {
		dev_err(s5k3t1->dev, "power_on: regulator enable failed: %d\n",
			ret);
		return ret;
	}

	ret = clk_prepare_enable(s5k3t1->mclk);
	if (ret) {
		dev_err(s5k3t1->dev, "power_on: mclk enable failed: %d\n", ret);
		goto disable_regulators;
	}

	dev_dbg(s5k3t1->dev, "power_on: mclk=%lu Hz\n",
		 clk_get_rate(s5k3t1->mclk));

	usleep_range(USEC_PER_MSEC, 2 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(s5k3t1->reset_gpio, 0);
	usleep_range(10 * USEC_PER_MSEC, 15 * USEC_PER_MSEC);
	dev_dbg(s5k3t1->dev, "power_on: done\n");

	return 0;

disable_regulators:
	regulator_bulk_disable(S5K3T1_NUM_SUPPLIES, s5k3t1->supplies);

	return ret;
}

static int s5k3t1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);

	dev_dbg(s5k3t1->dev, "power_off: start\n");
	gpiod_set_value_cansleep(s5k3t1->reset_gpio, 1);

	clk_disable_unprepare(s5k3t1->mclk);

	regulator_bulk_disable(S5K3T1_NUM_SUPPLIES, s5k3t1->supplies);
	dev_dbg(s5k3t1->dev, "power_off: done\n");

	return 0;
}

static int s5k3t1_probe(struct i2c_client *client)
{
	struct s5k3t1 *s5k3t1;
	unsigned long freq;
	unsigned int i;
	int ret;

	dev_dbg(&client->dev, "probe: start, i2c addr=0x%02x adapter=%d\n",
		 client->addr, client->adapter->nr);

	s5k3t1 = devm_kzalloc(&client->dev, sizeof(*s5k3t1), GFP_KERNEL);
	if (!s5k3t1)
		return -ENOMEM;

	s5k3t1->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k3t1->sd, client, &s5k3t1_subdev_ops);

	s5k3t1->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k3t1->regmap))
		return dev_err_probe(s5k3t1->dev, PTR_ERR(s5k3t1->regmap),
				     "failed to init CCI\n");

	s5k3t1->mclk = devm_v4l2_sensor_clk_get(s5k3t1->dev, NULL);
	if (IS_ERR(s5k3t1->mclk))
		return dev_err_probe(s5k3t1->dev, PTR_ERR(s5k3t1->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k3t1->mclk);
	dev_dbg(s5k3t1->dev, "probe: mclk rate=%lu Hz\n", freq);
	if (freq != S5K3T1_MCLK_FREQ)
		return dev_err_probe(s5k3t1->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k3t1_check_hwcfg(s5k3t1);
	if (ret)
		return dev_err_probe(s5k3t1->dev, ret,
				     "failed to check HW configuration\n");

	s5k3t1->reset_gpio = devm_gpiod_get_optional(s5k3t1->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k3t1->reset_gpio))
		return dev_err_probe(s5k3t1->dev, PTR_ERR(s5k3t1->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < S5K3T1_NUM_SUPPLIES; i++)
		s5k3t1->supplies[i].supply = s5k3t1_supply_names[i];

	ret = devm_regulator_bulk_get(s5k3t1->dev, S5K3T1_NUM_SUPPLIES,
				      s5k3t1->supplies);
	if (ret)
		return dev_err_probe(s5k3t1->dev, ret,
				     "failed to get supply regulators\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = s5k3t1_power_on(s5k3t1->dev);
	if (ret)
		return ret;

	ret = s5k3t1_identify_sensor(s5k3t1);
	if (ret) {
		dev_err_probe(s5k3t1->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	s5k3t1->mode = &s5k3t1_supported_modes[0];
	ret = s5k3t1_init_controls(s5k3t1);
	if (ret) {
		dev_err_probe(s5k3t1->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5k3t1->sd.state_lock = s5k3t1->ctrl_handler.lock;
	s5k3t1->sd.internal_ops = &s5k3t1_internal_ops;
	s5k3t1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k3t1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k3t1->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k3t1->sd.entity, 1, &s5k3t1->pad);
	if (ret) {
		dev_err_probe(s5k3t1->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5k3t1->sd);
	if (ret < 0) {
		dev_err_probe(s5k3t1->dev, ret,
			      "failed to finalize subdev init\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5k3t1->dev);
	pm_runtime_enable(s5k3t1->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k3t1->sd);
	if (ret < 0) {
		dev_err_probe(s5k3t1->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	dev_dbg(s5k3t1->dev, "probe: success, subdev registered\n");

	pm_runtime_set_autosuspend_delay(s5k3t1->dev, 1000);
	pm_runtime_use_autosuspend(s5k3t1->dev);
	pm_runtime_idle(s5k3t1->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5k3t1->sd);
	pm_runtime_disable(s5k3t1->dev);
	pm_runtime_set_suspended(s5k3t1->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5k3t1->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5k3t1->sd.ctrl_handler);

power_off:
	s5k3t1_power_off(s5k3t1->dev);

	return ret;
}

static void s5k3t1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3t1 *s5k3t1 = to_s5k3t1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_dont_use_autosuspend(s5k3t1->dev);
	pm_runtime_disable(s5k3t1->dev);

	if (!pm_runtime_status_suspended(s5k3t1->dev)) {
		s5k3t1_power_off(s5k3t1->dev);
		pm_runtime_set_suspended(s5k3t1->dev);
	}
}

static const struct dev_pm_ops s5k3t1_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k3t1_power_off, s5k3t1_power_on, NULL)
};

static const struct of_device_id s5k3t1_of_match[] = {
	{ .compatible = "samsung,s5k3t1" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k3t1_of_match);

static struct i2c_driver s5k3t1_i2c_driver = {
	.driver = {
		.name = "s5k3t1",
		.pm = &s5k3t1_pm_ops,
		.of_match_table = s5k3t1_of_match,
	},
	.probe = s5k3t1_probe,
	.remove = s5k3t1_remove,
};

module_i2c_driver(s5k3t1_i2c_driver);

MODULE_AUTHOR("xna");
MODULE_DESCRIPTION("Samsung S5K3T1 image sensor driver");
MODULE_LICENSE("GPL");
