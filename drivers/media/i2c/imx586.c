// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2024 - mainline driver for Sony IMX586

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

/* Clock (crux module MCLK1 runs at 19.2 MHz) */
#define IMX586_XVCLK_FREQ		19200000UL

/* Lane count: C-PHY trios */
#define IMX586_DATA_LANES		3

/* Link frequency (per-trio symbol rate, guacamole-proven SM8150 C-PHY value) */
#define IMX586_LINK_FREQ		698395833LL

/*
 * Pixel rate for 10-bit mode at 698 MHz C-PHY link:
 *   link_freq * 2 / bits_per_sample * lanes
 *   = 698395833 * 2 / 10 * 3 = 419037498
 */
#define IMX586_PIXEL_RATE_400_10BIT	\
	(IMX586_LINK_FREQ * 2 / 10 * IMX586_DATA_LANES)

/* Chip identification: regs 0x0016/0x0017 == 0x0586 */
#define IMX586_CHIP_ID			0x0586
#define IMX586_REG_CHIP_ID_H		0x0016
#define IMX586_REG_CHIP_ID_L		0x0017

/* Full 48MP pixel array; the driver currently exposes the 2x2 binned mode */
#define IMX586_NATIVE_WIDTH		8000
#define IMX586_NATIVE_HEIGHT		6000

/* Mode select */
#define IMX586_REG_CTRL_MODE		0x0100
#define IMX586_MODE_SW_STANDBY		0x00
#define IMX586_MODE_STREAMING		0x01

/* Exposure: 16-bit value split across two 8-bit regs */
#define IMX586_REG_EXPOSURE_H		0x0202
#define IMX586_REG_EXPOSURE_L		0x0203
#define IMX586_EXPOSURE_MIN		2
#define IMX586_EXPOSURE_STEP		1
/* Headroom: exposure must be <= VTS - 4 */
#define IMX586_EXPOSURE_MARGIN		4

/* Analogue gain register (10-bit Sony code, big-endian across two regs) */
#define IMX586_REG_GAIN_H		0x0204
#define IMX586_REG_GAIN_L		0x0205
/*
 * The rockchip driver exposes gain as a linear multiplier * 16:
 *   gain_min = 0x10  => 1x
 *   gain_max = 0x400 => 64x
 * Conversion to Sony register value:
 *   reg = 1024 - 1024 * 16 / gain_val
 */
#define IMX586_GAIN_MIN			0x10
#define IMX586_GAIN_MAX			0x400
#define IMX586_GAIN_STEP		1
#define IMX586_GAIN_DEFAULT		0x20

/* Digital gain: 4 channel registers (GR/R/B/GB), each 16-bit big-endian */
#define IMX586_REG_DGAINGR_H		0x020e
#define IMX586_REG_DGAINGR_L		0x020f
#define IMX586_REG_DGAINR_H		0x0210
#define IMX586_REG_DGAINR_L		0x0211
#define IMX586_REG_DGAINB_H		0x0212
#define IMX586_REG_DGAINB_L		0x0213
#define IMX586_REG_DGAINGB_H		0x0214
#define IMX586_REG_DGAINGB_L		0x0215
/*
 * Digital gain: Sony format is 8.8 fixed point (0x0100 = 1x).
 * Min 0x0100 (1x), Max 0x0F00 (15x approx). We mirror s5k3l6 defaults.
 */
#define IMX586_DGAIN_MIN		0x0100
#define IMX586_DGAIN_MAX		0x0f00
#define IMX586_DGAIN_DEFAULT		0x0100

/* VTS (frame length lines) */
#define IMX586_REG_VTS_H		0x0340
#define IMX586_REG_VTS_L		0x0341
#define IMX586_VTS_MAX			0x7fff

/* Test pattern */
#define IMX586_REG_TEST_PATTERN		0x0601
#define IMX586_TEST_PATTERN_DISABLE	0x00
#define IMX586_TEST_PATTERN_ENABLE	0x01

/* Sentinel values in register tables */
#define REG_NULL			0xffff
#define REG_DELAY			0xfffe

/* Register width constants (used by write helper) */
#define REG_WIDTH_08BIT			1

static const char * const imx586_supply_names[] = {
	"avdd",		/* Analog power */
	"dovdd",	/* Digital I/O power */
	"dvdd",		/* Digital core power */
};

#define IMX586_NUM_SUPPLIES	ARRAY_SIZE(imx586_supply_names)

/* ------------------------------------------------------------------ */
/* Register table entry                                                 */
/* ------------------------------------------------------------------ */

struct regval {
	u16 addr;
	u8  val;
};

/* ------------------------------------------------------------------ */
/* Mode descriptor                                                      */
/* ------------------------------------------------------------------ */

struct imx586_mode {
	u32 width;
	u32 height;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	u32 link_freq_index;
	const struct regval *global_regs;
	const struct regval *mode_regs;
};

/* ------------------------------------------------------------------ */
/* Device state                                                         */
/* ------------------------------------------------------------------ */

struct imx586 {
	struct device		*dev;
	struct i2c_client	*client;
	struct clk		*xvclk;
	struct gpio_desc	*reset_gpio;
	struct gpio_desc	*pwdn_gpio;
	struct regulator_bulk_data supplies[IMX586_NUM_SUPPLIES];

	struct v4l2_subdev	sd;
	struct media_pad	pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl	*link_freq;
	struct v4l2_ctrl	*pixel_rate;
	struct v4l2_ctrl	*hblank;
	struct v4l2_ctrl	*vblank;
	struct v4l2_ctrl	*exposure;
	struct v4l2_ctrl	*anal_gain;
	struct v4l2_ctrl	*digi_gain;
	struct v4l2_ctrl	*test_pattern;

	const struct imx586_mode *mode;
};

#define to_imx586(_sd) container_of(_sd, struct imx586, sd)

/* ------------------------------------------------------------------ */
/* Link frequencies table                                               */
/* ------------------------------------------------------------------ */

static const s64 imx586_link_freq_menu[] = {
	IMX586_LINK_FREQ,
};

/* ------------------------------------------------------------------ */
/* Test pattern menu                                                    */
/* ------------------------------------------------------------------ */

static const char * const imx586_test_pattern_menu[] = {
	"Disabled",
	"Solid color",
	"100% color bars",
	"Fade to grey color bars",
	"PN9",
};

/* ------------------------------------------------------------------ */
/* Register tables (verbatim from Rockchip vendor driver)               */
/* ------------------------------------------------------------------ */

/*
 * IMX586LQR All-pixel scan CSI-2_4lane 24 MHz
 * AD: 10bit Output: 10bit 1696 Mbps Master Mode
 * Global/common initialisation registers
 */
static const struct regval imx586_linear_10bit_global_regs[] = {
	{0x0136, 0x13},
	{0x0137, 0x33},
	{0x3c7e, 0x08},
	{0x3c7f, 0x04},
	{0x0111, 0x03},
	{0x3702, 0x1f},
	{0x3706, 0x17},
	{0x3707, 0x6f},
	{0x380c, 0x00},
	{0x3c00, 0x10},
	{0x3c01, 0x10},
	{0x3c02, 0x10},
	{0x3c03, 0x10},
	{0x3c04, 0x10},
	{0x3c05, 0x01},
	{0x3c06, 0x00},
	{0x3c07, 0x00},
	{0x3c08, 0x03},
	{0x3c09, 0xff},
	{0x3c0a, 0x01},
	{0x3c0b, 0x00},
	{0x3c0c, 0x00},
	{0x3c0d, 0x03},
	{0x3c0e, 0xff},
	{0x3c0f, 0x20},
	{0x3f86, 0x01},
	{0x3f88, 0x00},
	{0x3f89, 0x01},
	{0x3f8e, 0x00},
	{0x3f8f, 0x01},
	{0x4d14, 0xa6},
	{0x4d29, 0xb0},
	{0x4d45, 0x74},
	{0x4d49, 0x00},
	{0x4d53, 0xb1},
	{0x4d55, 0x00},
	{0x4d5c, 0xa6},
	{0x4d71, 0xb0},
	{0x4d7b, 0x51},
	{0x4d8d, 0x86},
	{0x4d91, 0x00},
	{0x4d99, 0x3c},
	{0x4d9b, 0x17},
	{0x4d9d, 0x00},
	{0x4da4, 0xa6},
	{0x4db9, 0xb0},
	{0x4dd5, 0x72},
	{0x4dd9, 0x00},
	{0x4de3, 0xf5},
	{0x4de5, 0x00},
	{0x4dec, 0xa6},
	{0x4e01, 0xb0},
	{0x4e1d, 0x4a},
	{0x4e2b, 0x69},
	{0x4e2d, 0x00},
	{0x4e34, 0xa6},
	{0x4e49, 0xb0},
	{0x4e65, 0x49},
	{0x4e69, 0x00},
	{0x4e73, 0x7c},
	{0x4e75, 0x00},
	{0x4e81, 0x0d},
	{0x4e85, 0x51},
	{0x4e87, 0x82},
	{0x4e95, 0xbf},
	{0x4e97, 0x00},
	{0x5282, 0x01},
	{0x5715, 0x09},
	{0x5717, 0x93},
	{0x5729, 0x93},
	{0x572b, 0x0a},
	{0x572d, 0x0c},
	{0x572f, 0x93},
	{0x578f, 0x0d},
	{0x57bf, 0x5c},
	{0x5855, 0xa0},
	{0x5857, 0x82},
	{0x585b, 0x52},
	{0x585f, 0x52},
	{0x5861, 0x84},
	{0x5863, 0x9e},
	{0x586f, 0xa4},
	{0x5c49, 0x59},
	{0x5c4a, 0x01},
	{0x5c4b, 0x9c},
	{0x5d0a, 0x01},
	{0x5d0b, 0x93},
	{0x5d28, 0x01},
	{0x5d29, 0x93},
	{0x5d4a, 0x01},
	{0x5d4b, 0x93},
	{0x5d68, 0x01},
	{0x5d69, 0x93},
	{0x646f, 0x1e},
	{0x6607, 0x1e},
	{0x6630, 0x1e},
	{0x6659, 0x1e},
	{0x6682, 0x1e},
	{0x66ab, 0x1e},
	{0x66d4, 0x1e},
	{0x66fd, 0x1e},
	{0x6726, 0x1e},
	{0x674f, 0x1e},
	{0x6778, 0x1e},
	{0x6c1c, 0x00},
	{0x6c1d, 0x01},
	{0x6c1e, 0x03},
	{0x6c1f, 0x04},
	{0x6c5c, 0x68},
	{0x6c5d, 0x74},
	{0x6c5e, 0x12},
	{0x6c60, 0x95},
	{0x6c61, 0x1b},
	{0x6c63, 0x1e},
	{0x6c64, 0x15},
	{0x6c65, 0x03},
	{0x6c66, 0x81},
	{0x6c67, 0x85},
	{0x6c68, 0x4a},
	{0x6c6a, 0x08},
	{0x6c6b, 0x06},
	{0x6c6c, 0x49},
	{0x6c6d, 0x20},
	{0x6c6e, 0x99},
	{0x6c6f, 0x13},
	{0x6c71, 0x43},
	{0x6c72, 0x62},
	{0x6c73, 0x5e},
	{0x6c74, 0x78},
	{0x6c76, 0x74},
	{0x6c77, 0xf9},
	{0x6c79, 0xb0},
	{0x6c7a, 0x54},
	{0x6c7b, 0x8e},
	{0x6c7d, 0x95},
	{0x6c7e, 0x8b},
	{0x6c80, 0x2e},
	{0x6c81, 0x1d},
	{0x6c82, 0x44},
	{0x6c83, 0x81},
	{0x6c84, 0x45},
	{0x6c85, 0x62},
	{0x6c87, 0x0c},
	{0x6c88, 0x86},
	{0x6c89, 0x51},
	{0x6c8a, 0x20},
	{0x6c8b, 0x89},
	{0x6c8c, 0x19},
	{0x6c8e, 0x45},
	{0x6c8f, 0x02},
	{0x6c90, 0xa2},
	{0x6c91, 0x48},
	{0x6c92, 0x1c},
	{0x6c94, 0xb9},
	{0x6c96, 0x60},
	{0x6c97, 0x73},
	{0x6c98, 0x02},
	{0x6c99, 0x05},
	{0x6c9a, 0x89},
	{0x6c9b, 0x48},
	{0x6c9c, 0xc4},
	{0x6c9d, 0x1c},
	{0x6c9e, 0x1c},
	{0x6c9f, 0xc6},
	{0x6ca0, 0x80},
	{0x6ca1, 0xe5},
	{0x6ca2, 0x56},
	{0x6ca4, 0x07},
	{0x6ca5, 0x85},
	{0x6ca6, 0x30},
	{0x6ca7, 0x60},
	{0x6ca8, 0x81},
	{0x6ca9, 0x15},
	{0x6cab, 0x43},
	{0x6cac, 0x62},
	{0x6cad, 0x58},
	{0x6cae, 0x48},
	{0x6caf, 0x22},
	{0x6cb0, 0xa5},
	{0x6cb1, 0xfc},
	{0x6cb2, 0xd0},
	{0x6cb3, 0x68},
	{0x6cb4, 0x63},
	{0x6cb5, 0x8a},
	{0x6cb6, 0x05},
	{0x6cb7, 0x09},
	{0x6cb8, 0x4b},
	{0x6cba, 0x1e},
	{0x6cbb, 0x18},
	{0x6cbc, 0xe2},
	{0x6cbd, 0x81},
	{0x6cbe, 0x4a},
	{0x6cbf, 0x56},
	{0x6cc1, 0x08},
	{0x6cc2, 0x06},
	{0x6cc3, 0x38},
	{0x6cc4, 0xe0},
	{0x6cc5, 0x82},
	{0x6cc6, 0x96},
	{0x6cc8, 0x43},
	{0x6cc9, 0x62},
	{0x6cca, 0x5a},
	{0x6ccb, 0x28},
	{0x6ccc, 0x22},
	{0x6ccd, 0x75},
	{0x6cce, 0xf9},
	{0x6cd0, 0x60},
	{0x6cd1, 0x53},
	{0x6cd2, 0x82},
	{0x6cd3, 0x05},
	{0x6cd4, 0x89},
	{0x6cd5, 0x38},
	{0x6cd6, 0xc4},
	{0x6cd7, 0x1c},
	{0x6cd8, 0x18},
	{0x6cd9, 0xe3},
	{0x6cda, 0x80},
	{0x6cdb, 0xe5},
	{0x6cdc, 0x52},
	{0x6cde, 0x07},
	{0x6cdf, 0x85},
	{0x6ce0, 0x38},
	{0x6ce1, 0xe0},
	{0x6ce2, 0x81},
	{0x6ce3, 0x15},
	{0x6ce5, 0x43},
	{0x6ce6, 0x62},
	{0x6ce7, 0x5a},
	{0x6ce8, 0x88},
	{0x6ce9, 0x22},
	{0x6cea, 0xa5},
	{0x6ceb, 0x69},
	{0x6ced, 0x70},
	{0x6cee, 0x63},
	{0x6cef, 0x86},
	{0x6cf0, 0x05},
	{0x6cf1, 0x09},
	{0x6cf2, 0x4b},
	{0x6cf4, 0x1e},
	{0x6cf5, 0x18},
	{0x6cf6, 0xe2},
	{0x6cf7, 0x81},
	{0x6cf8, 0x6a},
	{0x6cf9, 0x52},
	{0x6cfb, 0x08},
	{0x6e47, 0x01},
	{0x6f29, 0x07},
	{0x6f2a, 0x08},
	{0x7100, 0x06},
	{0x7101, 0x41},
	{0x7102, 0x20},
	{0x7103, 0x92},
	{0x7104, 0x95},
	{0x7106, 0x43},
	{0x7107, 0x62},
	{0x7108, 0x5a},
	{0x7109, 0x88},
	{0x710a, 0x22},
	{0x710b, 0x75},
	{0x710c, 0xb9},
	{0x710e, 0x68},
	{0x710f, 0x53},
	{0x7110, 0x06},
	{0x7111, 0x05},
	{0x7112, 0x89},
	{0x7113, 0x08},
	{0x7114, 0x84},
	{0x7115, 0x1e},
	{0x7116, 0x1c},
	{0x7117, 0xc2},
	{0x7118, 0x80},
	{0x7119, 0xe5},
	{0x711a, 0x46},
	{0x711c, 0x07},
	{0x711d, 0x86},
	{0x711e, 0x30},
	{0x711f, 0xe0},
	{0x7120, 0x61},
	{0x7121, 0x11},
	{0x7123, 0x43},
	{0x7124, 0xa2},
	{0x7125, 0x58},
	{0x7126, 0x68},
	{0x7127, 0x28},
	{0x7128, 0x64},
	{0x7129, 0xb9},
	{0x712b, 0x68},
	{0x712c, 0x53},
	{0x712d, 0x06},
	{0x712e, 0x04},
	{0x712f, 0x89},
	{0x7130, 0x0b},
	{0x7132, 0x1e},
	{0x7133, 0x1c},
	{0x7134, 0xc2},
	{0x7135, 0x81},
	{0x7136, 0x65},
	{0x7137, 0x46},
	{0x7139, 0x08},
	{0x713a, 0x86},
	{0x713b, 0x38},
	{0x713c, 0xe0},
	{0x713d, 0xa1},
	{0x713e, 0x12},
	{0x7140, 0x43},
	{0x7141, 0xa2},
	{0x7142, 0x58},
	{0x7143, 0x68},
	{0x7144, 0x28},
	{0x7145, 0x64},
	{0x7146, 0xb9},
	{0x7148, 0x70},
	{0x7149, 0x63},
	{0x714a, 0x0e},
	{0x714b, 0x05},
	{0x714c, 0x89},
	{0x714d, 0x28},
	{0x714e, 0x84},
	{0x714f, 0x20},
	{0x7150, 0x1c},
	{0x7151, 0xe3},
	{0x7152, 0x80},
	{0x7153, 0xe5},
	{0x7154, 0x4e},
	{0x7156, 0x08},
	{0x7157, 0x86},
	{0x7158, 0x39},
	{0x7159, 0x20},
	{0x715a, 0x61},
	{0x715b, 0x14},
	{0x715d, 0x44},
	{0x715e, 0x02},
	{0x715f, 0x5a},
	{0x7160, 0x78},
	{0x7161, 0x1c},
	{0x7162, 0xa5},
	{0x7163, 0x79},
	{0x7165, 0x80},
	{0x7166, 0x63},
	{0x7167, 0x8e},
	{0x7168, 0x07},
	{0x7169, 0x09},
	{0x716a, 0x3b},
	{0x716c, 0x22},
	{0x716d, 0x18},
	{0x716e, 0xe4},
	{0x716f, 0x81},
	{0x7170, 0xa5},
	{0x7171, 0x52},
	{0x7173, 0x09},
	{0x7174, 0x86},
	{0x7175, 0x41},
	{0x7176, 0x60},
	{0x7177, 0x72},
	{0x7178, 0x14},
	{0x717e, 0x1c},
	{0x7180, 0x79},
	{0x7189, 0xa2},
	{0x71c4, 0xe4},
	{0x71c9, 0xc9},
	{0x71cb, 0x3b},
	{0x71cd, 0x9d},
	{0x71ce, 0x53},
	{0x71d0, 0xc9},
	{0x71d2, 0x1b},
	{0x71d4, 0x9d},
	{0x71d5, 0x63},
	{0x71d7, 0xc9},
	{0x71d9, 0xe2},
	{0x71da, 0x75},
	{0x71e7, 0xda},
	{0x71ec, 0xda},
	{0x895c, 0x01},
	{0x895d, 0x00},
	{0x8962, 0x06},
	{0x8967, 0x10},
	{0x896b, 0x0d},
	{0x896f, 0x25},
	{0x8976, 0x00},
	{0x8977, 0x00},
	{0x9004, 0x14},
	{0x9200, 0xf4},
	{0x9201, 0xa7},
	{0x9202, 0xf4},
	{0x9203, 0xaa},
	{0x9204, 0xf4},
	{0x9205, 0xad},
	{0x9206, 0xf4},
	{0x9207, 0xb0},
	{0x9208, 0xf4},
	{0x9209, 0xb3},
	{0x920a, 0xb7},
	{0x920b, 0x34},
	{0x920c, 0xb7},
	{0x920d, 0x36},
	{0x920e, 0xb7},
	{0x920f, 0x37},
	{0x9210, 0xb7},
	{0x9211, 0x38},
	{0x9212, 0xb7},
	{0x9213, 0x39},
	{0x9214, 0xb7},
	{0x9215, 0x3a},
	{0x9216, 0xb7},
	{0x9217, 0x3c},
	{0x9218, 0xb7},
	{0x9219, 0x3d},
	{0x921a, 0xb7},
	{0x921b, 0x3e},
	{0x921c, 0xb7},
	{0x921d, 0x3f},
	{0x921e, 0x77},
	{0x921f, 0x77},
	{0x9222, 0xc4},
	{0x9223, 0x4b},
	{0x9224, 0xc4},
	{0x9225, 0x4c},
	{0x9226, 0xc4},
	{0x9227, 0x4d},
	{0x9385, 0xe6},
	{0x9387, 0x55},
	{0x9389, 0x55},
	{0x938b, 0x55},
	{0x938d, 0x50},
	{0x938f, 0x3c},
	{0x9391, 0x3c},
	{0x9393, 0x32},
	{0x9395, 0x26},
	{0x9397, 0x26},
	{0x9399, 0xa0},
	{0x939b, 0x78},
	{0x939d, 0x46},
	{0x939f, 0x26},
	{0x93a1, 0x26},
	{0x93a3, 0xb4},
	{0x93a5, 0x8c},
	{0x93a7, 0x5a},
	{0x93a9, 0x26},
	{0x93ab, 0x26},
	{0x93ad, 0xb4},
	{0x93af, 0x8c},
	{0x93b1, 0x70},
	{0x93b3, 0x26},
	{0x93b5, 0x26},
	{0x93b7, 0x64},
	{0x93b9, 0x64},
	{0x93bb, 0x50},
	{0x93bd, 0x26},
	{0x93bf, 0x26},
	{0x93c1, 0x78},
	{0x93c3, 0x78},
	{0x93c5, 0x5a},
	{0x93c7, 0x26},
	{0x93c9, 0x26},
	{0x93cb, 0x8c},
	{0x93cd, 0x8c},
	{0x93cf, 0x78},
	{0x93d1, 0x26},
	{0x93d3, 0x26},
	{0x93d5, 0x78},
	{0x93d7, 0x78},
	{0x93d9, 0x5a},
	{0x93db, 0x26},
	{0x93dd, 0x26},
	{0x93df, 0x50},
	{0x93e1, 0x50},
	{0x93e3, 0x50},
	{0x93e5, 0x26},
	{0x93e7, 0x26},
	{0x9810, 0x14},
	{0x9814, 0x14},
	{0x99b2, 0x20},
	{0x99b3, 0x0f},
	{0x99b4, 0x0f},
	{0x99b5, 0x0f},
	{0x99b6, 0x0f},
	{0x99e4, 0x0f},
	{0x99e5, 0x0f},
	{0x99e6, 0x0f},
	{0x99e7, 0x0f},
	{0x99e8, 0x0f},
	{0x99e9, 0x0f},
	{0x99ea, 0x0f},
	{0x99eb, 0x0f},
	{0x99ec, 0x0f},
	{0x99ed, 0x0f},
	{0xbc76, 0x0f},
	{0xbc77, 0x88},
	{0xbc79, 0xa0},
	{0xbc7b, 0x78},
	{0xbc7c, 0x10},
	{0xbc7d, 0xa0},
	{0xbc7f, 0x30},
	{0xc020, 0x01},
	{0xc027, 0x00},
	{0xc13c, 0x01},
	{0xc140, 0x08},
	{0xc141, 0x30},
	{0xc142, 0x07},
	{0xc143, 0x01},
	{0xc145, 0x00},
	{0xc146, 0x01},
	{0xc149, 0x00},
	{0xc448, 0x01},
	{0xc44b, 0x05},
	{0xc44c, 0x05},
	{0xc44d, 0x2d},
	{0xc44f, 0x01},
	{0xc451, 0x00},
	{0xc452, 0x01},
	{0xc455, 0x00},
	{0xc61d, 0x00},
	{0xc625, 0x00},
	{0xc638, 0x03},
	{0xc63b, 0x01},
	{0xe286, 0x31},
	{0xe2a6, 0x32},
	{0xe2c6, 0x33},
	{0xec00, 0x01},
	{0x9852, 0x00},
	{0x9954, 0x0f},
	{0xa7ad, 0x01},
	{0xa7cb, 0x01},
	{0xae09, 0xff},
	{0xae0a, 0xff},
	{0xae12, 0x58},
	{0xae13, 0x58},
	{0xae15, 0x10},
	{0xae16, 0x10},
	{0xaf05, 0x48},
	{0xb07c, 0x02},
	{0x0138, 0x01},
	{REG_NULL, 0x00},
};

static const struct regval imx586_4000x3000_regs[] = {
	{0x0112, 0x0a},
	{0x0113, 0x0a},
	{0x0114, 0x02},
	{0x0342, 0x1e},
	{0x0343, 0xc0},
	{0x0340, 0x0c},
	{0x0341, 0x00},
	{0x0344, 0x00},
	{0x0345, 0x00},
	{0x0346, 0x00},
	{0x0347, 0x00},
	{0x0348, 0x1f},
	{0x0349, 0x3f},
	{0x034a, 0x17},
	{0x034b, 0x6f},
	{0x0220, 0x62},
	{0x0222, 0x01},
	{0x0900, 0x01},
	{0x0901, 0x22},
	{0x0902, 0x08},
	{0x3140, 0x00},
	{0x3246, 0x81},
	{0x3247, 0x81},
	{0x3f15, 0x00},
	{0x0401, 0x00},
	{0x0404, 0x00},
	{0x0405, 0x10},
	{0x0408, 0x00},
	{0x0409, 0x00},
	{0x040a, 0x00},
	{0x040b, 0x00},
	{0x040c, 0x0f},
	{0x040d, 0xa0},
	{0x040e, 0x0b},
	{0x040f, 0xb8},
	{0x034c, 0x0f},
	{0x034d, 0xa0},
	{0x034e, 0x0b},
	{0x034f, 0xb8},
	{0x0301, 0x05},
	{0x0303, 0x04},
	{0x0305, 0x02},
	{0x0306, 0x00},
	{0x0307, 0xbd},
	{0x030b, 0x02},
	{0x030d, 0x04},
	{0x030e, 0x01},
	{0x030f, 0x23},
	{0x0310, 0x01},
	{0x3620, 0x00},
	{0x3621, 0x00},
	{0x3c11, 0x04},
	{0x3c12, 0x03},
	{0x3c13, 0x2d},
	{0x3f0c, 0x01},
	{0x3f14, 0x00},
	{0x3f80, 0x01},
	{0x3f81, 0x90},
	{0x3f8c, 0x00},
	{0x3f8d, 0x14},
	{0x3ff8, 0x01},
	{0x3ff9, 0x2a},
	{0x3ffe, 0x00},
	{0x3fff, 0x6c},
	{0x0202, 0x0b},
	{0x0203, 0xd0},
	{0x0224, 0x01},
	{0x0225, 0xf4},
	{0x3fe0, 0x01},
	{0x3fe1, 0xf4},
	{0x0204, 0x00},
	{0x0205, 0x70},
	{0x0216, 0x00},
	{0x0217, 0x70},
	{0x0218, 0x01},
	{0x0219, 0x00},
	{0x020e, 0x01},
	{0x020f, 0x00},
	{0x0210, 0x01},
	{0x0211, 0x00},
	{0x0212, 0x01},
	{0x0213, 0x00},
	{0x0214, 0x01},
	{0x0215, 0x00},
	{0x3fe2, 0x00},
	{0x3fe3, 0x70},
	{0x3fe4, 0x01},
	{0x3fe5, 0x00},
	{0x3e20, 0x02},
	{0x3e37, 0x00},
	{0x3e20, 0x02},
	{0x3e3b, 0x01},
	{0x4434, 0x01},
	{0x4435, 0xf0},
	{0xa569, 0x06},
	{0xa56a, 0x13},
	{0xa56b, 0x13},
	{0xa679, 0x20},
	{0xea4b, 0x00},
	{0xea4c, 0x00},
	{0xea4d, 0x00},
	{0xea4e, 0x00},
	{0x0808, 0x02},
	{0x084e, 0x00},
	{0x084f, 0x06},
	{0x0850, 0x00},
	{0x0851, 0x0a},
	{0x0852, 0x00},
	{0x0853, 0x14},
	{0x0854, 0x00},
	{0x0855, 0x14},
	{0x0858, 0x00},
	{0x0859, 0x0e},
	{REG_NULL, 0x00},
};

static const struct imx586_mode imx586_supported_modes[] = {
	{
		/* 4000x3000 2x2 binned quad-Bayer (crux OEM C-PHY table 0x14f) */
		.width		= 4000,
		.height		= 3000,
		.hts_def	= 0x1EC0,
		.vts_def	= 0x0C00,
		/* V4L2 exposure is integration time in lines (written to 0x0202). */
		.exp_def	= 0x30,
		.link_freq_index = 0,
		.global_regs	= imx586_linear_10bit_global_regs,
		.mode_regs	= imx586_4000x3000_regs,
	},
};

/* ------------------------------------------------------------------ */
/* I2C register access helpers                                          */
/* ------------------------------------------------------------------ */

static int imx586_write_reg(struct i2c_client *client, u16 reg, u8 val)
{
	u8 buf[3];

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;
	buf[2] = val;

	if (i2c_master_send(client, buf, 3) != 3)
		return -EIO;

	return 0;
}

static int imx586_read_reg(struct i2c_client *client, u16 reg, u8 *val)
{
	struct i2c_msg msgs[2];
	__be16 reg_addr_be = cpu_to_be16(reg);
	int ret, i;

	msgs[0].addr	= client->addr;
	msgs[0].flags	= 0;
	msgs[0].len	= 2;
	msgs[0].buf	= (u8 *)&reg_addr_be;

	msgs[1].addr	= client->addr;
	msgs[1].flags	= I2C_M_RD;
	msgs[1].len	= 1;
	msgs[1].buf	= val;

	for (i = 0; i < 3; i++) {
		ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs))
			return 0;
	}

	return -EIO;
}

static int imx586_write_array(struct i2c_client *client,
			      const struct regval *regs)
{
	int ret = 0;
	unsigned int i;

	for (i = 0; ret == 0 && regs[i].addr != REG_NULL; i++) {
		if (unlikely(regs[i].addr == REG_DELAY)) {
			usleep_range(regs[i].val * 1000,
				     regs[i].val * 1000 + 500);
		} else {
			ret = imx586_write_reg(client, regs[i].addr,
					       regs[i].val);
		}
	}

	return ret;
}

/* ------------------------------------------------------------------ */
/* Control helpers                                                      */
/* ------------------------------------------------------------------ */

static void imx586_update_controls(struct imx586 *imx586,
				   const struct imx586_mode *mode)
{
	u32 hblank = mode->hts_def - mode->width;
	u32 vblank = mode->vts_def - mode->height;
	u32 exposure_max = mode->vts_def - IMX586_EXPOSURE_MARGIN;

	__v4l2_ctrl_s_ctrl(imx586->link_freq, mode->link_freq_index);
	__v4l2_ctrl_s_ctrl_int64(imx586->pixel_rate,
				 IMX586_PIXEL_RATE_400_10BIT);
	__v4l2_ctrl_modify_range(imx586->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(imx586->vblank, vblank,
				 IMX586_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(imx586->vblank, vblank);
	__v4l2_ctrl_modify_range(imx586->exposure, IMX586_EXPOSURE_MIN,
				 exposure_max, IMX586_EXPOSURE_STEP,
				 min_t(u32, mode->exp_def, exposure_max));
	__v4l2_ctrl_s_ctrl(imx586->exposure,
			   min_t(u32, mode->exp_def, exposure_max));
}

/* ------------------------------------------------------------------ */
/* v4l2_ctrl_ops                                                        */
/* ------------------------------------------------------------------ */

static int imx586_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx586 *imx586 =
		container_of(ctrl->handler, struct imx586, ctrl_handler);
	const struct imx586_mode *mode = imx586->mode;
	u32 vts, again_reg;
	u32 dgain;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 exposure_max = mode->height + ctrl->val -
				   IMX586_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(imx586->exposure,
					 IMX586_EXPOSURE_MIN, exposure_max,
					 IMX586_EXPOSURE_STEP,
					 imx586->exposure->default_value);
	}

	ret = pm_runtime_get_if_active(imx586->dev);
	if (!ret)
		return 0;
	if (ret < 0)
		return ret;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE: {
		/*
		 * IMX586 0x0202/0x0203 is the integration time in lines
		 * directly (not SHR0 = VTS - exposure): the mode table sets
		 * 0x0bd0 = 3024 with VTS 3072 (near full-frame), and the
		 * stock Intel driver writes the control value as-is.
		 */
		u32 exp = ctrl->val;

		dev_info(imx586->dev,
			 "set exposure=%u lines (vts=%u)\n",
			 exp, mode->height + imx586->vblank->val);
		ret = imx586_write_reg(imx586->client, IMX586_REG_EXPOSURE_H,
				       (exp >> 8) & 0xff);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_EXPOSURE_L,
					exp & 0xff);
		break;
	}

	case V4L2_CID_ANALOGUE_GAIN:
		/*
		 * Sony IMX gain register is an attenuation code:
		 *   reg = 1024 - 1024 * 16 / gain_val
		 * where gain_val is the linear multiplier * 16 exposed
		 * via V4L2_CID_ANALOGUE_GAIN (range 0x10..0x400).
		 */
		if (ctrl->val > IMX586_GAIN_MAX)
			ctrl->val = IMX586_GAIN_MAX;
		if (ctrl->val < IMX586_GAIN_MIN)
			ctrl->val = IMX586_GAIN_MIN;
		again_reg = 1024 - 1024 * 16 / ctrl->val;
		dev_info(imx586->dev, "set analogue_gain=%u reg=0x%x\n",
			 ctrl->val, again_reg);
		ret = imx586_write_reg(imx586->client, IMX586_REG_GAIN_H,
				       (again_reg >> 8) & 0x03);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_GAIN_L,
					again_reg & 0xff);
		break;

	case V4L2_CID_DIGITAL_GAIN:
		/*
		 * Write the same 16-bit digital gain value to all four
		 * Bayer channels (GR, R, B, GB) in 8.8 fixed-point format.
		 */
		dgain = ctrl->val;
		ret = imx586_write_reg(imx586->client, IMX586_REG_DGAINGR_H,
				       (dgain >> 8) & 0x0f);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINGR_L,
					dgain & 0xff);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINR_H,
					(dgain >> 8) & 0x0f);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINR_L,
					dgain & 0xff);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINB_H,
					(dgain >> 8) & 0x0f);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINB_L,
					dgain & 0xff);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINGB_H,
					(dgain >> 8) & 0x0f);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_DGAINGB_L,
					dgain & 0xff);
		break;

	case V4L2_CID_VBLANK:
		vts = mode->height + ctrl->val;
		ret = imx586_write_reg(imx586->client, IMX586_REG_VTS_H,
				       (vts >> 8) & 0xff);
		ret |= imx586_write_reg(imx586->client, IMX586_REG_VTS_L,
					vts & 0xff);
		break;

	case V4L2_CID_TEST_PATTERN:
		if (ctrl->val)
			ret = imx586_write_reg(imx586->client,
					       IMX586_REG_TEST_PATTERN,
					       (ctrl->val - 1) |
					       IMX586_TEST_PATTERN_ENABLE);
		else
			ret = imx586_write_reg(imx586->client,
					       IMX586_REG_TEST_PATTERN,
					       IMX586_TEST_PATTERN_DISABLE);
		break;

	default:
		ret = 0;
		break;
	}

	pm_runtime_put(imx586->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx586_ctrl_ops = {
	.s_ctrl = imx586_set_ctrl,
};

/* ------------------------------------------------------------------ */
/* Control initialisation                                               */
/* ------------------------------------------------------------------ */

static int imx586_init_controls(struct imx586 *imx586)
{
	struct v4l2_ctrl_handler *hdlr = &imx586->ctrl_handler;
	const struct imx586_mode *mode = imx586->mode;
	u32 hblank = mode->hts_def - mode->width;
	u32 vblank = mode->vts_def - mode->height;
	u32 exposure_max = mode->vts_def - IMX586_EXPOSURE_MARGIN;
	struct v4l2_fwnode_device_properties props;
	int ret;

	/* 8 controls: LINK_FREQ, PIXEL_RATE, HBLANK, VBLANK,
	 * EXPOSURE, ANALOGUE_GAIN, DIGITAL_GAIN, TEST_PATTERN */
	v4l2_ctrl_handler_init(hdlr, 8);

	imx586->link_freq =
		v4l2_ctrl_new_int_menu(hdlr, &imx586_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(imx586_link_freq_menu) - 1,
				       mode->link_freq_index,
				       imx586_link_freq_menu);
	if (imx586->link_freq)
		imx586->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx586->pixel_rate =
		v4l2_ctrl_new_std(hdlr, &imx586_ctrl_ops,
				  V4L2_CID_PIXEL_RATE,
				  IMX586_PIXEL_RATE_400_10BIT,
				  IMX586_PIXEL_RATE_400_10BIT, 1,
				  IMX586_PIXEL_RATE_400_10BIT);
	if (imx586->pixel_rate)
		imx586->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx586->hblank =
		v4l2_ctrl_new_std(hdlr, &imx586_ctrl_ops,
				  V4L2_CID_HBLANK, hblank, hblank, 1, hblank);
	if (imx586->hblank)
		imx586->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx586->vblank =
		v4l2_ctrl_new_std(hdlr, &imx586_ctrl_ops,
				  V4L2_CID_VBLANK, vblank,
				  IMX586_VTS_MAX - mode->height, 1, vblank);

	imx586->exposure =
		v4l2_ctrl_new_std(hdlr, &imx586_ctrl_ops,
				  V4L2_CID_EXPOSURE,
				  IMX586_EXPOSURE_MIN, exposure_max,
				  IMX586_EXPOSURE_STEP,
				  min_t(u32, mode->exp_def, exposure_max));

	imx586->anal_gain =
		v4l2_ctrl_new_std(hdlr, &imx586_ctrl_ops,
				  V4L2_CID_ANALOGUE_GAIN,
				  IMX586_GAIN_MIN, IMX586_GAIN_MAX,
				  IMX586_GAIN_STEP, IMX586_GAIN_DEFAULT);

	imx586->digi_gain =
		v4l2_ctrl_new_std(hdlr, &imx586_ctrl_ops,
				  V4L2_CID_DIGITAL_GAIN,
				  IMX586_DGAIN_MIN, IMX586_DGAIN_MAX,
				  1, IMX586_DGAIN_DEFAULT);

	imx586->test_pattern =
		v4l2_ctrl_new_std_menu_items(hdlr, &imx586_ctrl_ops,
					     V4L2_CID_TEST_PATTERN,
					     ARRAY_SIZE(imx586_test_pattern_menu) - 1,
					     0, 0, imx586_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(imx586->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdlr, &imx586_ctrl_ops, &props);
	if (ret)
		goto err_free;

	if (hdlr->error) {
		ret = hdlr->error;
		goto err_free;
	}

	imx586->sd.ctrl_handler = hdlr;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdlr);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Pad format helpers                                                   */
/* ------------------------------------------------------------------ */

static void imx586_fill_pad_format(const struct imx586_mode *mode,
				   struct v4l2_mbus_framefmt *fmt)
{
	fmt->code	  = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->width	  = mode->width;
	fmt->height	  = mode->height;
	fmt->field	  = V4L2_FIELD_NONE;
	fmt->colorspace	  = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc	  = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func	  = V4L2_XFER_FUNC_NONE;
}

static const struct imx586_mode *imx586_find_mode(u32 width, u32 height)
{
	const struct imx586_mode *best = &imx586_supported_modes[0];
	u32 best_delta = U32_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(imx586_supported_modes); i++) {
		const struct imx586_mode *m = &imx586_supported_modes[i];
		u32 delta = abs((int)m->width  - (int)width) +
			    abs((int)m->height - (int)height);

		if (delta < best_delta) {
			best = m;
			best_delta = delta;
		}
	}

	return best;
}

/* ------------------------------------------------------------------ */
/* Subdev pad ops                                                        */
/* ------------------------------------------------------------------ */

static int imx586_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx586 *imx586 = to_imx586(sd);
	const struct imx586_mode *mode;

	/* Only SRGGB10 is supported; ignore requested code */
	mode = imx586_find_mode(fmt->format.width, fmt->format.height);
	imx586_fill_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx586->mode != mode) {
		imx586->mode = mode;
		imx586_update_controls(imx586, mode);
	}

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int imx586_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;

	return 0;
}

static int imx586_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	if (fse->index >= ARRAY_SIZE(imx586_supported_modes))
		return -EINVAL;

	fse->min_width  = imx586_supported_modes[fse->index].width;
	fse->max_width  = imx586_supported_modes[fse->index].width;
	fse->min_height = imx586_supported_modes[fse->index].height;
	fse->max_height = imx586_supported_modes[fse->index].height;

	return 0;
}

static int imx586_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	if (sel->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = (struct v4l2_rect) {
			.left = 0,
			.top = 0,
			.width = IMX586_NATIVE_WIDTH,
			.height = IMX586_NATIVE_HEIGHT,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx586_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	struct imx586 *imx586 = to_imx586(sd);

	if (pad)
		return -EINVAL;

	*config = (struct v4l2_mbus_config){
		.type	   = V4L2_MBUS_CSI2_CPHY,
		.link_freq = imx586_link_freq_menu[imx586->mode->link_freq_index],
	};
	config->bus.mipi_csi2.num_data_lanes = IMX586_DATA_LANES;

	return 0;
}

/* ------------------------------------------------------------------ */
/* Streaming                                                            */
/* ------------------------------------------------------------------ */


static int imx586_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx586 *imx586 = to_imx586(sd);
	int ret;

	ret = pm_runtime_resume_and_get(imx586->dev);
	if (ret)
		return ret;

	ret = imx586_write_array(imx586->client,
				 imx586->mode->global_regs);
	if (ret)
		goto err_pm;

	ret = imx586_write_array(imx586->client, imx586->mode->mode_regs);
	if (ret)
		goto err_pm;

	dev_info(imx586->dev,
		 "enable_streams: mode=%ux%u exposure=%d gain=%d test_pattern=%d\n",
		 imx586->mode->width, imx586->mode->height,
		 imx586->exposure->val, imx586->anal_gain->val,
		 imx586->test_pattern->val);

	ret = __v4l2_ctrl_handler_setup(&imx586->ctrl_handler);
	if (ret)
		goto err_pm;

	ret = imx586_write_reg(imx586->client, IMX586_REG_CTRL_MODE,
			       IMX586_MODE_STREAMING);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	dev_err(imx586->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx586->dev);
	return ret;
}

static int imx586_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx586 *imx586 = to_imx586(sd);
	int ret;

	ret = imx586_write_reg(imx586->client, IMX586_REG_CTRL_MODE,
			       IMX586_MODE_SW_STANDBY);
	if (ret)
		dev_err(imx586->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(imx586->dev);

	return ret;
}

/* ------------------------------------------------------------------ */
/* init_state                                                           */
/* ------------------------------------------------------------------ */

static int imx586_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx586 *imx586 = to_imx586(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad   = 0,
	};

	imx586_fill_pad_format(imx586->mode, &fmt.format);
	imx586_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

/* ------------------------------------------------------------------ */
/* Subdev ops tables                                                    */
/* ------------------------------------------------------------------ */

static const struct v4l2_subdev_video_ops imx586_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx586_pad_ops = {
	.set_fmt	  = imx586_set_pad_format,
	.get_fmt	  = v4l2_subdev_get_fmt,
	.enum_mbus_code	  = imx586_enum_mbus_code,
	.enum_frame_size  = imx586_enum_frame_size,
	.get_selection	  = imx586_get_selection,
	.get_mbus_config  = imx586_get_mbus_config,
	.enable_streams	  = imx586_enable_streams,
	.disable_streams  = imx586_disable_streams,
};

static const struct v4l2_subdev_ops imx586_subdev_ops = {
	.video = &imx586_video_ops,
	.pad   = &imx586_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx586_internal_ops = {
	.init_state = imx586_init_state,
};

static const struct media_entity_operations imx586_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* ------------------------------------------------------------------ */
/* Power management                                                     */
/* ------------------------------------------------------------------ */

static int imx586_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx586 *imx586 = to_imx586(sd);
	u32 delay_us;
	int ret;

	ret = clk_prepare_enable(imx586->xvclk);
	if (ret) {
		dev_err(dev, "failed to enable xvclk: %d\n", ret);
		return ret;
	}

	/*
	 * gpiod logical values: 1 = asserted (chip held in reset); the DT
	 * flag (GPIO_ACTIVE_LOW on raphael) supplies the physical polarity.
	 */
	if (!IS_ERR_OR_NULL(imx586->reset_gpio))
		gpiod_set_value_cansleep(imx586->reset_gpio, 1);

	ret = regulator_bulk_enable(IMX586_NUM_SUPPLIES, imx586->supplies);
	if (ret) {
		dev_err(dev, "failed to enable supplies: %d\n", ret);
		goto disable_clk;
	}

	/* Release reset after supplies are stable */
	if (!IS_ERR_OR_NULL(imx586->reset_gpio))
		gpiod_set_value_cansleep(imx586->reset_gpio, 0);

	/* Wait >=8 ms for supplies and reset to settle */
	usleep_range(8000, 10000);

	if (!IS_ERR_OR_NULL(imx586->pwdn_gpio))
		gpiod_set_value_cansleep(imx586->pwdn_gpio, 1);

	/* 8192 XVCLK cycles before first I2C transaction */
	delay_us = DIV_ROUND_UP(8192UL * 1000000UL, IMX586_XVCLK_FREQ);
	usleep_range(delay_us, delay_us * 2);

	return 0;

disable_clk:
	clk_disable_unprepare(imx586->xvclk);
	return ret;
}

static int imx586_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx586 *imx586 = to_imx586(sd);

	if (!IS_ERR_OR_NULL(imx586->pwdn_gpio))
		gpiod_set_value_cansleep(imx586->pwdn_gpio, 0);

	clk_disable_unprepare(imx586->xvclk);

	if (!IS_ERR_OR_NULL(imx586->reset_gpio))
		gpiod_set_value_cansleep(imx586->reset_gpio, 1);

	return regulator_bulk_disable(IMX586_NUM_SUPPLIES, imx586->supplies);
}

/* ------------------------------------------------------------------ */
/* Sensor identification                                                */
/* ------------------------------------------------------------------ */

static int imx586_identify_sensor(struct imx586 *imx586)
{
	struct device *dev = imx586->dev;
	u8 id_h, id_l;
	u16 chip_id;
	int ret;

	ret = imx586_read_reg(imx586->client, IMX586_REG_CHIP_ID_H, &id_h);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip id high\n");

	ret = imx586_read_reg(imx586->client, IMX586_REG_CHIP_ID_L, &id_l);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip id low\n");

	chip_id = ((u16)id_h << 8) | id_l;
	if (chip_id != IMX586_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "chip id mismatch: expected 0x%04x, got 0x%04x\n",
				     IMX586_CHIP_ID, chip_id);

	dev_info(dev, "detected Sony IMX586 sensor, chip id 0x%04x\n",
		 chip_id);
	return 0;
}

/* ------------------------------------------------------------------ */
/* fwnode / hardware configuration check                                */
/* ------------------------------------------------------------------ */

static int imx586_check_hwcfg(struct imx586 *imx586)
{
	struct fwnode_handle *fwnode = dev_fwnode(imx586->dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	unsigned long expected_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(imx586->dev, -EINVAL,
				     "no endpoint found in fwnode\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX586_DATA_LANES) {
		dev_err(imx586->dev,
			"only %u data lanes are supported, got %u\n",
			IMX586_DATA_LANES,
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx586->dev,
				       bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx586_link_freq_menu,
				       ARRAY_SIZE(imx586_link_freq_menu),
				       &freq_bitmap);
	if (ret)
		goto endpoint_free;

	expected_bitmap = GENMASK(ARRAY_SIZE(imx586_link_freq_menu) - 1, 0);
	if (freq_bitmap != expected_bitmap) {
		dev_err(imx586->dev,
			"not all link frequencies are listed in DT\n");
		ret = -EINVAL;
	}

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Probe / remove                                                       */
/* ------------------------------------------------------------------ */

static int imx586_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx586 *imx586;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx586 = devm_kzalloc(dev, sizeof(*imx586), GFP_KERNEL);
	if (!imx586)
		return -ENOMEM;

	imx586->dev    = dev;
	imx586->client = client;

	v4l2_i2c_subdev_init(&imx586->sd, client, &imx586_subdev_ops);

	/* Clock */
	imx586->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(imx586->xvclk))
		return dev_err_probe(dev, PTR_ERR(imx586->xvclk),
				     "failed to get xvclk\n");

	freq = clk_get_rate(imx586->xvclk);
	if (freq != IMX586_XVCLK_FREQ) {
		/*
		 * Warn and continue if within 1 % of the required rate;
		 * otherwise fail hard.
		 */
		long diff = (long)freq - (long)IMX586_XVCLK_FREQ;

		if (diff < 0)
			diff = -diff;
		if (diff * 100 <= (long)IMX586_XVCLK_FREQ) {
			dev_warn(dev,
				 "xvclk rate %lu Hz differs from expected %lu Hz (within 1%%)\n",
				 freq, IMX586_XVCLK_FREQ);
		} else {
			return dev_err_probe(dev, -EINVAL,
					     "xvclk rate %lu Hz not supported (expected %lu Hz)\n",
					     freq, IMX586_XVCLK_FREQ);
		}
	}

	/* Firmware-node / bus topology validation */
	ret = imx586_check_hwcfg(imx586);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to validate HW configuration\n");

	/* GPIOs (optional) */
	imx586->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						      GPIOD_OUT_LOW);
	if (IS_ERR(imx586->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx586->reset_gpio),
				     "failed to get reset GPIO\n");

	imx586->pwdn_gpio = devm_gpiod_get_optional(dev, "pwdn",
						     GPIOD_OUT_LOW);
	if (IS_ERR(imx586->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(imx586->pwdn_gpio),
				     "failed to get pwdn GPIO\n");

	/* Regulators */
	for (i = 0; i < IMX586_NUM_SUPPLIES; i++)
		imx586->supplies[i].supply = imx586_supply_names[i];

	ret = devm_regulator_bulk_get(dev, IMX586_NUM_SUPPLIES,
				      imx586->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	/* Default to the first (binned) mode */
	imx586->mode = &imx586_supported_modes[0];

	/* Initialise V4L2 controls before powering up */
	ret = imx586_init_controls(imx586);
	if (ret)
		return ret;

	/* Power on and identify */
	ret = imx586_power_on(dev);
	if (ret)
		goto free_ctrls;

	ret = imx586_identify_sensor(imx586);
	if (ret)
		goto power_off;

	/* Subdev setup */
	imx586->sd.state_lock   = imx586->ctrl_handler.lock;
	imx586->sd.internal_ops = &imx586_internal_ops;
	imx586->sd.flags	|= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx586->sd.entity.ops	= &imx586_entity_ops;
	imx586->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx586->pad.flags	= MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx586->sd.entity, 1, &imx586->pad);
	if (ret)
		goto power_off;

	ret = v4l2_subdev_init_finalize(&imx586->sd);
	if (ret)
		goto cleanup_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx586->sd);
	if (ret)
		goto cleanup_subdev;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

cleanup_subdev:
	v4l2_subdev_cleanup(&imx586->sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);

cleanup_entity:
	media_entity_cleanup(&imx586->sd.entity);

power_off:
	imx586_power_off(dev);

free_ctrls:
	v4l2_ctrl_handler_free(&imx586->ctrl_handler);

	return ret;
}

static void imx586_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx586 *imx586 = to_imx586(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(imx586->dev);
	if (!pm_runtime_status_suspended(imx586->dev)) {
		imx586_power_off(imx586->dev);
		pm_runtime_set_suspended(imx586->dev);
	}
}

/* ------------------------------------------------------------------ */
/* PM ops                                                               */
/* ------------------------------------------------------------------ */

static const struct dev_pm_ops imx586_pm_ops = {
	SET_RUNTIME_PM_OPS(imx586_power_off, imx586_power_on, NULL)
};

/* ------------------------------------------------------------------ */
/* Module boilerplate                                                   */
/* ------------------------------------------------------------------ */

static const struct of_device_id imx586_of_match[] = {
	{ .compatible = "sony,imx586" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx586_of_match);

static struct i2c_driver imx586_i2c_driver = {
	.driver = {
		.name		= "imx586",
		.pm		= &imx586_pm_ops,
		.of_match_table	= imx586_of_match,
	},
	.probe  = imx586_probe,
	.remove = imx586_remove,
};

module_i2c_driver(imx586_i2c_driver);

MODULE_DESCRIPTION("Sony IMX586 48MP quad-Bayer image sensor driver");
MODULE_LICENSE("GPL");
