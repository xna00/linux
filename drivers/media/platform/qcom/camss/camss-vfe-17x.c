// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-170.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */

#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/string.h>

#include "camss.h"
#include "camss-vfe.h"

#define VFE_GLOBAL_RESET_CMD			(0x018)
#define		GLOBAL_RESET_CMD_CORE		BIT(0)
#define		GLOBAL_RESET_CMD_CAMIF		BIT(1)
#define		GLOBAL_RESET_CMD_BUS		BIT(2)
#define		GLOBAL_RESET_CMD_BUS_BDG	BIT(3)
#define		GLOBAL_RESET_CMD_REGISTER	BIT(4)
#define		GLOBAL_RESET_CMD_PM		BIT(5)
#define		GLOBAL_RESET_CMD_BUS_MISR	BIT(6)
#define		GLOBAL_RESET_CMD_TESTGEN	BIT(7)
#define		GLOBAL_RESET_CMD_DSP		BIT(8)
#define		GLOBAL_RESET_CMD_IDLE_CGC	BIT(9)
#define		GLOBAL_RESET_CMD_RDI0		BIT(10)
#define		GLOBAL_RESET_CMD_RDI1		BIT(11)
#define		GLOBAL_RESET_CMD_RDI2		BIT(12)
#define		GLOBAL_RESET_CMD_RDI3		BIT(13)
#define		GLOBAL_RESET_CMD_VFE_DOMAIN	BIT(30)
#define		GLOBAL_RESET_CMD_RESET_BYPASS	BIT(31)

#define VFE_CORE_CFG				(0x050)
#define		CFG_PIXEL_PATTERN_YCBYCR	(0x4)
#define		CFG_PIXEL_PATTERN_YCRYCB	(0x5)
#define		CFG_PIXEL_PATTERN_CBYCRY	(0x6)
#define		CFG_PIXEL_PATTERN_CRYCBY	(0x7)
#define		CFG_COMPOSITE_REG_UPDATE_EN	BIT(4)

#define VFE_IRQ_CMD				(0x058)
#define		CMD_GLOBAL_CLEAR		BIT(0)

#define VFE_IRQ_MASK_0					(0x05c)
#define		MASK_0_CAMIF_SOF			BIT(0)
#define		MASK_0_CAMIF_EOF			BIT(1)
#define		MASK_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		MASK_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 8)
#define		MASK_0_IMAGE_COMPOSITE_DONE_n(n)	BIT((n) + 25)
#define		MASK_0_RESET_ACK			BIT(31)

#define VFE_IRQ_MASK_1					(0x060)
#define		MASK_1_CAMIF_ERROR			BIT(0)
#define		MASK_1_VIOLATION			BIT(7)
#define		MASK_1_BUS_BDG_HALT_ACK			BIT(8)
#define		MASK_1_IMAGE_MASTER_n_BUS_OVERFLOW(n)	BIT((n) + 9)
#define		MASK_1_RDI_SOF(n)			BIT((n) + 29)

#define VFE_IRQ_CLEAR_0					(0x064)
#define VFE_IRQ_CLEAR_1					(0x068)

#define VFE_IRQ_STATUS_0				(0x06c)
#define		STATUS_0_CAMIF_SOF			BIT(0)
#define		STATUS_0_CAMIF_REG_UPDATE		BIT(4)
#define		STATUS_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		STATUS_0_IMAGE_MASTER_PING_PONG(n)	BIT((n) + 8)
#define		STATUS_0_IMAGE_COMPOSITE_DONE(n)	BIT((n) + 25)
#define		STATUS_0_RESET_ACK			BIT(31)

#define VFE_IRQ_STATUS_1				(0x070)
#define		STATUS_1_VIOLATION			BIT(7)
#define		STATUS_1_BUS_BDG_HALT_ACK		BIT(8)
#define		STATUS_1_RDI_SOF(n)			BIT((n) + 27)

#define VFE_VIOLATION_STATUS			(0x07c)

#define VFE_CAMIF_CMD				(0x478)
#define		CMD_CLEAR_CAMIF_STATUS		BIT(2)

#define VFE_CAMIF_CFG				(0x47c)
#define		CFG_VSYNC_SYNC_EDGE		(0)
#define			VSYNC_ACTIVE_HIGH	(0)
#define			VSYNC_ACTIVE_LOW	(1)
#define		CFG_HSYNC_SYNC_EDGE		(1)
#define			HSYNC_ACTIVE_HIGH	(0)
#define			HSYNC_ACTIVE_LOW	(1)
#define		CFG_VFE_SUBSAMPLE_ENABLE	BIT(4)
#define		CFG_BUS_SUBSAMPLE_ENABLE	BIT(5)
#define		CFG_VFE_OUTPUT_EN		BIT(6)
#define		CFG_BUS_OUTPUT_EN		BIT(7)
#define		CFG_BINNING_EN			BIT(9)
#define		CFG_FRAME_BASED_EN		BIT(10)
#define		CFG_RAW_CROP_EN			BIT(22)

#define VFE_CAMIF_LINE_SKIP_PATTERN		(0x488)
#define VFE_CAMIF_PIXEL_SKIP_PATTERN		(0x48c)
#define VFE_CAMIF_SKIP_PERIOD			(0x490)
#define VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN		(0x49c)
#define VFE_EPOCH_IRQ				(0x4a0)
#define VFE_CAMIF_RAW_CROP_WIDTH		(0xce4)
#define VFE_CAMIF_RAW_CROP_HEIGHT		(0xce8)

#define VFE_REG_UPDATE_CMD			(0x4ac)
#define		REG_UPDATE_PIX			BIT(0)
#define		REG_UPDATE_RDI(n)		BIT(1 + (n))

/* ISP module registers */
#define VFE_MODULE_EN				(0x040)
#define VFE_MODULE_STATS			(0x044)
#define VFE_MODULE_COLOR			(0x048)
#define VFE_MODULE_ZOOM				(0x04c)
#define VFE_ROUND_CLAMP_CFG			(0xf00)

/* Demux */
#define VFE_DEMUX_CFG				(0x560)

/* White balance */
#define VFE_WB_CFG				(0x6fc)

/* Black level */
#define VFE_BLC_CFG				(0x6b0)

/* Debayer */
#define VFE_DEMOSAIC_CFG			(0x6f8)
#define VFE_DEMOSAIC_CFG1			(0x71c)

/* Color correction */
#define VFE_CC_CFG				(0x760)

/* YUV conversion */
#define VFE_YUV_CFG				(0xf30)

/* Crop */
#define VFE_CROP_Y_WIDTH			(0xe0c)
#define VFE_CROP_UV_WIDTH			(0xe2c)
#define VFE_CROP_Y_HEIGHT			(0xe10)
#define VFE_CROP_Y_WIDTH_OUT			(0xe14)
#define VFE_CROP_UV_HEIGHT			(0xe30)
#define VFE_CROP_UV_WIDTH_OUT			(0xe34)
#define VFE_CROP_Y_RND				(0xe18)
#define VFE_CROP_UV_RND				(0xe38)

/* Scaler */
#define VFE_SCALE_Y_CFG				(0xa3c)
#define VFE_SCALE_UV_CFG			(0xa68)

/* DMI */
#define VFE_DMI_CFG				(0xc24)
#define VFE_DMI_ADDR				(0xc28)
#define VFE_DMI_DATA_LO				(0xc30)
#define VFE_DMI_DATA_HI				(0xc2c)
#define		DMI_AUTO_INC_EN			BIT(8)

/* Gamma (RGB_LUT) */
#define VFE_GAMMA_CFG				(0x798)
#define		DMI_RAM_SEL_GLUT_CH0_BANK0	26
#define		DMI_RAM_SEL_GLUT_CH1_BANK0	28
#define		DMI_RAM_SEL_GLUT_CH2_BANK0	30

/* Linearization */
#define VFE_LINEAR_CFG				(0x4dc)
#define VFE_LINEAR_PTS				(0x4e0)
#define		DMI_RAM_SEL_LINEAR_BANK0	9
#define		DMI_RAM_SEL_LINEAR_BANK1	10

/* Global tone mapping (GTM10) */
#define VFE_GTM_CFG				(0x794)
#define		DMI_RAM_SEL_GTM10_BANK0		24
#define		DMI_RAM_SEL_GTM10_BANK1		25

/* BPCBCC50 (bad pixel / Bayer color correction), module bit 6 */
#define VFE_BPC_CFG				(0x5c4)
#define VFE_BPC_REGS				8

/* ABF34 (adaptive Bayer filter), module bit 7 */
#define VFE_ABF_CFG				(0x5e8)
#define VFE_ABF_CFG2				(0x5f4)
#define VFE_ABF_REGS2				22
#define		DMI_RAM_SEL_ABF34_BANK0		12
#define		DMI_RAM_SEL_ABF34_BANK1		13

/* PDPC11 (phase detection pixel correction), module bit 13 */
#define VFE_PDPC_CFG				(0xcb4)
#define VFE_PDPC_REGS				11
#define		DMI_RAM_SEL_PDPC11		11

/* Lens shading correction (LSC34) */
#define VFE_LSC_CFG				(0x6bc)
#define VFE_LSC_REGS				11
#define		DMI_RAM_SEL_LSC0_BANK0		14
#define		DMI_RAM_SEL_LSC1_BANK0		15

/*
 * Parsed Chromatix ISP tuning ("CTUN" blob produced by tools/cam-tuned.js
 * from com.qti.tuned.*.bin). All register values are already in the exact
 * format CamX IFELinearization33/IFEGamma16 program into VFE175.
 */
#define VFE_PIX_TUNING_MAGIC		0x4e555443 /* 'CTUN' */
#define VFE_PIX_TUNING_VERSION		3
#define VFE_PIX_TUNING_LIN_REGS		33
#define VFE_PIX_TUNING_LIN_DMI		72
#define VFE_PIX_TUNING_GAMMA_PTS		64
#define VFE_PIX_TUNING_BLS_REGS		3
#define VFE_PIX_TUNING_SIZE_V1		(8 + (VFE_PIX_TUNING_LIN_REGS + \
					      VFE_PIX_TUNING_LIN_DMI + \
					      3 * VFE_PIX_TUNING_GAMMA_PTS) * 4)
#define VFE_PIX_TUNING_SIZE_V2		(VFE_PIX_TUNING_SIZE_V1 + \
					 VFE_PIX_TUNING_BLS_REGS * 4)
#define VFE_PIX_TUNING_LSC_WORDS	446 /* 4 trig + 221 + 221 */
#define VFE_PIX_TUNING_LSC_BYTES	(VFE_PIX_TUNING_LSC_WORDS * 4)
#define VFE_PIX_TUNING_SIZE		(VFE_PIX_TUNING_SIZE_V2 + 4)

struct vfe_pix_tuning {
	u32 lin_regs[VFE_PIX_TUNING_LIN_REGS];
	u32 lin_dmi[VFE_PIX_TUNING_LIN_DMI];
	u32 gamma[3][VFE_PIX_TUNING_GAMMA_PTS];
	u32 bls_cfg[VFE_PIX_TUNING_BLS_REGS];
	u32 lsc_count;
	u32 *lsc_blocks;
};

static char *pix_tuning_fw;
module_param(pix_tuning_fw, charp, 0644);
MODULE_PARM_DESC(pix_tuning_fw,
		 "Firmware file with parsed Chromatix ISP tuning (CTUN blob)");

/*
 * Runtime 3A hooks. The white balance module (WB12) gains are G/B/R in
 * Q7 (128 = 1.0, 12-bit max 4095) and are read at every stream start, so
 * userspace can run an AWB/AE loop by writing the sysfs parameter and
 * restarting the stream. Zero means "keep the tuning/default values".
 */
static int pix_wb_gains[3];
static int pix_wb_gains_nr;
module_param_array(pix_wb_gains, int, &pix_wb_gains_nr, 0644);
MODULE_PARM_DESC(pix_wb_gains,
		 "WB12 gains G,B,R in Q7 (128=1.0); zero keeps default");

static unsigned int pix_lens_en_extra;
module_param(pix_lens_en_extra, uint, 0644);
MODULE_PARM_DESC(pix_lens_en_extra,
		 "Extra bits ORed into the lens module enable register (debug)");

static unsigned int pix_color_en;
module_param(pix_color_en, uint, 0644);
MODULE_PARM_DESC(pix_color_en,
		 "Color module enable register value (0 keeps default 0xa)");

static unsigned int pix_zoom_en;
module_param(pix_zoom_en, uint, 0644);
MODULE_PARM_DESC(pix_zoom_en,
		 "Frame/zoom module enable register value (0 keeps default 0x19)");

static unsigned int pix_wb_raw[4];
static int pix_wb_raw_nr;
module_param_array(pix_wb_raw, uint, &pix_wb_raw_nr, 0644);
MODULE_PARM_DESC(pix_wb_raw,
		 "Raw WB12 words 0..3 (overrides pix_wb_gains when 4 given)");

/*
 * Color correction matrix (CC12): 9 Q7 coefficients (128 = 1.0, 12-bit
 * signed) in RGB row-major order (input format of Chromatix CC12).
 * VFE175 stores the matrix in G,B,R channel order on both axes (verified
 * on hardware with single-coefficient matrices), so the driver permutes
 * RGB -> (G,B,R) before writing. Default is identity.
 */
static int pix_cc_matrix[9];
static int pix_cc_matrix_nr;
module_param_array(pix_cc_matrix, int, &pix_cc_matrix_nr, 0644);
MODULE_PARM_DESC(pix_cc_matrix,
		 "CC12 3x3 matrix in Q7 (RGB row-major); zero keeps identity");

/*
 * Linearization LUT upload notes (verified on VFE175 with IMX586):
 *
 * The stock HAL buffer holds the 9x4 linearization table as 36 u64
 * entries (288 bytes) where each packed value lives in the upper 32
 * bits: bits[13:0] = base (14-bit), bits[27:14] = slope (Q11, 2048 =
 * 1.0), and the low 32 bits are zero. However, the VFE DMI RAM entry
 * that the linearization hardware actually consumes is a 32-bit value
 * = base | (slope << 14) written to VFE_DMI_DATA_LO (0xc30) with
 * auto-increment. Writing the u64 words to DATA_LO (72 words) or
 * writing the upper word to DATA_HI (0xc2c) yields a corrupted LUT
 * (all-zero -> black, or bogus slopes -> false-color contours).
 *
 * So for linearization we take the high word of every u64 entry and
 * upload 36 x u32 to DATA_LO. Gamma16 uses the same 32-bit path
 * directly (64 x u32 entries). pix_lin_enable=0 disables the module
 * (useful for A/B debugging); pix_stats_en sets VFE_MODULE_STATS.
 */
static unsigned int pix_lin_enable = 1;
module_param(pix_lin_enable, uint, 0644);
MODULE_PARM_DESC(pix_lin_enable, "Enable linearization module when tuning present (0/1)");

static unsigned int pix_stats_en;
module_param(pix_stats_en, uint, 0644);
MODULE_PARM_DESC(pix_stats_en, "STATS module enable register value (0 keeps 0)");

static unsigned int pix_lsc_enable = 1;
module_param(pix_lsc_enable, uint, 0644);
MODULE_PARM_DESC(pix_lsc_enable, "Enable LSC34 module when tuning present (0/1)");

static int pix_lsc_block;
module_param(pix_lsc_block, int, 0644);
MODULE_PARM_DESC(pix_lsc_block,
		 "LSC34 tuning block index (lens position/CCT/LED); 0 = first");

/*
 * Global tone mapping (GTM10). DMI sel 24/25 hold 64 u64 entries as
 * captured from stock CamX WriteDMI:
 *   word0 = B[k]  signed 26-bit slope of the ratio curve over segment k
 *   word1 = S[k]  Q12 ratio base (4096 = 1.0)
 * Hardware computes out = clamp(x * (S[k] + B[k] * (x - knot[k]) / 256)
 * / 4096) in the Bayer domain (before demosaic, per CFA channel), using a
 * fixed 65-entry knot table. The firmware file is the raw 512-byte DMI
 * payload (64 x {B, S} u32), see tools/gtm-table.js.
 * pix_gtm_mode selects the DMI upload style for A/B debugging:
 *   0 = word0 -> DATA_LO, word1 -> DATA_HI (proven wrong vs stock)
 *   1 = 128 x u32 sequential to DATA_LO
 *   2 = 64 x u32 sequential to DATA_LO (word1 only)
 *   3 = word0 -> DATA_HI, word1 -> DATA_LO (HI first, LO commits) - default
 *   4 = same mapping, LO first then HI
 */
static char *pix_gtm_fw;
module_param(pix_gtm_fw, charp, 0644);
MODULE_PARM_DESC(pix_gtm_fw,
		 "Firmware file with raw 512-byte GTM10 DMI table (64 x u64)");

static unsigned int pix_gtm_enable = 1;
module_param(pix_gtm_enable, uint, 0644);
MODULE_PARM_DESC(pix_gtm_enable, "Enable GTM10 when pix_gtm_fw is set (0/1)");

static unsigned int pix_gtm_mode = 3;
module_param(pix_gtm_mode, uint, 0644);
MODULE_PARM_DESC(pix_gtm_mode,
		 "GTM10 DMI upload mode: 0 word0->LO/word1->HI, 1 128xLO, 2 64xLO word1, 3 word0->HI/word1->LO (default), 4 LO-then-HI");

/*
 * BPCBCC50 / ABF34 / PDPC11. The register blocks and the shared 256-byte
 * DMI LUT (DMI sel 11 for PDPC11, sel 12/13 for ABF34) are the stock
 * values captured from the Android torch-on session (IMX586, WB
 * G128/B298/R150); see docs/android-cam-capture-20261231/decoded/.
 */
static unsigned int pix_bpc_enable = 1;
module_param(pix_bpc_enable, uint, 0644);
MODULE_PARM_DESC(pix_bpc_enable, "Enable BPCBCC50 (module bit 6) with stock regs (0/1)");

static unsigned int pix_pdpc_enable = 1;
module_param(pix_pdpc_enable, uint, 0644);
MODULE_PARM_DESC(pix_pdpc_enable, "Enable PDPC11 (module bit 13) with stock regs + DMI sel11 (0/1)");

static unsigned int pix_abf_cfg_enable = 1;
module_param(pix_abf_cfg_enable, uint, 0644);
MODULE_PARM_DESC(pix_abf_cfg_enable,
		 "Configure ABF34 regs 0x5e8/0x5f4 + DMI sel12/13 with stock values (0/1)");

static char *pix_iq_fw;
module_param(pix_iq_fw, charp, 0644);
MODULE_PARM_DESC(pix_iq_fw,
		 "Optional 256-byte firmware overriding the shared ABF/PDPC LUT");

static const u32 vfe_bpc_stock[VFE_BPC_REGS] = {
	0x00001e00, 0x000012cc, 0x0000254e, 0x00000d9f,
	0x000006dd, 0x01000100, 0x00802040, 0x00000000,
};

static const u32 vfe_pdpc_stock[VFE_PDPC_REGS] = {
	0x0003c001, 0x07c70084, 0x00004040, 0x40004000, 0x00200020,
	0x000012cc, 0x0000254e, 0x00000d9f, 0x000006dd,
	0x000c0011, 0x0bb80fa0,
};

static const u32 vfe_abf_regs2_stock[VFE_ABF_REGS2] = {
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x3a243830, 0x005f5e10, 0x028f0000, 0x0a3c05c2,
	0x000fc8ff, 0x000fa0ff, 0x000fe4ff, 0x000fb1ff,
	0x000fc8ff, 0x000fa0ff, 0x000fe4ff, 0x000fb1ff,
	0x0000000a, 0x00401010, 0x0003c033, 0x004000a0,
	0x0a00009a, 0x0a00009a,
};

/*
 * VFE stats: stock VFE_MODULE_STATS=0x13f configures HDRBE, HDRBHist,
 * BFStats, TL_BG, AWB_BG, BHist and RS stats; write masters 11..19 carry
 * their outputs.  Buffers are exposed read-only via debugfs
 * (/sys/kernel/debug/qcom_camss_stats/vfeN_wmWM).
 */
#define VFE_STATS_WM_FIRST			11
#define VFE_STATS_WM_NUM			9
#define VFE_STATS_BUF_SIZE			0x20000

static char *pix_stats_fw;
module_param(pix_stats_fw, charp, 0644);
MODULE_PARM_DESC(pix_stats_fw, "Optional stats DMI firmware (unused for now)");

static unsigned int pix_stats_packer;
module_param(pix_stats_packer, uint, 0644);
MODULE_PARM_DESC(pix_stats_packer, "Stats WM packer_cfg (0=PLAIN_128, 5=PLAIN16, 0xa=PLAIN64, 1=PLAIN8)");

static unsigned int pix_stats_stride = 1;
module_param(pix_stats_stride, uint, 0644);
MODULE_PARM_DESC(pix_stats_stride, "Stats WM stride register value (default 1)");

static unsigned int pix_stats_frame_inc;
module_param(pix_stats_frame_inc, uint, 0644);
MODULE_PARM_DESC(pix_stats_frame_inc, "Stats WM frame_inc register value (default 0)");

static unsigned int pix_stats_lite;
module_param(pix_stats_lite, uint, 0644);
MODULE_PARM_DESC(pix_stats_lite,
		 "Enable CAMIF Lite/stats path: core_cfg bit24 + reg_update bit5 (0/1)");

static unsigned int pix_stats_bhist_w1 = 0x05db07cf;
module_param(pix_stats_bhist_w1, uint, 0644);
MODULE_PARM_DESC(pix_stats_bhist_w1, "BHist/HDRBHist config register 0xbe4/0xad4 word1");

/* Optional MNDS16 0xa68 override for sensors smaller than 4000x3000:
 * configure the 2000x1500-style output as half of the actual PIX input. */
static unsigned int pix_stats_mnds_half;
module_param(pix_stats_mnds_half, uint, 0644);
MODULE_PARM_DESC(pix_stats_mnds_half,
		 "Configure MNDS16 0xa68 output as input/2 (for <4000x3000 sensors)");

static unsigned int pix_stats_bf_tele;
module_param(pix_stats_bf_tele, uint, 0644);
MODULE_PARM_DESC(pix_stats_bf_tele, "Use tele 2104x1184 BFStats ROI DMI table");

/* Shared debugfs root for all VFE instances (vfe0_wm11.., vfe1_wm11..). */
static struct dentry *vfe_stats_debugfs_root;

/*
 * BFStats23 DMI tables (stock Android torch-on capture, main camera):
 *  - sel 64/65: 27 x u64 ROI table (216 B, sel64 sha256 eacfee2d..., identical
 *    to sel65).  The HAL byte-swaps the 32-bit halves before WriteDMI, so
 *    the hardware entry is (low32 << 32) | high32; upload with DATA_HI=low32,
 *    DATA_LO=high32 (same convention as GTM mode 3).
 *  - sel 66/67: 32 x u32 BF gamma LUT (128 B, sel66 sha256 ff41ef60...,
 *    identical to sel67), written directly to DATA_LO.
 */
static const u32 vfe_bf_roi_dmi_stock[54] = {
	0x00000000, 0x00000000, 0x000b5422, 0x0036c0a7, 0x004d0c22, 0x0036c0a7, 0x008ec422, 0x0036c0a7,
	0x00d07c22, 0x0036c0a7, 0x01123422, 0x0036c0a7, 0x014b5427, 0x4036c0a7, 0x018d0c27, 0x4036c0a7,
	0x01cec427, 0x4036c0a7, 0x02107c27, 0x4036c0a7, 0x02523427, 0x4036c0a7, 0x028b542c, 0x8036c0a7,
	0x02cd0c2c, 0x8036c0a7, 0x030ec42c, 0x8036c0a7, 0x03507c2c, 0x8036c0a7, 0x0392342c, 0x8036c0a7,
	0x03cb5431, 0xc036c0a7, 0x040d0c31, 0xc036c0a7, 0x044ec431, 0xc036c0a7, 0x04907c31, 0xc036c0a7,
	0x04d23431, 0xc036c0a7, 0x050b5437, 0x0036c0a7, 0x054d0c37, 0x0036c0a7, 0x058ec437, 0x0036c0a7,
	0x05d07c37, 0x0036c0a7, 0x06123437, 0x0036c0a7, 0x00000000, 0x00000000,
};

static const u32 vfe_bf_gamma_dmi_stock[32] = {
	0x00800000, 0x00800200, 0x00800400, 0x00800600, 0x00800800, 0x00800a00, 0x00800c00, 0x00800e00,
	0x00801000, 0x00801200, 0x00801400, 0x00801600, 0x00801800, 0x00801a00, 0x00801c00, 0x00801e00,
	0x00802000, 0x00802200, 0x00802400, 0x00802600, 0x00802800, 0x00802a00, 0x00802c00, 0x00802e00,
	0x00803000, 0x00803200, 0x00803400, 0x00803600, 0x00803800, 0x00803a00, 0x00803c00, 0x07fffe00,
};




static const u32 vfe_bf_roi_dmi_tele[54] = {
	0x00000000, 0x00000000, 0x0006040b, 0xc0154057, 0x0046f40b, 0xc0154057, 0x0087e40b, 0xc0154057,
	0x00c8d40b, 0xc0154057, 0x0109c40b, 0xc0154057, 0x0146040e, 0x80154057, 0x0186f40e, 0x80154057,
	0x01c7e40e, 0x80154057, 0x0208d40e, 0x80154057, 0x0249c40e, 0x80154057, 0x02860411, 0x40154057,
	0x02c6f411, 0x40154057, 0x0307e411, 0x40154057, 0x0348d411, 0x40154057, 0x0389c411, 0x40154057,
	0x03c60414, 0x00154057, 0x0406f414, 0x00154057, 0x0447e414, 0x00154057, 0x0488d414, 0x00154057,
	0x04c9c414, 0x00154057, 0x05060416, 0xc0154057, 0x0546f416, 0xc0154057, 0x0587e416, 0xc0154057,
	0x05c8d416, 0xc0154057, 0x0609c416, 0xc0154057, 0x00000000, 0x00000000,
};

/* Stock stats module register values (Android main capture). */
struct vfe_stats_reg_block {
	u32 off;
	u32 count;
	u32 vals[19];
};

static const struct vfe_stats_reg_block vfe_stats_regs_stock[] = {
	{ 0xaac, 1, { 0x00000d48 } },
	{ 0xab8, 7, { 0x00000000, 0x002f003f, 0x003d003d,
		      0x3e7f3e7f, 0x3e7f3e7f, 0x00000000, 0x00000000 } },
	{ 0xad4, 2, { 0x00000000, 0x05db07cf } },
	{ 0xae4, 3, { 0x00012206, 0x00000000, 0x00000000 } },
	{ 0xaf0, 9, { 0x00000000, 0x00000000, 0x00000000, 0x00000000,
		      0x00000b6e, 0xec00f492, 0xcc3d6e51, 0x00001400,
		      0xd8f94a10 } },
	{ 0xb40, 3, { 0x00000b6e, 0xec00f492, 0xcc3d6e51 } },
	{ 0xb4c, 1, { 0x00030003 } },
	{ 0xb50, 5, { 0x00000258, 0x00000000, 0x03081040, 0x0b247144,
		      0x0000040d } },
	{ 0xb78, 5, { 0x00000258, 0x00000000, 0x03081040, 0x0b247144,
		      0x0000040d } },
	{ 0xb8c, 2, { 0x00000010, 0x00000010 } },
	{ 0xb94, 6, { 0x00000000, 0x00000000, 0x00000000, 0x00000000,
		      0x00000000, 0x00000000 } },
	{ 0xbac, 7, { 0x00000000, 0x0017001f, 0x007b007b,
		      0x3fff3fff, 0x3fff3fff, 0x00000000, 0x00000000 } },
	{ 0xbc8, 7, { 0x00000000, 0x002f003f, 0x003d003d,
		      0x3c3f3c3f, 0x3c3f3c3f, 0x00000000, 0x00000000 } },
	{ 0xbe4, 2, { 0x00000000, 0x05db07cf } },
	{ 0xbec, 3, { 0x00000000, 0x03e70007, 0x000200f9 } },
	{ 0xc0c, 1, { 0x03c96260 } },
	{ 0xc10, 1, { 0x00000000 } },
	{ 0xc14, 1, { 0x00000000 } },
	{ 0xc98, 1, { 0x00ffff00 } },
	{ 0xc9c, 2, { 0x00001400, 0xd8f94a10 } },
	{ 0xca4, 2, { 0x00200040, 0x0b980f60 } },
	{ 0xcac, 1, { 0x00ffff00 } },
	{ 0xcb0, 1, { 0x00ffff00 } },
	/* MNDS16 stats downscaler outputs (main camera 4000x3000 mode) */
	{ 0x9ac, 11, { 0x00000003, 0x027f0f9f, 0x20064000, 0x00000000,
		       0x00000000, 0x00000f9f, 0x01df0bb7, 0x20064000,
		       0x00000000, 0x00000000, 0x00000bb7 } },
	{ 0x9d8, 11, { 0x00000003, 0x013f0f9f, 0x10064000, 0x00000000,
		       0x00000000, 0x00000f9f, 0x00ef0bb7, 0x10064000,
		       0x00000000, 0x00000000, 0x00000bb7 } },
	{ 0xa3c, 11, { 0x00000003, 0x0f9f0f9f, 0x30020000, 0x00000000,
		       0x00000000, 0x00000f9f, 0x0bb70bb7, 0x30020000,
		       0x00000000, 0x00000000, 0x00000bb7 } },
	{ 0xa68, 11, { 0x00000003, 0x07cf0f9f, 0x30040000, 0x00000000,
		       0x00000000, 0x00000f9f, 0x05db0bb7, 0x30040000,
		       0x00000000, 0x00000000, 0x00000bb7 } },
	{ 0x1040, 11, { 0x00000003, 0x09670f9f, 0x3003527f, 0x00000000,
			0x00000000, 0x00000f9f, 0x070d0bb7, 0x3003527f,
			0x00000000, 0x00000000, 0x00000bb7 } },
	{ 0x106c, 11, { 0x00000003, 0x04b30f9f, 0x3006a4ff, 0x00000000,
			0x00000000, 0x00000f9f, 0x03860bb7, 0x3006a4ff,
			0x00000000, 0x00000000, 0x00000bb7 } },
	{ 0xfb4, 1, { 0x00000000 } },
	{ 0xfc0, 5, { 0x00000004, 0x00000000, 0x00000000, 0x00000001,
		      0x00133fff } },
	{ 0xfe0, 19, { 0x00000000, 0x00000000, 0x00000000, 0x00000000,
		       0x00000000, 0x00000000, 0x00000000, 0xfffc0000,
		       0x00000000, 0x00000000, 0x00000000, 0x00000000,
		       0x00000000, 0x00000000, 0x00000000, 0x00000000,
		       0x00000000, 0x00000000, 0x00000000 } },
	{ 0xf80, 1, { 0xaaaa0001 } },
	/* PreCrop10 / Crop10 / RoundClamp11 (stats crop paths) */
	{ 0xd84, 2, { 0x00000bb7, 0x00000f9f } },
	{ 0xd90, 2, { 0x000002ed, 0x000003e7 } },
	{ 0xd98, 2, { 0x3ff00000, 0x00000006 } },
	{ 0xda4, 2, { 0x000005db, 0x00000f9f } },
	{ 0xdd0, 2, { 0x000000bb, 0x000000f9 } },
	{ 0xdd8, 2, { 0x3ff00000, 0x00000006 } },
	{ 0xe10, 2, { 0x00000bb7, 0x00000f9f } },
	{ 0xe18, 2, { 0x3ff00000, 0x00000006 } },
	{ 0xe50, 2, { 0x003c01a3, 0x0000027f } },
	{ 0xe58, 2, { 0x0ff00000, 0x00000016 } },
	{ 0x10c4, 2, { 0x00920679, 0x00040963 } },
	{ 0x10d0, 2, { 0x0024019d, 0x00000257 } },
	{ 0x10d8, 2, { 0x3ff00000, 0x00000006 } },
	{ 0x10e0, 2, { 0x0049033c, 0x00040963 } },
	{ 0x1108, 2, { 0x00080067, 0x00000095 } },
	{ 0x1110, 2, { 0x3ff00000, 0x00000006 } },
	{ 0x1138, 2, { 0x00920679, 0x00040963 } },
	{ 0x1140, 2, { 0x3ff00000, 0x00000006 } },
	/* PreCrop/Crop/RoundClamp module enable registers (torch-on stock) */
	{ 0xe0c, 1, { 0x00000e00 } },
	{ 0xe2c, 1, { 0x00000e00 } },
	{ 0xe4c, 1, { 0x00000e00 } },
	{ 0xe6c, 1, { 0x00000e00 } },
	{ 0xd8c, 1, { 0x00000000 } },
	{ 0xdac, 1, { 0x00000000 } },
	{ 0xdcc, 1, { 0x00000000 } },
	{ 0xdec, 1, { 0x00000000 } },
	{ 0x10cc, 1, { 0x00000000 } },
	{ 0x10e8, 1, { 0x00000000 } },
	{ 0x1104, 1, { 0x00000000 } },
	{ 0x1120, 1, { 0x00000000 } },
	{ 0x1134, 1, { 0x00000000 } },
	{ 0x1148, 1, { 0x00000000 } },
	{ 0xfb0, 1, { 0x00000000 } },
	/* DS410 / R2PD10 */
	{ 0xd60, 3, { 0x0bb80300, 0x09016c7d, 0x05dc0300 } },
	{ 0xd6c, 1, { 0x00000300 } },
	{ 0xd70, 3, { 0x02ee0f00, 0x09016c7d, 0x01770f00 } },
	{ 0xd7c, 1, { 0x00000f00 } },
	{ 0x10a4, 3, { 0x05e80300, 0x09016c7d, 0x02f40300 } },
	{ 0x10b0, 1, { 0x00000300 } },
	{ 0x10b4, 3, { 0x017a0f00, 0x09016c7d, 0x00bd0f00 } },
	{ 0x10c0, 1, { 0x00000f00 } },
	/* second Crop10 / RoundClamp11 data paths */
	{ 0xdb0, 2, { 0x00000176, 0x000003e7 } },
	{ 0xdb8, 2, { 0x3ff00000, 0x00000007 } },
	{ 0xdf0, 2, { 0x0000005d, 0x000000f9 } },
	{ 0xdf8, 2, { 0x3ff00000, 0x00000007 } },
	{ 0xe70, 2, { 0x001e00d1, 0x0000027f } },
	{ 0xe78, 2, { 0x0ff00000, 0x00000017 } },
	{ 0x10ec, 2, { 0x001200ce, 0x00000257 } },
	{ 0x10f4, 2, { 0x3ff00000, 0x00000007 } },
	{ 0x1124, 2, { 0x00040033, 0x00000095 } },
	{ 0x112c, 2, { 0x3ff00000, 0x00000007 } },
	{ 0x114c, 2, { 0x0049033c, 0x00040963 } },
	{ 0x1154, 2, { 0x3ff00000, 0x00000007 } },
};

/* 64 x u32 = 256 bytes, shared ABF/PDPC LUT (sha256 59edfae8...) */
static const u32 vfe_iq_lut_stock[64] = {
	0x00100000, 0x00100040, 0x00100080, 0x001000c0,
	0x00170100, 0x0018015c, 0x001801bc, 0x001d021c,
	0x001c0290, 0x00200300, 0x00200380, 0x00230400,
	0x0024048c, 0x0026051c, 0x002705b4, 0x00270650,
	0x002a06ec, 0x002c0794, 0x002f0844, 0x002f0900,
	0x002f09bc, 0x00320a78, 0x00330b40, 0x00360c0c,
	0x00360ce4, 0x00380dbc, 0x00390e9c, 0x003a0f80,
	0x003d1068, 0x003d115c, 0x00401250, 0x00401350,
	0x00411450, 0x00451554, 0x00441668, 0x00441778,
	0x00471888, 0x004919a4, 0x00491ac8, 0x004f1bec,
	0x004d1d28, 0x004b1e5c, 0x00531f88, 0x005020d4,
	0x00542214, 0x00522364, 0x005524ac, 0x00572600,
	0x0059275c, 0x005b28c0, 0x00582a2c, 0x005d2b8c,
	0x005d2d00, 0x005d2e74, 0x00632fe8, 0x00633174,
	0x00603300, 0x00663480, 0x00673618, 0x006637b4,
	0x0067394c, 0x00693ae8, 0x006b3c8c, 0x00713e38,
};

static void vfe_pix_free_tuning(struct vfe_pix_tuning *t)
{
	if (!t)
		return;
	kfree(t->lsc_blocks);
	kfree(t);
}

static struct vfe_pix_tuning *vfe_pix_load_tuning(struct vfe_device *vfe)
{
	const struct firmware *fw;
	struct vfe_pix_tuning *t;
	const __le32 *p;
	u32 magic, version;
	int ret;

	if (!pix_tuning_fw || !*pix_tuning_fw)
		return NULL;

	ret = request_firmware(&fw, pix_tuning_fw, vfe->camss->dev);
	if (ret) {
		dev_warn(vfe->camss->dev,
			 "VFE%d PIX tuning: request_firmware(%s) failed: %d\n",
			 vfe->id, pix_tuning_fw, ret);
		return NULL;
	}

	p = (const __le32 *)fw->data;
	magic = le32_to_cpup(p++);
	version = le32_to_cpup(p++);
	if (magic != VFE_PIX_TUNING_MAGIC ||
	    (version != 1 && version != VFE_PIX_TUNING_VERSION)) {
		dev_warn(vfe->camss->dev,
			 "VFE%d PIX tuning: bad header magic=0x%x version=%u\n",
			 vfe->id, magic, version);
		goto err_release;
	}
	if (fw->size < (version == 1 ? VFE_PIX_TUNING_SIZE_V1 :
			version == 2 ? VFE_PIX_TUNING_SIZE_V2 :
				       VFE_PIX_TUNING_SIZE)) {
		dev_warn(vfe->camss->dev,
			 "VFE%d PIX tuning: %s too small (%zu, version %u)\n",
			 vfe->id, pix_tuning_fw, fw->size, version);
		goto err_release;
	}

	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		goto err_release;

	memcpy(t->lin_regs, p, sizeof(t->lin_regs));
	p += VFE_PIX_TUNING_LIN_REGS;
	memcpy(t->lin_dmi, p, sizeof(t->lin_dmi));
	p += VFE_PIX_TUNING_LIN_DMI;
	memcpy(t->gamma, p, sizeof(t->gamma));
	p += 3 * VFE_PIX_TUNING_GAMMA_PTS;
	if (version >= 2) {
		memcpy(t->bls_cfg, p, sizeof(t->bls_cfg));
		p += VFE_PIX_TUNING_BLS_REGS;
	}

	if (version >= 3) {
		u32 lsc_count = le32_to_cpup(p++);

		if (lsc_count > 256 ||
		    fw->size < VFE_PIX_TUNING_SIZE +
			       (size_t)lsc_count * VFE_PIX_TUNING_LSC_BYTES) {
			dev_warn(vfe->camss->dev,
				 "VFE%d PIX tuning: bad LSC block count %u (fw %zu)\n",
				 vfe->id, lsc_count, fw->size);
			goto err_free;
		}
		if (lsc_count) {
			t->lsc_blocks = kmemdup(p, lsc_count *
						VFE_PIX_TUNING_LSC_BYTES,
						GFP_KERNEL);
			if (!t->lsc_blocks)
				goto err_free;
			t->lsc_count = lsc_count;
		}
	}

	dev_info(vfe->camss->dev,
		 "VFE%d PIX tuning loaded from %s v%u: lin_regs[0..3]=%08x %08x %08x %08x lin_dmi[0..3]=%08x %08x %08x %08x gamma_g[0,63]=%08x %08x gamma_b[0,63]=%08x %08x gamma_r[0,63]=%08x %08x bls=%08x %08x %08x\n",
		 vfe->id, pix_tuning_fw, version,
		 t->lin_regs[0], t->lin_regs[1], t->lin_regs[2], t->lin_regs[3],
		 t->lin_dmi[0], t->lin_dmi[1], t->lin_dmi[2], t->lin_dmi[3],
		 t->gamma[0][0], t->gamma[0][63],
		 t->gamma[1][0], t->gamma[1][63],
		 t->gamma[2][0], t->gamma[2][63],
		 t->bls_cfg[0], t->bls_cfg[1], t->bls_cfg[2]);

	dev_info(vfe->camss->dev,
		 "VFE%d PIX tuning LSC: blocks=%u lsc_blk=%d\n",
		 vfe->id, t->lsc_count, pix_lsc_block);

	release_firmware(fw);
	return t;

err_free:
	vfe_pix_free_tuning(t);
err_release:
	release_firmware(fw);
	return NULL;
}

/* BUS composite groups (VFE 175: 0x2010 + 4*n) */
#define VFE_BUS_COMP_GROUP(n)			(0x2010 + (n) * 4)

#define VFE_BUS_IRQ_MASK(n)		(0x2044 + (n) * 4)
#define VFE_BUS_IRQ_CLEAR(n)		(0x2050 + (n) * 4)
#define VFE_BUS_IRQ_STATUS(n)		(0x205c + (n) * 4)
#define		STATUS0_COMP_RESET_DONE		BIT(0)
#define		STATUS0_COMP_REG_UPDATE0_DONE	BIT(1)
#define		STATUS0_COMP_REG_UPDATE1_DONE	BIT(2)
#define		STATUS0_COMP_REG_UPDATE2_DONE	BIT(3)
#define		STATUS0_COMP_REG_UPDATE3_DONE	BIT(4)
#define		STATUS0_COMP_REG_UPDATE_DONE(n)	BIT((n) + 1)
#define		STATUS0_COMP0_BUF_DONE		BIT(5)
#define		STATUS0_COMP1_BUF_DONE		BIT(6)
#define		STATUS0_COMP2_BUF_DONE		BIT(7)
#define		STATUS0_COMP3_BUF_DONE		BIT(8)
#define		STATUS0_COMP4_BUF_DONE		BIT(9)
#define		STATUS0_COMP5_BUF_DONE		BIT(10)
#define		STATUS0_COMP_BUF_DONE(n)	BIT((n) + 5)
#define		STATUS0_COMP_ERROR		BIT(11)
#define		STATUS0_COMP_OVERWRITE		BIT(12)
#define		STATUS0_OVERFLOW		BIT(13)
#define		STATUS0_VIOLATION		BIT(14)
/* WM_CLIENT_BUF_DONE defined for buffers 0:19 */
#define		STATUS1_WM_CLIENT_BUF_DONE(n)		BIT(n)
#define		STATUS1_EARLY_DONE			BIT(24)
#define		STATUS2_DUAL_COMP0_BUF_DONE		BIT(0)
#define		STATUS2_DUAL_COMP1_BUF_DONE		BIT(1)
#define		STATUS2_DUAL_COMP2_BUF_DONE		BIT(2)
#define		STATUS2_DUAL_COMP3_BUF_DONE		BIT(3)
#define		STATUS2_DUAL_COMP4_BUF_DONE		BIT(4)
#define		STATUS2_DUAL_COMP5_BUF_DONE		BIT(5)
#define		STATUS2_DUAL_COMP_BUF_DONE(n)		BIT(n)
#define		STATUS2_DUAL_COMP_ERROR			BIT(6)
#define		STATUS2_DUAL_COMP_OVERWRITE		BIT(7)

#define VFE_BUS_IRQ_CLEAR_GLOBAL		(0x2068)

#define VFE_BUS_WM_DEBUG_STATUS_CFG		(0x226c)
#define		DEBUG_STATUS_CFG_STATUS0(n)	BIT(n)
#define		DEBUG_STATUS_CFG_STATUS1(n)	BIT(8 + (n))

#define VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER	(0x2080)

#define VFE_BUS_WM_ADDR_SYNC_NO_SYNC		(0x2084)
#define		BUS_VER2_MAX_CLIENTS (24)
#define		WM_ADDR_NO_SYNC_DEFAULT_VAL \
				((1 << BUS_VER2_MAX_CLIENTS) - 1)

#define VFE_BUS_WM_CGC_OVERRIDE			(0x200c)
#define		WM_CGC_OVERRIDE_ALL		(0xFFFFF)

#define VFE_BUS_WM_TEST_BUS_CTRL		(0x211c)

#define VFE_BUS_WM_STATUS0(n)			(0x2200 + (n) * 0x100)
#define VFE_BUS_WM_STATUS1(n)			(0x2204 + (n) * 0x100)
#define VFE_BUS_WM_CFG(n)			(0x2208 + (n) * 0x100)
#define		WM_CFG_EN			(0)
#define		WM_CFG_MODE			(1)
#define			MODE_QCOM_PLAIN	(0)
#define			MODE_MIPI_RAW	(1)
#define		WM_CFG_VIRTUALFRAME		(2)
#define VFE_BUS_WM_HEADER_ADDR(n)		(0x220c + (n) * 0x100)
#define VFE_BUS_WM_HEADER_CFG(n)		(0x2210 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR(n)		(0x2214 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR_OFFSET(n)		(0x2218 + (n) * 0x100)
#define VFE_BUS_WM_BUFFER_WIDTH_CFG(n)		(0x221c + (n) * 0x100)
#define		WM_BUFFER_DEFAULT_WIDTH		(0xFF01)

#define VFE_BUS_WM_BUFFER_HEIGHT_CFG(n)		(0x2220 + (n) * 0x100)
#define VFE_BUS_WM_PACKER_CFG(n)		(0x2224 + (n) * 0x100)

#define VFE_BUS_WM_STRIDE(n)			(0x2228 + (n) * 0x100)
#define		WM_STRIDE_DEFAULT_STRIDE	(0xFF01)

#define VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(n)	(0x2248 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(n)	(0x224c + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PERIOD(n)		(0x2250 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PATTERN(n)		(0x2254 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INC(n)			(0x2258 + (n) * 0x100)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	/* Stock CAM_VFE_HW_RESET_HW_AND_REG_VAL = 0x3F9F */
	u32 reset_bits = 0x00003f9f;

	writel_relaxed(BIT(31), vfe->base + VFE_IRQ_MASK_0);

	/* Make sure IRQ mask has been written before resetting */
	wmb();

	writel_relaxed(reset_bits, vfe->base + VFE_GLOBAL_RESET_CMD);
}

static u32 vfe_pix_pattern(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
	case MEDIA_BUS_FMT_SRGGB14_1X14:
		return 0; /* RGRGRG / RGGB */
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
	case MEDIA_BUS_FMT_SGRBG14_1X14:
		return 1; /* GRGRGR / GRBG */
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
	case MEDIA_BUS_FMT_SBGGR14_1X14:
		return 2; /* BGBGBG / BGGR */
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
	case MEDIA_BUS_FMT_SGBRG14_1X14:
		return 3; /* GBGBGB / GBRG */
	default:
		return 0;
	}
}

static void vfe_dmi_upload_lut(struct vfe_device *vfe, u8 ram_sel,
			       const u32 *data, int count)
{
	int i;

	writel_relaxed(DMI_AUTO_INC_EN | ram_sel, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);

	for (i = 0; i < count; i++)
		writel_relaxed(data[i], vfe->base + VFE_DMI_DATA_LO);

	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
}

/*
 * Upload the linearization LUT stored as 36 u64 entries (2 u32 words per
 * entry, packed value in the high word) to the DMI RAM as 36 u32 values
 * written to DATA_LO.
 */
static void vfe_dmi_upload_gtm(struct vfe_device *vfe, u8 ram_sel,
			       const u32 *data, int entries, unsigned int mode)
{
	int i;

	writel_relaxed(DMI_AUTO_INC_EN | ram_sel, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);

	if (mode == 0) {
		for (i = 0; i < entries; i++) {
			writel_relaxed(data[2 * i],
				       vfe->base + VFE_DMI_DATA_LO);
			writel_relaxed(data[2 * i + 1],
				       vfe->base + VFE_DMI_DATA_HI);
		}
	} else if (mode == 1) {
		for (i = 0; i < entries * 2; i++)
			writel_relaxed(data[i], vfe->base + VFE_DMI_DATA_LO);
	} else if (mode == 3) {
		/* Verified against stock Android captures: word0 (B) goes to
		 * DATA_HI, word1 (S) goes to DATA_LO; LO write commits the
		 * entry and auto-increments the address.
		 */
		for (i = 0; i < entries; i++) {
			writel_relaxed(data[2 * i],
				       vfe->base + VFE_DMI_DATA_HI);
			writel_relaxed(data[2 * i + 1],
				       vfe->base + VFE_DMI_DATA_LO);
		}
	} else if (mode == 4) {
		/* Same mapping, LO first then HI. */
		for (i = 0; i < entries; i++) {
			writel_relaxed(data[2 * i + 1],
				       vfe->base + VFE_DMI_DATA_LO);
			writel_relaxed(data[2 * i],
				       vfe->base + VFE_DMI_DATA_HI);
		}
	} else {
		for (i = 0; i < entries; i++)
			writel_relaxed(data[2 * i + 1],
				       vfe->base + VFE_DMI_DATA_LO);
	}

	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
}

static void vfe_dmi_upload_linear_lut(struct vfe_device *vfe, u8 ram_sel,
				      const u32 *data, int count)
{
	int entries = count / 2;
	int i;

	writel_relaxed(DMI_AUTO_INC_EN | ram_sel, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);

	for (i = 0; i < entries; i++)
		writel_relaxed(data[2 * i + 1], vfe->base + VFE_DMI_DATA_LO);

	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
}

static void vfe_dmi_upload_bf_roi(struct vfe_device *vfe, u8 ram_sel,
				   const u32 *data, int entries)
{
	int i;

	writel_relaxed(DMI_AUTO_INC_EN | ram_sel, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);

	for (i = 0; i < entries; i++) {
		/* captured table has the 32-bit halves swapped */
		writel_relaxed(data[2 * i], vfe->base + VFE_DMI_DATA_HI);
		writel_relaxed(data[2 * i + 1], vfe->base + VFE_DMI_DATA_LO);
	}

	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
}

static void vfe_pix_gamma_lut(u32 *lut, int count)
{
	u32 val[65];
	int i;

	/* OS04C10 style gamma: (10*x)/(1+9*x), 65 points -> 64 packed entries */
	for (i = 0; i <= 64; i++) {
		u32 num = 10 * i * 1023;
		u32 den = 64 + 9 * i;

		val[i] = (num + den / 2) / den;
	}

	for (i = 0; i < count; i++)
		lut[i] = val[i] | ((val[i + 1] - val[i]) << 10);
}

static ssize_t vfe_stats_dbg_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct vfe_stats_dbg *dbg = file_inode(file)->i_private;
	struct vfe_device *vfe = dbg->vfe;
	void *p = vfe->stats_buf[dbg->wm];

	if (!p)
		return -ENODEV;
	return simple_read_from_buffer(buf, count, ppos, p,
				       VFE_STATS_BUF_SIZE);
}

static const struct file_operations vfe_stats_dbg_fops = {
	.owner = THIS_MODULE,
	.read = vfe_stats_dbg_read,
};

/*
 * BHist/HDRBHist ROI config registers (0xbe4/0xbe8, 0xad4/0xad8).
 * The VFE reg_update latches the shadow bank into the active bank at
 * the first frame, clobbering direct CPU writes made before streaming;
 * the stock HAL therefore re-programs the stats write masters (and the
 * histogram ROI) every frame via CDM.  Re-write them after each
 * reg_update latch, at every SOF and on every pixel wm_update so that
 * every frame gets the right stats config.
 */
static void vfe_pix_stats_write_hist_regs(struct vfe_device *vfe)
{
	writel_relaxed(0, vfe->base + 0xbe4);
	writel_relaxed(pix_stats_bhist_w1, vfe->base + 0xbe4 + 4);
	writel_relaxed(0, vfe->base + 0xad4);
	writel_relaxed(pix_stats_bhist_w1, vfe->base + 0xad4 + 4);
}

static void vfe_pix_stats_write_wm_regs(struct vfe_device *vfe)
{
	int i;

	for (i = 0; i < VFE_STATS_WM_NUM; i++) {
		u8 wm = VFE_STATS_WM_FIRST + i;

		writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));
		writel_relaxed(0, vfe->base +
			       VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(0, vfe->base +
			       VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(pix_stats_packer,
			       vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(pix_stats_stride,
			       vfe->base + VFE_BUS_WM_STRIDE(wm));
		writel_relaxed(pix_stats_frame_inc,
			       vfe->base + VFE_BUS_WM_FRAME_INC(wm));
		writel_relaxed(lower_32_bits(vfe->stats_dma[i]),
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
		writel_relaxed(0, vfe->base +
			       VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
		writel_relaxed(1, vfe->base +
			       VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
		writel_relaxed(0, vfe->base +
			       VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
		writel_relaxed(1, vfe->base +
			       VFE_BUS_WM_FRAMEDROP_PATTERN(wm));
		writel_relaxed(0x3, vfe->base + VFE_BUS_WM_CFG(wm));
	}
}

static void vfe_pix_stats_configure(struct vfe_device *vfe,
				    u32 in_w, u32 in_h)
{
	int i, j;

	if (!pix_stats_en)
		return;

	if (!vfe->stats_alloc) {
		for (i = 0; i < VFE_STATS_WM_NUM; i++) {
			vfe->stats_buf[i] = dma_alloc_coherent(vfe->camss->dev,
							      VFE_STATS_BUF_SIZE,
							      &vfe->stats_dma[i],
							      GFP_KERNEL);
			if (!vfe->stats_buf[i]) {
				dev_err(vfe->camss->dev,
					"VFE%d stats: dma_alloc_coherent failed at %d\n",
					vfe->id, i);
				while (i-- > 0) {
					dma_free_coherent(vfe->camss->dev,
							  VFE_STATS_BUF_SIZE,
							  vfe->stats_buf[i],
							  vfe->stats_dma[i]);
					vfe->stats_buf[i] = NULL;
				}
				return;
			}
		}
		vfe->stats_alloc = true;
		if (!vfe_stats_debugfs_root) {
			vfe_stats_debugfs_root =
				debugfs_create_dir("qcom_camss_stats", NULL);
			if (IS_ERR_OR_NULL(vfe_stats_debugfs_root)) {
				dev_warn(vfe->camss->dev,
					 "VFE%d stats: debugfs root unavailable\n",
					 vfe->id);
				vfe_stats_debugfs_root = NULL;
			}
		}
		vfe->stats_debugfs = vfe_stats_debugfs_root;
		if (vfe->stats_debugfs) {
			for (i = 0; i < VFE_STATS_WM_NUM; i++) {
				char name[32];

				vfe->stats_dbg[i].vfe = vfe;
				vfe->stats_dbg[i].wm = i;
				snprintf(name, sizeof(name), "vfe%u_wm%u",
					 vfe->id, VFE_STATS_WM_FIRST + i);
				debugfs_create_file(name, 0444,
						    vfe->stats_debugfs,
						    &vfe->stats_dbg[i],
						    &vfe_stats_dbg_fops);
			}
		}
	}

	for (i = 0; i < VFE_STATS_WM_NUM; i++)
		memset(vfe->stats_buf[i], 0, VFE_STATS_BUF_SIZE);

	/* Stock stats module configuration registers. */
	for (i = 0; i < ARRAY_SIZE(vfe_stats_regs_stock); i++) {
		const struct vfe_stats_reg_block *b =
			&vfe_stats_regs_stock[i];

		for (j = 0; j < b->count; j++)
			writel_relaxed(b->vals[j],
				       vfe->base + b->off + j * 4);
	}

	/* Optional MNDS16 0xa68 (2000x1500 output for 4000x3000 input)
	 * override for smaller sensors (e.g. S5K3M5 2104x1184): same 2x
	 * scaling factor/phase, input/output sizes from the actual PIX
	 * input.  Needed so AWBBG/BHist ROIs fit the tele mode.
	 */
	if (pix_stats_mnds_half && in_w > 2 && in_h > 2) {
		u32 hw = in_w - 1;
		u32 hh = in_h - 1;
		u32 ow = in_w / 2 - 1;
		u32 oh = in_h / 2 - 1;
		u32 blk[11] = {
			0x00000003,
			(ow << 16) | (hw & 0xffff),
			0x30040000, 0, 0, hw & 0xffff,
			(oh << 16) | (hh & 0xffff),
			0x30040000, 0, 0, hh & 0xffff,
		};

		for (j = 0; j < 11; j++)
			writel_relaxed(blk[j], vfe->base + 0xa68 + j * 4);
		dev_info(vfe->camss->dev,
			 "VFE%d stats MNDS16 0xa68 override: in=%ux%u out=%ux%u\n",
			 vfe->id, in_w, in_h, in_w / 2, in_h / 2);
	}

	/* BFStats23 DMI: upload both bank0/bank1 copies (sel 64/65 ROI,
	 * sel 66/67 gamma LUT); 0xae4 selects bank1 (0x12206) in stock
	 * table.  Re-upload every stream start; DMI RAM is not shadowed.
	 */
	{
		const u32 *bf_roi = pix_stats_bf_tele ?
			vfe_bf_roi_dmi_tele : vfe_bf_roi_dmi_stock;

		vfe_dmi_upload_bf_roi(vfe, 64, bf_roi,
				      ARRAY_SIZE(vfe_bf_roi_dmi_stock) / 2);
		vfe_dmi_upload_bf_roi(vfe, 65, bf_roi,
				      ARRAY_SIZE(vfe_bf_roi_dmi_stock) / 2);
	}
	vfe_dmi_upload_lut(vfe, 66, vfe_bf_gamma_dmi_stock,
			   ARRAY_SIZE(vfe_bf_gamma_dmi_stock));
	vfe_dmi_upload_lut(vfe, 67, vfe_bf_gamma_dmi_stock,
			   ARRAY_SIZE(vfe_bf_gamma_dmi_stock));
	dev_info(vfe->camss->dev,
		 "VFE%d stats BF DMI: sel64/65 roi[0]=%08x/%08x sel66/67 gamma[0]=%08x/%08x dmi_addr=0x%x\n",
		 vfe->id, vfe_bf_roi_dmi_stock[0], vfe_bf_roi_dmi_stock[1],
		 vfe_bf_gamma_dmi_stock[0], vfe_bf_gamma_dmi_stock[31],
		 readl_relaxed(vfe->base + VFE_DMI_ADDR));

	vfe_pix_stats_write_hist_regs(vfe);

	/* Configure stats write masters 11..19 (width=0, height=0,
	 * stride=1, en_cfg=0x3, frame_inc=0, image_addr=buffer).
	 */
	vfe_pix_stats_write_wm_regs(vfe);

	dev_info(vfe->camss->dev,
		 "VFE%d stats cfg: en=0x%x wm11_cfg=0x%x wm11_addr=0x%x wm19_cfg=0x%x dma0=0x%llx\n",
		 vfe->id, pix_stats_en,
		 readl_relaxed(vfe->base + VFE_BUS_WM_CFG(11)),
		 readl_relaxed(vfe->base + VFE_BUS_WM_IMAGE_ADDR(11)),
		 readl_relaxed(vfe->base + VFE_BUS_WM_CFG(19)),
		 (unsigned long long)vfe->stats_dma[0]);
}

static void vfe_pix_configure_isp(struct vfe_device *vfe,
				  struct vfe_line *line)
{
	struct v4l2_mbus_framefmt *in_fmt = &line->fmt[MSM_VFE_PAD_SINK];
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 in_w = in_fmt->width;
	u32 in_h = in_fmt->height;
	u32 out_w = pix->width;
	u32 out_h = pix->height;
	u32 pattern = vfe_pix_pattern(in_fmt->code);
	u32 gamma[64];
	u8 wm_y = line->output.wm_idx[0];
	u8 wm_uv = line->output.wm_idx[1];
	struct vfe_pix_tuning *t;
	bool have_lin = false;
	bool have_lsc = false;
	bool have_gtm = false;
	int i;

	dev_info(vfe->camss->dev,
		 "VFE%d PIX cfg: in=%ux%u code=0x%x out=%ux%u fourcc=%c%c%c%c bpl=%u pattern=%u wm=%u/%u\n",
		 vfe->id, in_w, in_h, in_fmt->code, out_w, out_h,
		 pix->pixelformat & 0xff,
		 (pix->pixelformat >> 8) & 0xff,
		 (pix->pixelformat >> 16) & 0xff,
		 (pix->pixelformat >> 24) & 0xff,
		 pix->plane_fmt[0].bytesperline, pattern, wm_y, wm_uv);

	t = vfe_pix_load_tuning(vfe);
	vfe_pix_free_tuning(vfe->pix_tuning);
	vfe->pix_tuning = t;

	/* Force clocks on for all ISP module groups. */
	writel_relaxed(0xffffffff, vfe->base + 0x02c);
	writel_relaxed(0xffffffff, vfe->base + 0x030);
	writel_relaxed(0xffffffff, vfe->base + 0x034);
	writel_relaxed(0xffffffff, vfe->base + 0x038);
	writel_relaxed(0xffffffff, vfe->base + 0x03c);

	/* CORE_CFG: Bayer pattern, input mux CAMIF; CAMIF Lite
	 * (stats/dual-PD path) additionally sets bit24 (dual_pd_path_sel).
	 */
	if (pix_stats_en && pix_stats_lite)
		writel_relaxed(pattern | BIT(24), vfe->base + VFE_CORE_CFG);
	else
		writel_relaxed(pattern, vfe->base + VFE_CORE_CFG);

	/*
	 * Linearization (module bit 1). Needs its DMI LUT (sel 9) loaded
	 * before the module is enabled, otherwise the uninitialized LUT
	 * saturates the pipeline. Only enable when tuning data is present.
	 */
	if (t && pix_lin_enable) {
		for (i = 0; i < VFE_PIX_TUNING_LIN_REGS; i++)
			writel_relaxed(t->lin_regs[i],
				       vfe->base + VFE_LINEAR_CFG + i * 4);
		vfe_dmi_upload_linear_lut(vfe, DMI_RAM_SEL_LINEAR_BANK0,
					  t->lin_dmi,
					  VFE_PIX_TUNING_LIN_DMI);
		/* also load bank 1 (stock alternates banks every frame) */
		vfe_dmi_upload_linear_lut(vfe, DMI_RAM_SEL_LINEAR_BANK1,
					  t->lin_dmi,
					  VFE_PIX_TUNING_LIN_DMI);
		have_lin = true;
		dev_info(vfe->camss->dev,
			 "VFE%d PIX linearization enabled: entries=%d regs 0x%x..0x%x dmi 0x%x..0x%x\n",
			 vfe->id, VFE_PIX_TUNING_LIN_DMI / 2,
			 readl_relaxed(vfe->base + VFE_LINEAR_CFG),
			 readl_relaxed(vfe->base + VFE_LINEAR_CFG +
				       (VFE_PIX_TUNING_LIN_REGS - 1) * 4),
			 readl_relaxed(vfe->base + VFE_DMI_CFG),
			 readl_relaxed(vfe->base + VFE_DMI_ADDR));
	}

	/*
	 * Lens shading correction (LSC34, module bit 8). The 11-word
	 * register block and the 17x13 mesh packing were verified against
	 * the stock CamX capture (0x6bc = 0x0b3c0000 0x007d007d ...).
	 * Each DMI table holds 221 u32 entries packing two 13-bit channel
	 * meshes (sel14 = R | Gr<<13, sel15 = B | Gb<<13).
	 */
	if (t && pix_lsc_enable && t->lsc_count) {
		static const u32 lsc_regs[VFE_LSC_REGS] = {
			0x0b3c0000, 0x007d007d, 0x4410403e, 0x0410403e,
			0x007d007d, 0x4410403e, 0x0410403e, 0x18618000,
			0x00006008, 0x18618000, 0x00006008,
		};
		u32 blk = pix_lsc_block;
		const u32 *b;

		if (blk >= t->lsc_count)
			blk = 0;
		b = t->lsc_blocks + blk * VFE_PIX_TUNING_LSC_WORDS;
		for (i = 0; i < VFE_LSC_REGS; i++)
			writel_relaxed(lsc_regs[i],
				       vfe->base + VFE_LSC_CFG + i * 4);
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_LSC0_BANK0,
				   b + 4, 221);
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_LSC1_BANK0,
				   b + 4 + 221, 221);
		have_lsc = true;
		dev_info(vfe->camss->dev,
			 "VFE%d PIX lsc34 block=%u/%u trig=%08x %08x %08x %08x sel14[0]=%08x sel15[0]=%08x dmi_addr=0x%x\n",
			 vfe->id, blk, t->lsc_count,
			 b[0], b[1], b[2], b[3], b[4], b[225],
			 readl_relaxed(vfe->base + VFE_DMI_ADDR));
	}

	/*
	 * Global tone mapping (GTM10, COLOR_EN bit 2). DMI sel 24/25.
	 * Stock writes 0x794 (bank) before the DMI upload and alternates
	 * banks every frame; we load both banks with the same table.
	 */
	if (pix_gtm_enable && pix_gtm_fw && *pix_gtm_fw) {
		const struct firmware *gfw = NULL;
		int ret = request_firmware(&gfw, pix_gtm_fw, vfe->camss->dev);

		if (ret == 0 && gfw->size >= 512) {
			u32 gtm[128];

			memcpy(gtm, gfw->data, sizeof(gtm));
			writel_relaxed(0, vfe->base + VFE_GTM_CFG);
			vfe_dmi_upload_gtm(vfe, DMI_RAM_SEL_GTM10_BANK0,
					   gtm, 64, pix_gtm_mode);
			vfe_dmi_upload_gtm(vfe, DMI_RAM_SEL_GTM10_BANK1,
					   gtm, 64, pix_gtm_mode);
			have_gtm = true;
			dev_info(vfe->camss->dev,
				 "VFE%d PIX gtm10 loaded %s mode=%u e0=%08x/%08x e32=%08x/%08x e63=%08x/%08x bank=0x%x\n",
				 vfe->id, pix_gtm_fw, pix_gtm_mode,
				 gtm[0], gtm[1], gtm[64], gtm[65],
				 gtm[126], gtm[127],
				 readl_relaxed(vfe->base + VFE_GTM_CFG));
		} else {
			dev_warn(vfe->camss->dev,
				 "VFE%d PIX gtm10: request_firmware(%s) failed: %d size=%zu\n",
				 vfe->id, pix_gtm_fw, ret,
				 gfw ? gfw->size : 0);
		}
		if (ret == 0)
			release_firmware(gfw);
	}

	/*
	 * BPCBCC50 / ABF34 / PDPC11. Stock register values (torch-on
	 * capture) plus the shared 256-byte DMI LUT. The LUT is uploaded
	 * to sel 11 (PDPC11) and sel 12/13 (ABF34 banks) before the
	 * module enable bits are set.
	 */
	{
		u32 iq_lut[64];
		const u32 *lut = vfe_iq_lut_stock;
		const struct firmware *ifw = NULL;

		if (pix_iq_fw && *pix_iq_fw) {
			int ret = request_firmware(&ifw, pix_iq_fw, vfe->camss->dev);

			if (ret == 0 && ifw->size >= 256) {
				memcpy(iq_lut, ifw->data, sizeof(iq_lut));
				lut = iq_lut;
			} else {
				dev_warn(vfe->camss->dev,
					 "VFE%d PIX iq_lut: request_firmware(%s) failed: %d size=%zu\n",
					 vfe->id, pix_iq_fw, ret,
					 ifw ? ifw->size : 0);
			}
			if (ret == 0)
				release_firmware(ifw);
		}

		if (pix_pdpc_enable) {
			for (i = 0; i < VFE_PDPC_REGS; i++)
				writel_relaxed(vfe_pdpc_stock[i],
					       vfe->base + VFE_PDPC_CFG + i * 4);
			vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_PDPC11, lut, 64);
			dev_info(vfe->camss->dev,
				 "VFE%d PIX pdpc11 regs 0x%x..0x%x lut[0]=%08x dmi_addr=0x%x\n",
				 vfe->id,
				 readl_relaxed(vfe->base + VFE_PDPC_CFG),
				 readl_relaxed(vfe->base + VFE_PDPC_CFG +
					       (VFE_PDPC_REGS - 1) * 4),
				 lut[0],
				 readl_relaxed(vfe->base + VFE_DMI_ADDR));
		}

		if (pix_abf_cfg_enable) {
			/* bank bit 1 selects DMI sel13; upload to both banks */
			writel_relaxed(0x0636300f, vfe->base + VFE_ABF_CFG);
			for (i = 0; i < VFE_ABF_REGS2; i++)
				writel_relaxed(vfe_abf_regs2_stock[i],
					       vfe->base + VFE_ABF_CFG2 + i * 4);
			vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_ABF34_BANK0, lut, 64);
			vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_ABF34_BANK1, lut, 64);
			dev_info(vfe->camss->dev,
				 "VFE%d PIX abf34 cfg=0x%08x r0=%08x r4=%08x r19=%08x\n",
				 vfe->id,
				 readl_relaxed(vfe->base + VFE_ABF_CFG),
				 readl_relaxed(vfe->base + VFE_ABF_CFG2),
				 readl_relaxed(vfe->base + VFE_ABF_CFG2 + 4 * 4),
				 readl_relaxed(vfe->base + VFE_ABF_CFG2 + 19 * 4));
		}

		if (pix_bpc_enable) {
			for (i = 0; i < VFE_BPC_REGS; i++)
				writel_relaxed(vfe_bpc_stock[i],
					       vfe->base + VFE_BPC_CFG + i * 4);
			dev_info(vfe->camss->dev,
				 "VFE%d PIX bpcbcc50 r0=%08x r1=%08x r5=%08x r6=%08x\n",
				 vfe->id,
				 readl_relaxed(vfe->base + VFE_BPC_CFG),
				 readl_relaxed(vfe->base + VFE_BPC_CFG + 4),
				 readl_relaxed(vfe->base + VFE_BPC_CFG + 5 * 4),
				 readl_relaxed(vfe->base + VFE_BPC_CFG + 6 * 4));
		}
	}

	/*
	 * Module enables.
	 * LENS_EN: DEMUX(2) + DEMO(10) + BLACK_LEVEL(11) + LINEARIZATION(1
	 *   when LUT is loaded) + BPCBCC50(6) + ABF34(7) + LSC34(8 when
	 *   mesh is loaded) + PDPC11(13).
	 * COLOR_EN: COLOR_CORRECT(1) + GTM10(2) + RGB_LUT(3).
	 * ZOOM_EN: Y_SCALER(0) + UV_SCALER(3) + Y_CROP(4).
	 */
	writel_relaxed((have_lin ? 0x00000c06 : 0x00000c04) | BIT(7) |
		       (pix_bpc_enable ? BIT(6) : 0) |
		       (have_lsc ? BIT(8) : 0) |
		       (pix_pdpc_enable ? BIT(13) : 0) |
		       pix_lens_en_extra,
		       vfe->base + VFE_MODULE_EN);
	dev_info(vfe->camss->dev, "VFE%d PIX module_en=0x%08x\n",
		 vfe->id, readl_relaxed(vfe->base + VFE_MODULE_EN));
	writel_relaxed(pix_stats_en, vfe->base + VFE_MODULE_STATS);
	writel_relaxed((pix_color_en ? pix_color_en : 0x0000000a) |
		       (have_gtm ? BIT(2) : 0),
		       vfe->base + VFE_MODULE_COLOR);
	writel_relaxed(pix_zoom_en ? pix_zoom_en : 0x00000019,
		       vfe->base + VFE_MODULE_ZOOM);
	dev_info(vfe->camss->dev,
		 "VFE%d PIX module_en=0x%08x stats=0x%08x color=0x%08x zoom=0x%08x\n",
		 vfe->id,
		 readl_relaxed(vfe->base + VFE_MODULE_EN),
		 readl_relaxed(vfe->base + VFE_MODULE_STATS),
		 readl_relaxed(vfe->base + VFE_MODULE_COLOR),
		 readl_relaxed(vfe->base + VFE_MODULE_ZOOM));
	writel_relaxed(0x00000000, vfe->base + VFE_ROUND_CLAMP_CFG);

	/* Stats config after stats module enable (stock order). */
	vfe_pix_stats_configure(vfe, in_w, in_h);

	/*
	 * Demux configuration.
	 * word0 = (blackLevelIn << 20) | (blackLevelIn << 4) | 1 with
	 * blackLevelIn = 0x3c0 (60.0 in Q4) -> 0x3c003c01 (stock HAL).
	 * word1..4 = 4 channel gains, (odd << 16) | even, Q10 (0x400 = 1.0).
	 * word5/6 select the Bayer phase (even/odd).
	 */
	writel_relaxed(0x3c003c01, vfe->base + VFE_DEMUX_CFG + 0x00);
	writel_relaxed(0x04000400, vfe->base + VFE_DEMUX_CFG + 0x04);
	writel_relaxed(0x04000400, vfe->base + VFE_DEMUX_CFG + 0x08);
	writel_relaxed(0x04000400, vfe->base + VFE_DEMUX_CFG + 0x0c);
	writel_relaxed(0x04000400, vfe->base + VFE_DEMUX_CFG + 0x10);
	switch (pattern) {
	case 0: /* RGGB: HAL writes even=0xc9, odd=0xac */
		writel_relaxed(0x000000c9, vfe->base + VFE_DEMUX_CFG + 0x14);
		writel_relaxed(0x000000ac, vfe->base + VFE_DEMUX_CFG + 0x18);
		break;
	case 1: /* GRBG: even=0x9c, odd=0xca */
		writel_relaxed(0x0000009c, vfe->base + VFE_DEMUX_CFG + 0x14);
		writel_relaxed(0x000000ca, vfe->base + VFE_DEMUX_CFG + 0x18);
		break;
	case 2: /* BGGR: even=0xca, odd=0x9c */
		writel_relaxed(0x000000ca, vfe->base + VFE_DEMUX_CFG + 0x14);
		writel_relaxed(0x0000009c, vfe->base + VFE_DEMUX_CFG + 0x18);
		break;
	default: /* GBRG: even=0xac, odd=0xc9 */
		writel_relaxed(0x000000ac, vfe->base + VFE_DEMUX_CFG + 0x14);
		writel_relaxed(0x000000c9, vfe->base + VFE_DEMUX_CFG + 0x18);
		break;
	}
	dev_info(vfe->camss->dev,
		 "VFE%d PIX demux pattern=%u even/odd=0x%x/0x%x\n",
		 vfe->id, pattern,
		 readl_relaxed(vfe->base + VFE_DEMUX_CFG + 0x14),
		 readl_relaxed(vfe->base + VFE_DEMUX_CFG + 0x18));

	/* White balance: WB12 gains, G/B in word0 and R in word1 (Q7). */
	{
		u32 g = 0x80, b = 0x80, r = 0x80;

		if (pix_wb_gains_nr >= 3 &&
		    (pix_wb_gains[0] || pix_wb_gains[1] || pix_wb_gains[2])) {
			g = clamp_t(int, pix_wb_gains[0], 1, 0xfff);
			b = clamp_t(int, pix_wb_gains[1], 1, 0xfff);
			r = clamp_t(int, pix_wb_gains[2], 1, 0xfff);
		}
		if (pix_wb_raw_nr >= 4) {
			for (i = 0; i < 4; i++)
				writel_relaxed(pix_wb_raw[i],
					       vfe->base + VFE_WB_CFG + i * 4);
		} else {
			writel_relaxed(g | (b << 16),
				       vfe->base + VFE_WB_CFG + 0x00);
			writel_relaxed(r, vfe->base + VFE_WB_CFG + 0x04);
			writel_relaxed(0x00000000, vfe->base + VFE_WB_CFG + 0x08);
			writel_relaxed(0x00000000, vfe->base + VFE_WB_CFG + 0x0c);
		}
		dev_info(vfe->camss->dev,
			 "VFE%d PIX wb12 G/B/R=0x%x/0x%x/0x%x regs=%08x %08x\n",
			 vfe->id, g, b, r,
			 readl_relaxed(vfe->base + VFE_WB_CFG + 0x00),
			 readl_relaxed(vfe->base + VFE_WB_CFG + 0x04));
	}

	/*
	 * Black level (BLS12, 0x6b0, 3 words): from tuning when available
	 * (IMX586: 0x043f83c0, offset 960, scale 2175), else legacy
	 * scale 2048 / offset 0.
	 */
	if (t && t->bls_cfg[0]) {
		writel_relaxed(t->bls_cfg[0], vfe->base + VFE_BLC_CFG + 0x00);
		writel_relaxed(t->bls_cfg[1], vfe->base + VFE_BLC_CFG + 0x04);
		writel_relaxed(t->bls_cfg[2], vfe->base + VFE_BLC_CFG + 0x08);
	} else {
		writel_relaxed(0x04000000, vfe->base + VFE_BLC_CFG + 0x00);
		writel_relaxed(0x00000000, vfe->base + VFE_BLC_CFG + 0x04);
		writel_relaxed(0x00000000, vfe->base + VFE_BLC_CFG + 0x08);
	}
	dev_info(vfe->camss->dev,
		 "VFE%d PIX bls12=%08x %08x %08x demux0=%08x\n",
		 vfe->id,
		 readl_relaxed(vfe->base + VFE_BLC_CFG + 0x00),
		 readl_relaxed(vfe->base + VFE_BLC_CFG + 0x04),
		 readl_relaxed(vfe->base + VFE_BLC_CFG + 0x08),
		 readl_relaxed(vfe->base + VFE_DEMUX_CFG + 0x00));

	/* Debayer */
	writel_relaxed(0x00000100, vfe->base + VFE_DEMOSAIC_CFG);
	writel_relaxed(0x00008000, vfe->base + VFE_DEMOSAIC_CFG1);
	writel_relaxed(0x08000066, vfe->base + VFE_DEMOSAIC_CFG1 + 0x04);

	/*
	 * Color correction: identity matrix, Q7 (0x80 = 1.0) in the low
	 * 12-bit field and duplicated in the high 16-bit field, matching
	 * stock CamX IFECC12 (0x00800080 at 0x760/0x770/0x780). The
	 * hardware matrix is in G,B,R order (rows and columns); input is
	 * RGB row-major, so permute with {G=1, B=2, R=0}.
	 */
	{
		static const int cc_perm[3] = { 1, 2, 0 };
		u32 cc[9];
		int have_cc = (pix_cc_matrix_nr >= 9);
		int oh, ih;

		/* all-zero array means "unset" -> identity, not black */
		if (have_cc) {
			int nz = 0;

			for (i = 0; i < 9; i++)
				nz |= pix_cc_matrix[i];
			if (!nz)
				have_cc = 0;
		}

		for (oh = 0; oh < 3; oh++)
			for (ih = 0; ih < 3; ih++)
				cc[oh * 3 + ih] = have_cc ?
					(pix_cc_matrix[cc_perm[oh] * 3 +
						       cc_perm[ih]] & 0xfff) :
					((oh == ih) ? 0x80 : 0);
		for (i = 0; i < 9; i++)
			writel_relaxed(cc[i] | (cc[i] << 16),
				       vfe->base + VFE_CC_CFG + i * 4);
		for (i = 9; i < 13; i++)
			writel_relaxed(0, vfe->base + VFE_CC_CFG + i * 4);
		dev_info(vfe->camss->dev,
			 "VFE%d PIX cc12 %s hw(G,B,R)=%x %x %x / %x %x %x / %x %x %x\n",
			 vfe->id, have_cc ? "custom" : "identity",
			 cc[0], cc[1], cc[2], cc[3], cc[4], cc[5], cc[6], cc[7],
			 cc[8]);
	}

	/* YUV conversion: BT.601 matrix from openpilot */
	writel_relaxed(0x00680208, vfe->base + VFE_YUV_CFG + 0x00);
	writel_relaxed(0x00000108, vfe->base + VFE_YUV_CFG + 0x04);
	writel_relaxed(0x00400000, vfe->base + VFE_YUV_CFG + 0x08);
	writel_relaxed(0x03ff0000, vfe->base + VFE_YUV_CFG + 0x0c);
	writel_relaxed(0x01c01ed8, vfe->base + VFE_YUV_CFG + 0x10);
	writel_relaxed(0x00001f68, vfe->base + VFE_YUV_CFG + 0x14);
	writel_relaxed(0x02000000, vfe->base + VFE_YUV_CFG + 0x18);
	writel_relaxed(0x03ff0000, vfe->base + VFE_YUV_CFG + 0x1c);
	writel_relaxed(0x1fb81e88, vfe->base + VFE_YUV_CFG + 0x20);
	writel_relaxed(0x000001c0, vfe->base + VFE_YUV_CFG + 0x24);
	writel_relaxed(0x02000000, vfe->base + VFE_YUV_CFG + 0x28);
	writel_relaxed(0x03ff0000, vfe->base + VFE_YUV_CFG + 0x2c);

	/* Scaler: dynamic input/output sizes */
	writel_relaxed(0x00000003, vfe->base + VFE_SCALE_Y_CFG + 0x00);
	writel_relaxed(((out_w - 1) << 16) | (in_w - 1),
		       vfe->base + VFE_SCALE_Y_CFG + 0x04);
	writel_relaxed(0x30020000, vfe->base + VFE_SCALE_Y_CFG + 0x08);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_Y_CFG + 0x0c);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_Y_CFG + 0x10);
	writel_relaxed(in_w - 1, vfe->base + VFE_SCALE_Y_CFG + 0x14);
	writel_relaxed(((out_h - 1) << 16) | (in_h - 1),
		       vfe->base + VFE_SCALE_Y_CFG + 0x18);
	writel_relaxed(0x30020000, vfe->base + VFE_SCALE_Y_CFG + 0x1c);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_Y_CFG + 0x20);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_Y_CFG + 0x24);
	writel_relaxed(in_h - 1, vfe->base + VFE_SCALE_Y_CFG + 0x28);

	writel_relaxed(0x00000003, vfe->base + VFE_SCALE_UV_CFG + 0x00);
	writel_relaxed((((out_w / 2) - 1) << 16) | (in_w - 1),
		       vfe->base + VFE_SCALE_UV_CFG + 0x04);
	writel_relaxed(0x30040000, vfe->base + VFE_SCALE_UV_CFG + 0x08);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_UV_CFG + 0x0c);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_UV_CFG + 0x10);
	writel_relaxed(in_w - 1, vfe->base + VFE_SCALE_UV_CFG + 0x14);
	writel_relaxed((((out_h / 2) - 1) << 16) | (in_h - 1),
		       vfe->base + VFE_SCALE_UV_CFG + 0x18);
	writel_relaxed(0x30040000, vfe->base + VFE_SCALE_UV_CFG + 0x1c);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_UV_CFG + 0x20);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_UV_CFG + 0x24);
	writel_relaxed(in_h - 1, vfe->base + VFE_SCALE_UV_CFG + 0x28);

	/* Crop */
	writel_relaxed(0x00000e00, vfe->base + VFE_CROP_Y_WIDTH);
	writel_relaxed(0x00000e00, vfe->base + VFE_CROP_UV_WIDTH);
	writel_relaxed(out_h - 1, vfe->base + VFE_CROP_Y_HEIGHT);
	writel_relaxed(out_w - 1, vfe->base + VFE_CROP_Y_WIDTH_OUT);
	writel_relaxed(out_h / 2 - 1, vfe->base + VFE_CROP_UV_HEIGHT);
	writel_relaxed(out_w - 1, vfe->base + VFE_CROP_UV_WIDTH_OUT);
	writel_relaxed(0x0ff00000, vfe->base + VFE_CROP_Y_RND + 0x00);
	writel_relaxed(0x00000016, vfe->base + VFE_CROP_Y_RND + 0x04);
	writel_relaxed(0x0ff00000, vfe->base + VFE_CROP_UV_RND + 0x00);
	writel_relaxed(0x00000017, vfe->base + VFE_CROP_UV_RND + 0x04);

	/* CAMIF */
	writel_relaxed(CMD_CLEAR_CAMIF_STATUS, vfe->base + VFE_CAMIF_CMD);
	writel_relaxed(CFG_RAW_CROP_EN | CFG_VFE_OUTPUT_EN | CFG_BUS_OUTPUT_EN,
		       vfe->base + VFE_CAMIF_CFG);
	writel_relaxed(0x0000aaaa, vfe->base + VFE_CAMIF_LINE_SKIP_PATTERN);
	writel_relaxed(0x0000ffff, vfe->base + VFE_CAMIF_PIXEL_SKIP_PATTERN);
	writel_relaxed(0x00000f0f, vfe->base + VFE_CAMIF_SKIP_PERIOD);
	writel_relaxed(0x00000001, vfe->base + VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed((((in_h - 1) / 2) << 16) | 0x14,
		       vfe->base + VFE_EPOCH_IRQ);

	/* 0xf80 (stock IFENode::AcquireResources) = 0xaaaa0001; the
	 * openpilot 0xf84/0xf88/0xf8c/0xfac writes are not present in the
	 * VFE175 stock capture and overwrote stats config, so drop them.
	 */
	writel_relaxed(0xaaaa0001, vfe->base + 0xf80);

	/* CAMIF raw crop: stock IFECAMIF::Execute writes 0/0 */
	writel_relaxed(0, vfe->base + VFE_CAMIF_RAW_CROP_WIDTH);
	writel_relaxed(0, vfe->base + VFE_CAMIF_RAW_CROP_HEIGHT);

	/* Gamma LUT on all 3 channels (sel 26 G, 28 B, 30 R) */
	if (t) {
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_GLUT_CH0_BANK0,
				   t->gamma[0], VFE_PIX_TUNING_GAMMA_PTS);
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_GLUT_CH1_BANK0,
				   t->gamma[1], VFE_PIX_TUNING_GAMMA_PTS);
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_GLUT_CH2_BANK0,
				   t->gamma[2], VFE_PIX_TUNING_GAMMA_PTS);
		dev_info(vfe->camss->dev,
			 "VFE%d PIX gamma from tuning: G[0]=0x%x G[63]=0x%x B[0]=0x%x B[63]=0x%x R[0]=0x%x R[63]=0x%x\n",
			 vfe->id,
			 t->gamma[0][0], t->gamma[0][63],
			 t->gamma[1][0], t->gamma[1][63],
			 t->gamma[2][0], t->gamma[2][63]);
	} else {
		vfe_pix_gamma_lut(gamma, ARRAY_SIZE(gamma));
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_GLUT_CH0_BANK0,
				   gamma, ARRAY_SIZE(gamma));
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_GLUT_CH1_BANK0,
				   gamma, ARRAY_SIZE(gamma));
		vfe_dmi_upload_lut(vfe, DMI_RAM_SEL_GLUT_CH2_BANK0,
				   gamma, ARRAY_SIZE(gamma));
	}
	writel_relaxed(0x00000000, vfe->base + VFE_GAMMA_CFG);

	/* Composite groups (stock): group0 = WM14, group1 = stats WMs
	 * 11,12,13,15,16,17, group2 = Y/UV pixel WMs, group3 = WM7/8.
	 */
	writel_relaxed(0x00004000, vfe->base + VFE_BUS_COMP_GROUP(0));
	writel_relaxed(0x0003b800, vfe->base + VFE_BUS_COMP_GROUP(1));
	writel_relaxed(BIT(wm_y) | BIT(wm_uv),
		       vfe->base + VFE_BUS_COMP_GROUP(2));
	writel_relaxed(0x00000180, vfe->base + VFE_BUS_COMP_GROUP(3));

	{
		char line[256];
		int off, j;

		for (off = 0x9a0; off < 0x1160; off += 64) {
			int n = 0;

			n += scnprintf(line + n, sizeof(line) - n,
				       "VFE%d regs %04x:", vfe->id, off);
			for (j = 0; j < 16; j++)
				n += scnprintf(line + n, sizeof(line) - n,
					       " %08x",
					       readl_relaxed(vfe->base + off + j * 4));
			dev_info(vfe->camss->dev, "%s\n", line);
		}
		for (off = 0x0; off < 0x9a0; off += 64) {
			int n = 0;

			if (off >= 0x40 && off < 0x80)
				continue;
			if (off >= 0x440 && off < 0x4c0)
				continue;
			n += scnprintf(line + n, sizeof(line) - n,
				       "VFE%d regs %04x:", vfe->id, off);
			for (j = 0; j < 16; j++)
				n += scnprintf(line + n, sizeof(line) - n,
					       " %08x",
					       readl_relaxed(vfe->base + off + j * 4));
			dev_info(vfe->camss->dev, "%s\n", line);
		}
		for (off = 0x2000; off < 0x2060; off += 64) {
			int n = 0;

			n += scnprintf(line + n, sizeof(line) - n,
				       "VFE%d regs %04x:", vfe->id, off);
			for (j = 0; j < 16; j++)
				n += scnprintf(line + n, sizeof(line) - n,
					       " %08x",
					       readl_relaxed(vfe->base + off + j * 4));
			dev_info(vfe->camss->dev, "%s\n", line);
		}
		for (off = 0x2070; off < 0x2270; off += 64) {
			int n = 0;

			n += scnprintf(line + n, sizeof(line) - n,
				       "VFE%d regs %04x:", vfe->id, off);
			for (j = 0; j < 16; j++)
				n += scnprintf(line + n, sizeof(line) - n,
					       " %08x",
					       readl_relaxed(vfe->base + off + j * 4));
			dev_info(vfe->camss->dev, "%s\n", line);
		}
		{
			static const u8 wms[] = { 3, 4, 11, 12, 13, 14, 15, 16, 17, 18, 19 };
			int w;

			for (w = 0; w < ARRAY_SIZE(wms); w++) {
				u8 wm = wms[w];
				u32 base = 0x2200 + wm * 0x100;

				dev_info(vfe->camss->dev,
					 "VFE%d wm%u cfg=%08x hdr=%08x img=%08x off=%08x w=%08x h=%08x pk=%08x st=%08x inc=%08x bl=%08x\n",
					 vfe->id, wm,
					 readl_relaxed(vfe->base + base + 0x08),
					 readl_relaxed(vfe->base + base + 0x0c),
					 readl_relaxed(vfe->base + base + 0x14),
					 readl_relaxed(vfe->base + base + 0x18),
					 readl_relaxed(vfe->base + base + 0x1c),
					 readl_relaxed(vfe->base + base + 0x20),
					 readl_relaxed(vfe->base + base + 0x24),
					 readl_relaxed(vfe->base + base + 0x28),
					 readl_relaxed(vfe->base + base + 0x58),
					 readl_relaxed(vfe->base + base + 0x5c));
			}
		}
	}
	dev_info(vfe->camss->dev,
		 "VFE%d PIX cfg done: tuning=%s gamma[0]=0x%x gamma[63]=0x%x comp_mask=0x%lx\n",
		 vfe->id, t ? pix_tuning_fw : "builtin",
		 t ? t->gamma[0][0] : gamma[0],
		 t ? t->gamma[0][63] : gamma[63],
		 (unsigned long)(BIT(wm_y) | BIT(wm_uv)));

	/* Ensure all register writes complete before reg_update */
	wmb();
}

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	bool is_pix = (line->id == VFE_LINE_PIX && !vfe_is_lite(vfe));
	u32 val;

	/*Set Debug Registers*/
	val = DEBUG_STATUS_CFG_STATUS0(1) |
	      DEBUG_STATUS_CFG_STATUS0(7);
	writel_relaxed(val, vfe->base + VFE_BUS_WM_DEBUG_STATUS_CFG);

	/* BUS_WM_INPUT_IF_ADDR_SYNC_FRAME_HEADER */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER);

	/* no clock gating at bus input */
	val = WM_CGC_OVERRIDE_ALL;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CGC_OVERRIDE);

	writel_relaxed(0x0, vfe->base + VFE_BUS_WM_TEST_BUS_CTRL);

	/* if addr_no_sync has default value then config the addr no sync reg */
	val = WM_ADDR_NO_SYNC_DEFAULT_VAL;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);

	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));

	if (is_pix) {
		u32 stride = pix->plane_fmt[0].bytesperline;
		u32 height = pix->height;
		u32 packer = 0x0e;
		bool is_uv = (wm != line->output.wm_idx[0]);

		if (is_uv)
			height /= 2;
		if (pix->pixelformat == V4L2_PIX_FMT_NV21 && is_uv)
			packer = 0x0f;

		writel_relaxed(pix->width,
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(height,
			       vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(packer,
			       vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(stride, vfe->base + VFE_BUS_WM_STRIDE(wm));

		writel_relaxed(0, vfe->base +
			       VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
		writel_relaxed(1, vfe->base +
			       VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
		writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));

		val = 1 << WM_CFG_EN | MODE_QCOM_PLAIN << WM_CFG_MODE;
		writel_relaxed(val, vfe->base + VFE_BUS_WM_CFG(wm));

		dev_info(vfe->camss->dev,
			 "VFE%d PIX wm_start wm%u (%s): %ux%u stride=%u packer=0x%x cfg=0x%x\n",
			 vfe->id, wm, is_uv ? "UV" : "Y", pix->width,
			 height, stride, packer, val);
		return;
	}

	val = WM_BUFFER_DEFAULT_WIDTH;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_PACKER_CFG(wm)); // XXX 1 for PLAIN8?

	/* Configure stride for RDIs */
	val = WM_STRIDE_DEFAULT_STRIDE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_STRIDE(wm));

	/* Enable WM */
	val = 1 << WM_CFG_EN |
	      MODE_MIPI_RAW << WM_CFG_MODE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_stop(struct vfe_device *vfe, u8 wm)
{
	/* Disable WM */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 stride = pix->plane_fmt[0].bytesperline;

	if (line->id == VFE_LINE_PIX && !vfe_is_lite(vfe)) {
		u32 height = pix->height;
		u32 packer = 0x0e;
		u32 frame_inc;
		bool is_uv = (wm != line->output.wm_idx[0]);

		if (is_uv)
			height /= 2;
		if (pix->pixelformat == V4L2_PIX_FMT_NV21 && is_uv)
			packer = 0x0f;

		frame_inc = stride * height;

		writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
		writel_relaxed(pix->width,
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(height,
			       vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(packer,
			       vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(stride, vfe->base + VFE_BUS_WM_STRIDE(wm));
		writel_relaxed(frame_inc, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
		writel_relaxed(1 << WM_CFG_EN,
			       vfe->base + VFE_BUS_WM_CFG(wm));

		if (pix_stats_en) {
			vfe_pix_stats_write_wm_regs(vfe);
			vfe_pix_stats_write_hist_regs(vfe);
		}

		dev_info_ratelimited(vfe->camss->dev,
				     "VFE%d PIX wm_update wm%u (%s): addr=0x%llx stride=%u h=%u inc=%u\n",
				     vfe->id, wm, is_uv ? "UV" : "Y",
				     (unsigned long long)addr,
				     stride, height, frame_inc);
		return;
	}

	writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	writel_relaxed(stride * pix->height, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	if (line_id == VFE_LINE_PIX && !vfe_is_lite(vfe))
		vfe->reg_update |= REG_UPDATE_PIX;
	else
		vfe->reg_update |= REG_UPDATE_RDI(line_id);

	dev_dbg(vfe->camss->dev, "VFE%d reg_update line=%d mask=0x%x\n",
		vfe->id, line_id, vfe->reg_update);

	/* Enforce ordering between previous reg writes and reg update */
	wmb();

	if (line_id == VFE_LINE_PIX && !vfe_is_lite(vfe) &&
	    pix_stats_en && pix_stats_lite)
		vfe->reg_update |= BIT(5); /* CAMIF Lite / stats reg update */
	writel_relaxed(vfe->reg_update, vfe->base + VFE_REG_UPDATE_CMD);

	/* Enforce ordering between reg update and subsequent reg writes */
	wmb();
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe,
					enum vfe_line_id line_id)
{
	if (line_id == VFE_LINE_PIX && !vfe_is_lite(vfe))
		vfe->reg_update &= ~REG_UPDATE_PIX;
	else
		vfe->reg_update &= ~REG_UPDATE_RDI(line_id);
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	vfe_reg_set(vfe, VFE_IRQ_MASK_0, ~0u);
	vfe_reg_set(vfe, VFE_IRQ_MASK_1, ~0u);

	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(0));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(1));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(2));
}

static void vfe_isr_halt_ack(struct vfe_device *vfe)
{
	complete(&vfe->halt_complete);
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *status0, u32 *status1)
{
	*status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	*status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(*status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(*status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* Enforce ordering between IRQ Clear and Global IRQ Clear */
	wmb();
	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation = readl_relaxed(vfe->base + VFE_VIOLATION_STATUS);

	pr_err_ratelimited("VFE: violation = 0x%08x\n", violation);
}

/*
 * vfe_isr - VFE module interrupt handler
 * @irq: Interrupt line
 * @dev: VFE device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 status0, status1, vfe_bus_status[VFE_LINE_NUM_MAX];
	int rdi_num = vfe->res->is_lite ? 4 : 3;
	int i, wm;

	status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* BUS has 3 IRQ status register sets (0..2). */
	for (i = 0; i < 3; i++) {
		vfe_bus_status[i] = readl_relaxed(vfe->base + VFE_BUS_IRQ_STATUS(i));
		writel_relaxed(vfe_bus_status[i], vfe->base + VFE_BUS_IRQ_CLEAR(i));
	}

	/* Enforce ordering between IRQ reading and interpretation */
	wmb();

	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
	writel_relaxed(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);

	if (status0 & (STATUS_0_CAMIF_SOF | STATUS_0_CAMIF_REG_UPDATE |
		       STATUS_0_RDI_REG_UPDATE(0) | STATUS_0_RDI_REG_UPDATE(1) |
		       STATUS_0_RDI_REG_UPDATE(2)))
		dev_dbg(vfe->camss->dev,
			"VFE%d isr0=0x%x isr1=0x%x bus0=0x%x bus1=0x%x\n",
			vfe->id, status0, status1, vfe_bus_status[0],
			vfe_bus_status[1]);

	if (status0 & STATUS_0_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	if (!vfe->res->is_lite) {
		if (status0 & STATUS_0_CAMIF_SOF)
			vfe->isr_ops.sof(vfe, VFE_LINE_PIX);
		if (status0 & STATUS_0_CAMIF_REG_UPDATE) {
			dev_info_ratelimited(vfe->camss->dev,
					     "VFE%d PIX reg_update done\n",
					     vfe->id);
			vfe->isr_ops.reg_update(vfe, VFE_LINE_PIX);
		}
	}

	for (i = VFE_LINE_RDI0; i < rdi_num; i++)
		if (status0 & STATUS_0_RDI_REG_UPDATE(i))
			vfe->isr_ops.reg_update(vfe, i);

	for (i = VFE_LINE_RDI0; i < rdi_num; i++)
		if (status1 & STATUS_1_RDI_SOF(i))
			vfe->isr_ops.sof(vfe, i);

	for (i = 0; i < MSM_VFE_COMPOSITE_IRQ_NUM; i++)
		if (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(i))
			vfe->isr_ops.comp_done(vfe, i);

	for (wm = 0; wm < MSM_VFE_IMAGE_MASTERS_NUM; wm++) {
		if (!(vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(wm)))
			continue;

		if (vfe->wm_output_map[wm] == VFE_LINE_NONE)
			continue;

		/* Multi-WM PIX is completed through composite done. */
		if (!vfe->res->is_lite &&
		    vfe->wm_output_map[wm] == VFE_LINE_PIX &&
		    vfe->line[VFE_LINE_PIX].output.wm_num > 1)
			continue;

		vfe->isr_ops.wm_done(vfe, wm);
	}

	return IRQ_HANDLED;
}

/*
 * vfe_halt - Trigger halt on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_halt(struct vfe_device *vfe)
{
	/* rely on vfe_disable_output() to stop the VFE */
	return 0;
}

/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	int ret;

	mutex_lock(&vfe->stream_lock);

	if (!vfe->stream_count)
		vfe_enable_irq_common(vfe);

	vfe->stream_count++;

	mutex_unlock(&vfe->stream_lock);

	ret = vfe_get_output_v2(line);
	if (ret < 0)
		goto error_get_output;

	if (line->id == VFE_LINE_PIX && !vfe_is_lite(vfe)) {
		vfe_pix_configure_isp(vfe, line);
		vfe_reg_update(vfe, VFE_LINE_PIX);
	}

	ret = vfe_enable_output_v2(line);
	if (ret < 0)
		goto error_enable_output;

	vfe->was_streaming = 1;

	return 0;

error_enable_output:
	vfe_put_output(line);

error_get_output:
	mutex_lock(&vfe->stream_lock);

	vfe->stream_count--;

	mutex_unlock(&vfe->stream_lock);

	return ret;
}

/*
 * vfe_isr_sof - Process start of frame interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_sof(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	if (pix_stats_en && line_id == VFE_LINE_PIX) {
		vfe_pix_stats_write_wm_regs(vfe);
		vfe_pix_stats_write_hist_regs(vfe);
	}
}

/*
 * vfe_isr_reg_update - Process reg update interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct vfe_output *output;
	unsigned long flags;

	/* Re-program stats WMs + hist ROI after the reg_update latch. */
	if (pix_stats_en && line_id == VFE_LINE_PIX) {
		vfe_pix_stats_write_wm_regs(vfe);
		vfe_pix_stats_write_hist_regs(vfe);
	}

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update_clear(vfe, line_id);

	output = &vfe->line[line_id].output;

	if (output->wait_reg_update) {
		output->wait_reg_update = 0;
		complete(&output->reg_update);
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/*
 * vfe_isr_wm_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
static void vfe_isr_wm_done(struct vfe_device *vfe, u8 wm)
{
	struct vfe_line *line;
	struct camss_buffer *ready_buf;
	struct vfe_output *output;
	unsigned long flags;
	unsigned int i;
	u32 index;
	u64 ts = ktime_get_ns();

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (vfe->wm_output_map[wm] == VFE_LINE_NONE) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Received wm done for unmapped index\n");
		goto out_unlock;
	}
	line = &vfe->line[vfe->wm_output_map[wm]];
	output = &line->output;

	/* For multi-WM (PIX NV12), only process on the last WM. */
	if (!vfe->res->is_lite && line->id == VFE_LINE_PIX &&
	    output->wm_num > 1 && wm != output->wm_idx[output->wm_num - 1])
		goto out_unlock;

	ready_buf = output->buf[0];
	if (!ready_buf) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Missing ready buf %d!\n", output->state);
		goto out_unlock;
	}

	ready_buf->vb.vb2_buf.timestamp = ts;
	ready_buf->vb.sequence = output->sequence++;

	index = 0;
	output->buf[0] = output->buf[1];
	if (output->buf[0])
		index = 1;

	output->buf[index] = vfe_buf_get_pending(output);

	if (output->buf[index]) {
		for (i = 0; i < output->wm_num; i++)
			vfe_wm_update(vfe, output->wm_idx[i],
				      output->buf[index]->addr[i], line);
	} else {
		output->gen2.active_num--;
	}

	dev_info_ratelimited(vfe->camss->dev,
			     "VFE%d line %d wm%u done: seq=%u ready=0x%llx next=%s active=%d\n",
			     vfe->id, line->id, wm, ready_buf->vb.sequence,
			     (unsigned long long)ready_buf->addr[0],
			     output->buf[index] ? "queued" : "none",
			     output->gen2.active_num);

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	vb2_buffer_done(&ready_buf->vb.vb2_buf, VB2_BUF_STATE_DONE);

	return;

out_unlock:
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

static const struct vfe_isr_ops vfe_isr_ops_170 = {
	.reset_ack = vfe_isr_reset_ack,
	.halt_ack = vfe_isr_halt_ack,
	.reg_update = vfe_isr_reg_update,
	.sof = vfe_isr_sof,
	.comp_done = vfe_isr_comp_done,
	.wm_done = vfe_isr_wm_done,
};

static const struct camss_video_ops vfe_video_ops_170 = {
	.queue_buffer = vfe_queue_buffer_v2,
	.flush_buffers = vfe_flush_buffers,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->isr_ops = vfe_isr_ops_170;
	vfe->video_ops = vfe_video_ops_170;
}

const struct vfe_hw_ops vfe_ops_170 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_disable,
	.vfe_enable = vfe_enable,
	.vfe_halt = vfe_halt,
	.violation_read = vfe_violation_read,
	.vfe_wm_start = vfe_wm_start,
	.vfe_wm_stop = vfe_wm_stop,
	.vfe_wm_update = vfe_wm_update,
};
