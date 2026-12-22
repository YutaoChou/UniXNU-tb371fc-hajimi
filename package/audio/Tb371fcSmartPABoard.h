/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Hardware constants and TFA9894 register sequences for Lenovo Xiaoxin Pad Pro 12.7 (TB371FC, SM8250).
 *
 * Every address, bit, and register value is verified directly against TB371FC stock DTB/DTBO,
 * vendor/lib/modules/audio_tfa98xx.ko (tfa9894_specific, tfa9894_set_mute, tfa9894_dsp_system_stable),
 * and vendor/firmware/tfa98xx_QS.cnt (4x TFA9894N1A1 on PRI_TDM_RX_0 4-slot 32-bit 48 kHz).
 * Pure C header with zero IOKit dependencies so it can be host-tested under ASan/UBSan. */
#ifndef TB371FC_SMARTPA_BOARD_H
#define TB371FC_SMARTPA_BOARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* QUPv3 wrapper 2 SE1 (qupv3_se15_i2c) on SM8250 TB371FC. */
#define TB371FC_PA_GCC_BASE         0x00100000ULL
#define TB371FC_PA_GCC_SIZE         0x00060000u
#define TB371FC_PA_SE_BASE          0x00884000ULL
#define TB371FC_PA_SE_SIZE          0x00004000u

/* GCC vote register 0x52010 is SHARED with Touch SPI SE14 (Tb371fcTouchBoard.h: BIT(0..4) = 0x1f).
 * Always OR TB371FC_PA_GCC_VOTE_BITS into 0x52010 — NEVER clear BIT(4)! */
#define TB371FC_PA_GCC_VOTE         0x00052010u
#define TB371FC_PA_GCC_VOTE_BITS    ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5)) /* 0x2f */
#define TB371FC_PA_WRAP2_M_AHB_CBCR 0x0001e004u
#define TB371FC_PA_WRAP2_S_AHB_CBCR 0x0001e008u
#define TB371FC_PA_WRAP2_CORE_CBCR  0x00023270u
#define TB371FC_PA_WRAP2_CORE2X_CBCR 0x00023278u
#define TB371FC_PA_WRAP2_S1_CBCR    0x0001e13cu
#define TB371FC_PA_S1_RCG_CMD       0x0001e140u
#define TB371FC_PA_S1_RCG_CFG       0x0001e144u
#define TB371FC_PA_RCG_UPDATE       (1u << 0)
#define TB371FC_PA_RCG_ROOT_EN      (1u << 1)
#define TB371FC_PA_RCG_ROOT_OFF     (1u << 31)
#define TB371FC_PA_RCG_CFG_CXO19M   0x00100001u

/* TLMM (0x0F000000): I2C15 pins in SOUTH tile (0x500000), 4x reset GPIOs in NORTH tile (0x900000). */
#define TB371FC_PA_TLMM_BASE        0x0f000000ULL
#define TB371FC_PA_TLMM_SIZE        0x01000000u
#define TB371FC_PA_TILE_WEST        0x00100000u
#define TB371FC_PA_TILE_SOUTH       0x00500000u
#define TB371FC_PA_TILE_NORTH       0x00900000u
#define TB371FC_PA_GPIO_STRIDE      0x00001000u

#define TB371FC_PA_GPIO_SDA         44u /* SOUTH, func 1 (qup15) */
#define TB371FC_PA_GPIO_SCL         45u /* SOUTH, func 1 (qup15) */
#define TB371FC_PA_I2C_FUNC_QUP15   1u

/* Per-speaker I2C 7-bit addresses and NORTH-tile reset GPIOs (tb371fc-stock.dts i2c@884000). */
#define TB371FC_PA_COUNT            4u
#define TB371FC_PA_ADDR_PRI_L       0x34u
#define TB371FC_PA_ADDR_PRI_R       0x37u
#define TB371FC_PA_ADDR_SEC_L       0x36u
#define TB371FC_PA_ADDR_SEC_R       0x35u

#define TB371FC_PA_RST_PRI_L        115u /* 0x73, NORTH */
#define TB371FC_PA_RST_PRI_R        116u /* 0x74, NORTH */
#define TB371FC_PA_RST_SEC_L        118u /* 0x76, NORTH */
#define TB371FC_PA_RST_SEC_R        117u /* 0x75, NORTH */

/* GENI SE15 100 kHz timing at 19.2 MHz CXO (i2c-qcom-geni.c: {7, 10, 12, 26}). */
#define TB371FC_PA_SE_CLK_SEL       0x7cu
#define TB371FC_PA_SE_CLK_DIV       7u
#define TB371FC_PA_SE_T_HIGH        10u
#define TB371FC_PA_SE_T_LOW         12u
#define TB371FC_PA_SE_T_CYCLE       26u

/* TFA9894 registers and revision IDs. */
#define TFA9894_REG_SYS_CTRL0       0x00u
#define TFA9894_REG_SYS_CTRL1       0x01u
#define TFA9894_REG_AUDIO_CTRL      0x02u
#define TFA9894_REG_REV             0x03u
#define TFA9894_REG_CLK_CTRL        0x04u
#define TFA9894_REG_KEY2            0x0fu
#define TFA9894_REG_STATUS0         0x10u
#define TFA9894_REG_STATUS1         0x11u
#define TFA9894_REG_STATUS4         0x14u
#define TFA9894_REG_TDM_CFG0        0x20u
#define TFA9894_REG_TDM_CFG1        0x21u
#define TFA9894_REG_TDM_CFG2        0x22u
#define TFA9894_REG_TDM_CFG3        0x23u
#define TFA9894_REG_TDM_CFG4        0x24u
#define TFA9894_REG_AUDIO_GAIN      0x50u
#define TFA9894_REG_AUDIO_MUTE      0x51u
#define TFA9894_REG_KEY1            0xa0u
#define TFA9894_REG_KEY1_SEED       0xfbu

#define TFA9894_REV_MASK            0x00ffu
#define TFA9894_REV_ID              0x0094u
#define TFA9894_REV_N1A1            0x0a94u
#define TFA9894_REV_N1A2            0x1a94u
#define TFA9894_REV_N2A1            0x2a94u
#define TFA9894_REV_N2A2            0x3a94u

#define TFA9894_STATUS0_PLLS        (1u << 1) /* PLL lock: bf 0x1010 */
#define TFA9894_STATUS0_CLKS        (1u << 6) /* tfa9894_dsp_system_stable: bf 0x1060 */

typedef struct {
    const char *name;
    uint8_t addr;
    uint8_t reset_gpio;
    uint8_t tdm_slot;     /* Dedicated RX slot 0..3 (TDMSPKS in reg 0x23[3:0] for bypass mode) */
    uint16_t tdm_cfg3;    /* reg 0x23[7:0]: TDMDCS[7:4] | TDMSPKS[3:0] */
    uint16_t tdm_cfg4;    /* reg 0x24[15:12] (TDMCF2S) | [7:0] */
} Tb371fcPaSlot;

static const Tb371fcPaSlot kTb371fcPaSlots[TB371FC_PA_COUNT] = {
    {"pri_l", TB371FC_PA_ADDR_PRI_L, TB371FC_PA_RST_PRI_L, 0u, 0x0010u, 0x0010u},
    {"pri_r", TB371FC_PA_ADDR_PRI_R, TB371FC_PA_RST_PRI_R, 1u, 0x0001u, 0x1010u},
    {"sec_l", TB371FC_PA_ADDR_SEC_L, TB371FC_PA_RST_SEC_L, 2u, 0x0032u, 0x2010u},
    {"sec_r", TB371FC_PA_ADDR_SEC_R, TB371FC_PA_RST_SEC_R, 3u, 0x0023u, 0x3010u},
};

typedef struct {
    uint8_t reg;
    uint16_t mask;
    uint16_t val;
} Tb371fcPaRegOp;

/* tfa9894_specific() register writes per revision (verified from TB371FC audio_tfa98xx.ko). */
static const Tb371fcPaRegOp kTfa9894SpecN1A1[] = {
    {0x00u, 0xffffu, 0xa245u},
    {0x02u, 0xffffu, 0x51e8u},
    {0x52u, 0xffffu, 0xbe17u},
    {0x57u, 0xffffu, 0x0344u},
    {0x61u, 0xffffu, 0x0033u},
    {0x71u, 0xffffu, 0x00cfu},
    {0x72u, 0xffffu, 0x34a9u},
    {0x73u, 0xffffu, 0x3808u},
    {0x76u, 0xffffu, 0x0067u},
    {0x80u, 0xffffu, 0x0000u},
    {0x81u, 0xffffu, 0x5715u},
    {0x82u, 0xffffu, 0x0104u},
};

static const Tb371fcPaRegOp kTfa9894SpecN1A2[] = {
    {0x00u, 0xffffu, 0xa245u},
    {0x01u, 0xffffu, 0x15dau},
    {0x02u, 0xffffu, 0x5288u},
    {0x52u, 0xffffu, 0xbe17u},
    {0x53u, 0xffffu, 0x0dbeu},
    {0x56u, 0xffffu, 0x05c3u},
    {0x57u, 0xffffu, 0x0344u},
    {0x61u, 0xffffu, 0x0032u},
    {0x71u, 0xffffu, 0x00cfu},
    {0x72u, 0xffffu, 0x34a9u},
    {0x73u, 0xffffu, 0x38c8u},
    {0x76u, 0xffffu, 0x0067u},
    {0x80u, 0xffffu, 0x0000u},
    {0x81u, 0xffffu, 0x5799u},
    {0x82u, 0xffffu, 0x0104u},
};

static const Tb371fcPaRegOp kTfa9894SpecN2[] = {
    {0x01u, 0xffffu, 0x15dau},
    {0x02u, 0xffffu, 0x51e8u},
    {0x04u, 0xffffu, 0x0200u},
    {0x52u, 0xffffu, 0xbe17u},
    {0x53u, 0xffffu, 0x0dbeu},
    {0x57u, 0xffffu, 0x0344u},
    {0x61u, 0xffffu, 0x0032u},
    {0x71u, 0xffffu, 0x6ecfu},
    {0x72u, 0xffffu, 0xb4a9u},
    {0x73u, 0xffffu, 0x38c8u},
    {0x76u, 0xffffu, 0x0067u},
    {0x80u, 0xffffu, 0x0000u},
    {0x81u, 0xffffu, 0x5799u},
    {0x82u, 0xffffu, 0x0104u},
};

/* Common TDM + boost configuration across all 4 amps (from TB371FC tfa98xx_QS.cnt). */
static const Tb371fcPaRegOp kTfa9894BoardCommon[] = {
    {0x21u, 0x0f0fu, 0x0304u}, /* 4 slots, 128 BCK/frame (6.144 MHz @ 48 kHz) */
    {0x22u, 0x7c1fu, 0x7c1fu}, /* 32-bit slot length (31), 32-bit sample size (31, MSB-aligned) */
    {0x20u, 0x01dfu, 0x0047u}, /* TDME=1, TDMSPKE=1, TDMDCE=1, TDMCF2E=1, TDMCLINV=0, TDMFSPOL=0 */
    {0x70u, 0xffc0u, 0x8fc0u}, /* DC-DC boost settings */
    {0x57u, 0x00ffu, 0x0044u}, /* Amp/current sense gain settings */
    {0x72u, 0x7c1fu, 0x3409u}, /* Boost current/voltage limits */
    {0x50u, 0x803cu, 0x8010u}, /* Audio gain & limiter settings */
    {0x02u, 0x07efu, 0x02c8u}, /* 48 kHz sample rate (AUDFS=8) + FRACTDEL=0x16 */
};

/* Pure-I2C DSP-bypass power-on preamble (from TB371FC tfa98xx_QS.cnt profile "bypass" and
 * audio_tfa98xx.ko tfa_dev_set_state TFA_STATE_INIT_CF). Setting MANSCONF=1 (0x01[2]) BEFORE
 * clearing PWDN=0 (0x00[0]) is mandatory so the HW manager exits wait_for_source_settings
 * and locks the PLL (PLLS=1, CLKS=1). */
static const Tb371fcPaRegOp kTfa9894BypassPowerOn[] = {
    {0x04u, 0x0040u, 0x0000u}, /* tfa9894_set_osc_powerdown(0): MANAOOSC=0 */
    {0x57u, 0x0300u, 0x0000u}, /* bypass profile: DCINSEL=0 */
    {0x01u, 0x0007u, 0x0004u}, /* bypass profile: AMPINSEL=0 + TFA_STATE_INIT_CF: MANSCONF=1 */
    {0x00u, 0x207du, 0x2018u}, /* PWDN=0, CFE=0, AMPE=1, DCA=1, SBSL=0, AMPC=0, HPFBYP=1 */
};

/* Transition to TFA_STATE_OPERATING (SBSL=1) and unmute (CFSM=0) once CLKS=1. */
static const Tb371fcPaRegOp kTfa9894BypassPlay[] = {
    {0x00u, 0x0039u, 0x0038u}, /* PWDN=0, AMPE=1, DCA=1, SBSL=1 (operating) */
    {0x51u, 0x0008u, 0x0000u}, /* tfa9894_set_mute(0): CFSM=0 (unmute) */
};

static inline uint32_t tb371fc_pa_tlmm_ctl(uint32_t tile, uint32_t gpio)
{
    return tile + gpio * TB371FC_PA_GPIO_STRIDE;
}

static inline uint32_t tb371fc_pa_spec_ops(uint16_t rev, const Tb371fcPaRegOp **ops)
{
    switch (rev) {
    case TFA9894_REV_N1A1:
        if (ops) *ops = kTfa9894SpecN1A1;
        return (uint32_t)(sizeof(kTfa9894SpecN1A1) / sizeof(kTfa9894SpecN1A1[0]));
    case TFA9894_REV_N1A2:
        if (ops) *ops = kTfa9894SpecN1A2;
        return (uint32_t)(sizeof(kTfa9894SpecN1A2) / sizeof(kTfa9894SpecN1A2[0]));
    case TFA9894_REV_N2A1:
    case TFA9894_REV_N2A2:
        if (ops) *ops = kTfa9894SpecN2;
        return (uint32_t)(sizeof(kTfa9894SpecN2) / sizeof(kTfa9894SpecN2[0]));
    default:
        /* Fallback for unknown TFA9894 minor revision: use N1A1 table. */
        if ((rev & TFA9894_REV_MASK) == TFA9894_REV_ID) {
            if (ops) *ops = kTfa9894SpecN1A1;
            return (uint32_t)(sizeof(kTfa9894SpecN1A1) / sizeof(kTfa9894SpecN1A1[0]));
        }
        if (ops) *ops = 0;
        return 0u;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* TB371FC_SMARTPA_BOARD_H */
