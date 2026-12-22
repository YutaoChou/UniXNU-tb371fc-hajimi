// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo TB-J716F (SM8250-AC) PM8150B gen4 fuel gauge and SMB5 charger register map
// and pure decoding arithmetic (host-tested by J716fBatteryBoardTest.c).
// Verified against TB-J716F stock DTB (qcom,pm8150b@2: qpnp,fg@4000..4300, qcom,qpnp-smb5@1000..1700)
// and Linux qpnp-fg-gen4.c / fg-reg.h / fg-util.c / smb5-lib.c.
//
// SPMI PPID = (USID << 8) | (peripheral_address >> 8); PM8150B is USID 2:
//   0x240 fg-batt-soc   0x09 MSOC, 0x0A MSOC_CP (0..255, 255 = full)
//   0x241 fg-batt-info  0xA0/A1 VBATT (CP 0xA6/A7): uV = raw * 122070 / 1000
//                       0xA2/A3 IBATT (CP 0xA8/A9): uA = sign15(raw) * 488281 / 1000
//                       0x50/51 BATT_TEMP (10-bit signed, 0.25 C/LSB)
//   0x210 SMB5 CHGR     0x06 stage bits 2:0 (1 trickle, 2 pre, 3 full-on, 4 taper, 5 terminate, 7 disabled)
//                       0x42 charge enable bit 0
//   0x212 SMB5 BATIF    0x10 bit 5:4 battery missing
//   0x213 SMB5 USBIN    0x10 bit 4 VBUS present
//   0x216 SMB5 MISC     0x53 watchdog config (read-only)

#ifndef J716F_BATTERY_BOARD_H
#define J716F_BATTERY_BOARD_H

#include <stdint.h>

#define BAT_PPID_FG_SOC   0x240u
#define BAT_PPID_FG_INFO  0x241u
#define BAT_PPID_FG_RRADC 0x242u
#define BAT_PPID_FG_MEMIF 0x243u
#define BAT_PPID_SMB_CHGR  0x210u
#define BAT_PPID_SMB_DCDC  0x211u
#define BAT_PPID_SMB_BATIF 0x212u
#define BAT_PPID_SMB_USBIN 0x213u
#define BAT_PPID_SMB_MISC  0x216u

#define BAT_FG_MSOC         0x09u
#define BAT_FG_MSOC_CP      0x0Au
#define BAT_FG_VBATT_LSB    0xA0u
#define BAT_FG_VBATT_LSB_CP 0xA6u
#define BAT_FG_IBATT_LSB    0xA2u
#define BAT_FG_IBATT_LSB_CP 0xA8u
#define BAT_FG_BATT_TEMP_LSB 0x50u

#define BAT_FG_TEMP_SRAM_WORD 328u
#define BAT_FG_SRAM_RD_DATA0  0x67u
#define BAT_FG_MEM_INTF_CFG   0x50u
#define BAT_FG_IMA_CTL        0x51u
#define BAT_FG_IMA_OPR_STS    0x54u
#define BAT_FG_IMA_EXP_STS    0x55u
#define BAT_FG_IMA_HW_STS     0x56u
#define BAT_FG_IMA_ERR_STS    0x5Fu
#define BAT_FG_ADDR_LSB       0x61u
#define BAT_FG_MEM_GNT        0x80u
#define BAT_FG_MEM_IACS_SLCT  0x20u
#define BAT_FG_IACS_RDY       0x02u

#define BAT_SMB_CHG_STAGE     0x06u
#define BAT_SMB_CHG_ENABLE    0x42u
#define BAT_SMB_USBIN_RT_STS  0x10u
#define BAT_SMB_BATIF_RT_STS  0x10u
#define BAT_SMB_WDOG_CFG      0x53u
#define BAT_SMB_STAGE_TRICKLE   1u
#define BAT_SMB_STAGE_TAPER     4u
#define BAT_SMB_STAGE_TERMINATE 5u
#define BAT_SMB_USBIN_PLUGIN    (1u << 4)
#define BAT_SMB_BATT_MISSING    ((1u << 5) | (1u << 4))

#define BAT_SOC_FULL     255u
#define BAT_DESIGN_MAH   8600u
#define BAT_TIME_UNKNOWN 0xFFFFu

static inline unsigned battery_percent(unsigned raw) {
    if (raw >= BAT_SOC_FULL) return 100u;
    if (!raw) return 0u;
    return ((raw - 1u) * 98u + 126u) / 253u + 1u;
}

// Guard against uncalibrated MSOC reading <=5% when cell voltage is clearly healthy (>=3350 mV).
static inline unsigned battery_percent_with_voltage_guard(unsigned raw_soc, int voltage_mv) {
    unsigned pct = battery_percent(raw_soc);
    if (pct <= 5u && voltage_mv >= 3350) {
        int mv = voltage_mv > 4350 ? 4350 : voltage_mv;
        unsigned v_pct = (unsigned)((mv - 3300) * 90 / 1050 + 6);
        if (v_pct > pct) pct = v_pct;
    }
    return pct;
}

static inline int battery_voltage_uv(unsigned raw) {
    return (int)((uint64_t)raw * 122070u / 1000u);
}

static inline int battery_current_ua(unsigned raw) {
    int v = (int)(raw & 0x7FFFu);
    if (raw & 0x8000u) v -= 0x8000;
    return (int)(((int64_t)v * 488281) / 1000);
}

static inline int battery_temp_millic(unsigned raw) {
    int v = (int)(raw & 0x3FFu);
    if (raw & 0x200u) v -= 0x400;
    return v * 250;
}

static inline int battery_charging(unsigned stage) {
    return stage >= BAT_SMB_STAGE_TRICKLE && stage <= BAT_SMB_STAGE_TAPER;
}

static inline uint16_t battery_u16(const uint8_t *bytes) {
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

// ============================================================================
// Lenovo Xiaoxin Pad Pro 12.7 (2023, TB371FC / spinel, SM8250-AC)
// Verified against TB371FC stock DTB/DTBO (dtbo_2 fragment@74: qupv3_se3_i2c@98c000,
// mitsumi,mm8013c06 @ 0x55; PM8150B qpnp,fg disabled, qcom,qpnp-smb5 ok),
// mainline drivers/power/supply/mm8013.c, gcc-sm8250.c, and pinctrl-sm8250.c.
// ============================================================================

#define TB371_BAT_GCC_BASE          0x00100000ULL
#define TB371_BAT_GCC_SIZE          0x00060000u
#define TB371_BAT_SE3_BASE          0x0098C000ULL /* qupv3_se3_i2c (wrapper 0 SE3) */
#define TB371_BAT_SE3_SIZE          0x00004000u
#define TB371_BAT_TLMM_NORTH_BASE   0x0F900000ULL /* NORTH tile: GPIO 119/120 */
#define TB371_BAT_TLMM_NORTH_SIZE   0x00080000u
#define TB371_BAT_GPIO_STRIDE       0x00001000u

#define TB371_BAT_GPIO_SDA          119u /* NORTH, func 1 (qup3) */
#define TB371_BAT_GPIO_SCL          120u /* NORTH, func 1 (qup3) */
#define TB371_BAT_FUNC_QUP3         1u

/* Shared GCC_APCS_CLOCK_BRANCH_ENA_VOTE_1 (0x52008): preserve PCIe0 (0..5) and BT SE6 (16)! */
#define TB371_BAT_GCC_VOTE          0x52008u
#define TB371_BAT_GCC_VOTE_WRAP0    ((1u << 6) | (1u << 7) | (1u << 8) | (1u << 9))
#define TB371_BAT_GCC_VOTE_S3       (1u << 13)
#define TB371_BAT_GCC_VOTE_ALL      (TB371_BAT_GCC_VOTE_WRAP0 | TB371_BAT_GCC_VOTE_S3)
#define TB371_BAT_CBCR_M_AHB        0x17004u
#define TB371_BAT_CBCR_S_AHB        0x17008u
#define TB371_BAT_CBCR_CORE         0x23000u
#define TB371_BAT_CBCR_CORE_2X      0x23008u
#define TB371_BAT_CBCR_S3           0x1739cu
#define TB371_BAT_RCG_S3_CMD        0x173a0u
#define TB371_BAT_RCG_S3_CFG        0x173a4u
#define TB371_BAT_RCG_S3_DFS_CTRL   0x173b4u
#define TB371_BAT_RCG_S3_PERF0      0x173bcu
#define TB371_BAT_RCG_UPDATE        (1u << 0)
#define TB371_BAT_RCG_ROOT_EN       (1u << 1)
#define TB371_BAT_RCG_ROOT_OFF      (1u << 31)
#define TB371_BAT_RCG_CFG_CXO19M    0x00100001u

/* GENI SE3 takeover/init registers (mainline include/linux/soc/qcom/geni-se.h). */
#define TB371_BAT_SE_FORCE_DEFAULT  0x020u
#define TB371_BAT_SE_OUTPUT_CTRL    0x024u
#define TB371_BAT_SE_CGC_CTRL       0x028u
#define TB371_BAT_SE_GENI_STATUS    0x040u
#define TB371_BAT_SE_CLK_SEL        0x07cu
#define TB371_BAT_SE_DFS_IF_CFG     0x080u
#define TB371_BAT_SE_S_CMD_CTRL     0x634u
#define TB371_BAT_SE_S_IRQ_CLEAR    0x648u
#define TB371_BAT_SE_RX_WATERMARK   0x810u
#define TB371_BAT_SE_RX_RFR_WM      0x814u
#define TB371_BAT_SE_IOS            0x908u
#define TB371_BAT_SE_M_GP_LENGTH    0x910u
#define TB371_BAT_SE_DMA_TX_IRQ_CLR 0xc44u
#define TB371_BAT_SE_DMA_RX_IRQ_CLR 0xd44u
#define TB371_BAT_SE_GSI_EVENT_EN   0xe18u
#define TB371_BAT_SE_DMA_GEN_CFG    0xe30u
#define TB371_BAT_SE_DMA_IF_STATUS  0xe40u
#define TB371_BAT_SE_DMA_TX_FSM_RST 0xc58u
#define TB371_BAT_SE_DMA_RX_FSM_RST 0xd58u

/* GENI I2C 100 kHz timing at 19.2 MHz CXO (i2c-qcom-geni.c: {7, 10, 12, 26}). */
#define TB371_BAT_SE_CLK_DIV        7u
#define TB371_BAT_SE_T_HIGH         10u
#define TB371_BAT_SE_T_LOW          12u
#define TB371_BAT_SE_T_CYCLE        26u

/* Mitsumi MM8013C06 I2C fuel gauge (7-bit address 0x55, 16-bit little-endian registers). */
#define MM8013_I2C_ADDR             0x55u
#define MM8013_REG_TEMP             0x06u /* 0.1 K (deci-Kelvin) */
#define MM8013_REG_VOLT             0x08u /* mV */
#define MM8013_REG_FLAGS            0x0au /* status flags bitmask */
#define MM8013_REG_REM_CAP          0x0cu /* nominal/remaining charge capacity, mAh */
#define MM8013_REG_FULL_CAP         0x0eu /* full charge capacity, mAh */
#define MM8013_REG_AVG_CURR         0x14u /* signed 16-bit mA (+ charging, - discharging) */
#define MM8013_REG_TTE              0x16u /* average time to empty, minutes (0xFFFF unknown) */
#define MM8013_REG_TTF              0x18u /* average time to full, minutes (0xFFFF unknown) */
#define MM8013_REG_CYCLES           0x2au /* cycle count */
#define MM8013_REG_SOC              0x2cu /* state of charge, 0..100 % */
#define MM8013_REG_DESIGN_CAP       0x3cu /* design capacity, mAh (~10200 on TB371FC) */

#define MM8013_FLAG_DSG             (1u << 0)
#define MM8013_FLAG_CHG             (1u << 8)
#define MM8013_FLAG_FC              (1u << 9)
#define MM8013_FLAG_CHG_INH         (1u << 11)

#define BAT_TB371_DESIGN_MAH        10200u

static inline uint16_t mm8013_u16_le(uint32_t geni_rx) {
    return (uint16_t)(geni_rx & 0xFFFFu);
}

static inline unsigned mm8013_soc_percent(uint16_t raw) {
    return raw > 100u ? 100u : (unsigned)raw;
}

static inline int mm8013_temp_centic(uint16_t raw_dk) {
    return ((int)raw_dk - 2731) * 10;
}

static inline int mm8013_temp_valid(uint16_t raw_dk) {
    if (!raw_dk) return 0;
    const int cc = mm8013_temp_centic(raw_dk);
    return cc >= -4000 && cc <= 9000;
}

static inline int mm8013_current_ma(uint16_t raw) {
    return (int)(int16_t)raw;
}

static inline int mm8013_sample_sane(uint16_t soc_raw, uint16_t voltage_mv) {
    return soc_raw <= 100u && voltage_mv >= 2500u && voltage_mv <= 5000u;
}

static inline int mm8013_is_charging(uint16_t flags, int smb_ok, unsigned smb_stage, int external) {
    const int fg_chg = ((flags & MM8013_FLAG_CHG) != 0u) && ((flags & MM8013_FLAG_DSG) == 0u);
    if (smb_ok) {
        return external && (battery_charging(smb_stage) || fg_chg);
    }
    return fg_chg;
}

static inline int mm8013_is_full(uint16_t flags, unsigned percent, int smb_ok, unsigned smb_stage, int external) {
    const int fg_fc = (flags & MM8013_FLAG_FC) != 0u;
    if (smb_ok) {
        return external && (smb_stage == BAT_SMB_STAGE_TERMINATE || fg_fc || percent >= 100u);
    }
    return fg_fc || (percent >= 100u && !(flags & MM8013_FLAG_DSG));
}

#endif // J716F_BATTERY_BOARD_H
