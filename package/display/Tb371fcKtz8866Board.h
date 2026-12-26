/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Hardware constants for the two KTZ8866 backlight chips of Lenovo Xiaoxin Pad Pro 12.7 (TB371FC, SM8250): chip A on
 * qupv3_se5_i2c, chip B on qupv3_se11_i2c. Every address, bit and pin was checked against the decompiled TB371FC stock DTB
 * ("tb371fc-stock.dts") and its overlay ("dtbo-02" = dtbo-02-id0x0-rev0x0.dts), mainline gcc-sm8250.c, pinctrl-sm8250.c and
 * sm8250.dtsi; "file:line" is next to each constant. Pure C with no IOKit so it can be host-tested. */
#ifndef TB371FC_KTZ8866_BOARD_H
#define TB371FC_KTZ8866_BOARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "Tb371fcKtz8866.h"

#define TB371FC_KTZ_GCC_BASE         0x00100000ULL
#define TB371FC_KTZ_GCC_SIZE         0x00060000u
/* One 16 MiB window as the stock kona-pinctrl sees it (tb371fc-stock.dts:9891-9893 pinctrl@f000000 reg <0xf000000 0x1000000>).
 * Mainline splits the same range into tiles west 0x0f100000 / south 0x0f500000 / north 0x0f900000
 * (sm8250.dtsi:5141-5146); each GPIO's control register is tile + gpio * 0x1000 (pinctrl-sm8250.c:24,43). */
#define TB371FC_KTZ_TLMM_BASE        0x0f000000ULL
#define TB371FC_KTZ_TLMM_SIZE        0x01000000u
#define TB371FC_KTZ_TLMM_SOUTH       0x00500000u
#define TB371FC_KTZ_TLMM_NORTH       0x00900000u
#define TB371FC_KTZ_GPIO_STRIDE      0x00001000u
/* Pin control register: pull [1:0], function [5:2] (0 gpio, then the pingroup's alternatives in order, pinctrl-sm8250.c:31-32,48),
 * drive strength [7:6]. The stock groups use drive-strength 2 (0) and bias-disable (0). */
#define TB371FC_KTZ_PIN_PULL_BITS    0x003u
#define TB371FC_KTZ_PIN_MUX_BITS     0x03cu
#define TB371FC_KTZ_PIN_DRIVE_BITS   0x1c0u
#define TB371FC_KTZ_PIN_FUNC_SHIFT   2u

#define TB371FC_KTZ_SE_SIZE          0x00004000u
#define TB371FC_KTZ_SE_A_BASE        0x00994000ULL /* qupv3_se5_i2c: i2c@994000, tb371fc-stock.dts:21098-21100, symbol :25832; sm8250.dtsi:1627-1629 */
#define TB371FC_KTZ_SE_B_BASE        0x00a8c000ULL /* qupv3_se11_i2c: i2c@a8c000, tb371fc-stock.dts:21410-21412, symbol :25849; sm8250.dtsi:1947-1949 */

/* Both chips answer at 7-bit 0x11: "ktz,ktz8866a" on qupv3_se5_i2c (dtbo-02:9251 target, :9256-9259 node) and "ktz,ktz8866b" on
 * qupv3_se11_i2c (dtbo-02:9268 target, :9273-9276 node). */
#define TB371FC_KTZ_ADDR_A           0x11u
#define TB371FC_KTZ_ADDR_B           0x11u

/* The enable pins the two chips share, already driven high by the boot loader (dtbo-02:9260-9262: 0x36, 0x4d, 0x4e). Stage one
 * never touches them. */
#define TB371FC_KTZ_GPIO_HWEN        54u
#define TB371FC_KTZ_GPIO_ENP         77u
#define TB371FC_KTZ_GPIO_ENN         78u

/* GCC_APCS_CLOCK_BRANCH_ENA_VOTE_1: every wrapper 0 and wrapper 1 branch votes here, and so does PCIe0 (bits 0..5). Change our
 * bits by read-modify-write only and never clear another one: the Wi-Fi (0..5), Bluetooth SE6 (bit 16) and battery SE3 (bit 13)
 * drivers keep theirs in this register (J716fBatteryBoard.h:129-133). */
#define TB371FC_KTZ_GCC_VOTE         0x00052008u
/* gcc_qupv3_wrap0_s5_clk, the SE5 branch: enable_reg 0x52008 BIT(15), halt_reg 0x175fc (gcc-sm8250.c:2183-2188; sm8250.dtsi:1631
 * has i2c5 on GCC_QUPV3_WRAP0_S5_CLK). Wrapper 0 m_ahb BIT(6) (:2505-2510), s_ahb BIT(7) (:2518-2525), core BIT(8)
 * (:2080-2085), core_2x BIT(9) (:2067-2072). */
#define TB371FC_KTZ_GCC_VOTE_WRAP0   ((1u << 6) | (1u << 7) | (1u << 8) | (1u << 9))
#define TB371FC_KTZ_GCC_VOTE_S5      (1u << 15)
#define TB371FC_KTZ_S5_CBCR          0x000175fcu
/* gcc_qupv3_wrap1_s3_clk, the SE11 branch: enable_reg 0x52008 BIT(25), halt_reg 0x1839c (gcc-sm8250.c:2317-2322; sm8250.dtsi:1951
 * has i2c11 on GCC_QUPV3_WRAP1_S3_CLK: wrapper 1 starts at SE8). Wrapper 1 m_ahb BIT(20) (:2533-2538), s_ahb BIT(21)
 * (:2546-2553), core BIT(19) (:2250-2255), core_2x BIT(18) (:2237-2242). */
#define TB371FC_KTZ_GCC_VOTE_WRAP1   ((1u << 18) | (1u << 19) | (1u << 20) | (1u << 21))
#define TB371FC_KTZ_GCC_VOTE_S3      (1u << 25)
#define TB371FC_KTZ_S3_CBCR          0x0001839cu
#define TB371FC_KTZ_GCC_VOTE_ALL \
    (TB371FC_KTZ_GCC_VOTE_WRAP0 | TB371FC_KTZ_GCC_VOTE_S5 | TB371FC_KTZ_GCC_VOTE_WRAP1 | TB371FC_KTZ_GCC_VOTE_S3)

/* Branch control registers to wait on after voting (the halt_reg of each branch above): CLK_OFF clears when the clock runs;
 * HW_CTL marks the s_ahb branches the hardware gates itself. */
#define TB371FC_KTZ_CBCR_CLK_OFF     (1u << 31)
#define TB371FC_KTZ_CBCR_HW_CTL      (1u << 1)
#define TB371FC_KTZ_WRAP0_M_AHB_CBCR 0x00017004u /* gcc_qupv3_wrap_0_m_ahb_clk (gcc-sm8250.c:2505-2506) */
#define TB371FC_KTZ_WRAP0_S_AHB_CBCR 0x00017008u /* gcc_qupv3_wrap_0_s_ahb_clk (:2518-2522, hwcg) */
#define TB371FC_KTZ_WRAP0_CORE_CBCR  0x00023000u /* gcc_qupv3_wrap0_core_clk (:2080-2081) */
#define TB371FC_KTZ_WRAP0_CORE2X_CBCR 0x00023008u /* gcc_qupv3_wrap0_core_2x_clk (:2067-2068) */
#define TB371FC_KTZ_WRAP1_M_AHB_CBCR 0x00018004u /* gcc_qupv3_wrap_1_m_ahb_clk (:2533-2534) */
#define TB371FC_KTZ_WRAP1_S_AHB_CBCR 0x00018008u /* gcc_qupv3_wrap_1_s_ahb_clk (:2546-2550, hwcg) */
#define TB371FC_KTZ_WRAP1_CORE_CBCR  0x00023138u /* gcc_qupv3_wrap1_core_clk (:2250-2251) */
#define TB371FC_KTZ_WRAP1_CORE2X_CBCR 0x00023140u /* gcc_qupv3_wrap1_core_2x_clk (:2237-2238) */

/* Root clock generators (RCG): the command register of each SE's source, and what hangs off it. */
#define TB371FC_KTZ_S5_RCG_CMD       0x00017600u /* gcc_qupv3_wrap0_s5_clk_src cmd_rcgr (gcc-sm8250.c:471-472) */
#define TB371FC_KTZ_S3_RCG_CMD       0x000183a0u /* gcc_qupv3_wrap1_s3_clk_src cmd_rcgr (gcc-sm8250.c:567-568) */
#define TB371FC_KTZ_RCG_CFG_OFF      0x04u
/* Bit 0 of the DFS control register means the boot loader runs this root through dynamic frequency scaling; the rate then comes
 * from the performance levels (perf0 = CXO 19.2 MHz) and the CFG register must be left alone (J716fBatteryBoard.h:141-142 gives
 * 0x173b4 / 0x173bc for the 0x173a0 command register, J716fBattery.cpp se3StartRcg). */
#define TB371FC_KTZ_RCG_DFS_CTRL_OFF 0x14u
#define TB371FC_KTZ_RCG_PERF0_OFF    0x1cu
#define TB371FC_KTZ_RCG_UPDATE       (1u << 0)   /* as Tb371fcSmartPABoard.h:34-37 and J716fBatteryBoard.h:143-146 program it */
#define TB371FC_KTZ_RCG_ROOT_EN      (1u << 1)
#define TB371FC_KTZ_RCG_ROOT_OFF     (1u << 31)
#define TB371FC_KTZ_RCG_CFG_CXO19M   0x00100001u

/* The serial engines' 100 kHz timing at a 19.2 MHz source (i2c-qcom-geni.c {7, 10, 12, 26}; Tb371fcSmartPABoard.h:63-68). */
#define TB371FC_KTZ_SE_CLK_SEL       0x07cu
#define TB371FC_KTZ_SE_CLK_DIV       7u
#define TB371FC_KTZ_SE_T_HIGH        10u
#define TB371FC_KTZ_SE_T_LOW         12u
#define TB371FC_KTZ_SE_T_CYCLE       26u

/* A transfer that has not finished this long after it began is cancelled, then aborted. */
#define TB371FC_KTZ_XFER_TIMEOUT_US  20000u

/* SE_GENI_STATUS (0x40, mainline include/linux/soc/qcom/geni-se.h) and the command-active bits the bring-up clears when a boot
 * loader left a command running (the same mask J716fBattery se3StopActive uses, J716fBatteryBoard.h:152). */
#define TB371FC_KTZ_SE_GENI_STATUS   0x040u
#define TB371FC_KTZ_SE_CMD_ACTIVE    0x1001u

typedef struct {
    uint64_t se_base;
    uint32_t tile;        /* TLMM tile of the two I2C pins */
    uint32_t rcg_cmd;     /* GCC: the SE source's command register */
    uint32_t cbcr;        /* GCC: the SE's own branch */
    uint8_t addr;         /* 7-bit I2C address of the chip on this engine */
    uint8_t gpio[2];      /* its two I2C pins, in the order the stock pin group lists them (both get the same setting) */
    uint8_t func;         /* TLMM function number of the QUP on these pins */
} Tb371fcKtzBus;

/* qupv3_se5_i2c_active: gpio12/gpio13, function qup5, NORTH tile (tb371fc-stock.dts:13969-13981; pinctrl-sm8250.c:1143-1144;
 * sm8250.dtsi:5341-5346). qupv3_se11_i2c_active: gpio60/gpio61, function qup11, SOUTH tile (tb371fc-stock.dts:14445-14457;
 * pinctrl-sm8250.c:1191-1192; sm8250.dtsi:5383-5388). qup5 and qup11 are the first alternative of their pins, function 1. */
static const Tb371fcKtzBus kTb371fcKtzBus[KtzChipCount] = {
    {TB371FC_KTZ_SE_A_BASE, TB371FC_KTZ_TLMM_NORTH, TB371FC_KTZ_S5_RCG_CMD, TB371FC_KTZ_S5_CBCR, TB371FC_KTZ_ADDR_A, {12u, 13u}, 1u},
    {TB371FC_KTZ_SE_B_BASE, TB371FC_KTZ_TLMM_SOUTH, TB371FC_KTZ_S3_RCG_CMD, TB371FC_KTZ_S3_CBCR, TB371FC_KTZ_ADDR_B, {60u, 61u}, 1u},
};

/* The wrapper branches whose halt_reg is waited on after the vote, for each bus: wrapper 0's four, then SE5's own; wrapper 1's
 * four, then SE11's. Index 4 (the SE's own branch) is only checked after startRcg started the root: its CLK_OFF follows the
 * root as much as the vote, so an earlier wait could never pass when the boot loader left the root off. */
static const uint32_t kTb371fcKtzCbcr[KtzChipCount][5] = {
    {TB371FC_KTZ_WRAP0_M_AHB_CBCR, TB371FC_KTZ_WRAP0_S_AHB_CBCR, TB371FC_KTZ_WRAP0_CORE_CBCR, TB371FC_KTZ_WRAP0_CORE2X_CBCR,
     TB371FC_KTZ_S5_CBCR},
    {TB371FC_KTZ_WRAP1_M_AHB_CBCR, TB371FC_KTZ_WRAP1_S_AHB_CBCR, TB371FC_KTZ_WRAP1_CORE_CBCR, TB371FC_KTZ_WRAP1_CORE2X_CBCR,
     TB371FC_KTZ_S3_CBCR},
};

static inline uint32_t tb371fc_ktz_pin_ctl(unsigned bus, unsigned pin)
{
    return kTb371fcKtzBus[bus].tile + (uint32_t)kTb371fcKtzBus[bus].gpio[pin] * TB371FC_KTZ_GPIO_STRIDE;
}

/* Muxes one I2C pin to its QUP function: the function field, 2 mA and no pull as the stock groups do, every other field kept. */
static inline uint32_t tb371fc_ktz_pin_mux(uint32_t ctl, unsigned bus)
{
    return (ctl & ~(TB371FC_KTZ_PIN_PULL_BITS | TB371FC_KTZ_PIN_MUX_BITS | TB371FC_KTZ_PIN_DRIVE_BITS)) |
           ((uint32_t)kTb371fcKtzBus[bus].func << TB371FC_KTZ_PIN_FUNC_SHIFT);
}

#ifdef __cplusplus
}
#endif

#endif /* TB371FC_KTZ8866_BOARD_H */
