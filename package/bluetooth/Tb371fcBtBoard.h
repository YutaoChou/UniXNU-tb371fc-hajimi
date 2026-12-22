/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Hardware constants, SM8250 QUP0 SE6 clock planning, and QCA6390 Bluetooth helpers
 * for Lenovo Xiaoxin Pad Pro 12.7 (2023, TB371FC / SM8250-AC).
 *
 * Every register address, stream ID, IRQ, GPIO, and rail is verified directly against
 * TB371FC stock DTB/DTBO (qupv3_se6_4uart@998000, bt_qca6390), mainline gcc-sm8250.c,
 * pinctrl-sm8250.c, hci_qca.c, and live tablet cmd-db.
 * Pure C header with zero IOKit dependencies so it can be host-tested under ASan/UBSan. */
#ifndef TB371FC_BT_BOARD_H
#define TB371FC_BT_BOARD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SM8250 QUPv3 wrapper 0 SE6 (qupv3_se6_4uart, dtbo2 fragment@63). */
#define TB371_BT_QUP0_WRAP_BASE     0x009c0000ULL
#define TB371_BT_QUP0_WRAP_SIZE     0x00002000ULL
#define TB371_BT_UART_BASE          0x00998000ULL
#define TB371_BT_UART_SIZE          0x00004000ULL
#define TB371_BT_SMMU_BASE          0x15000000ULL
#define TB371_BT_SMMU_SIZE          0x000d0000ULL
#define TB371_BT_SMMU_SID           0x05a3u  /* iommus = <&apps_smmu 0x5a3 0x0> */

/* GIC INTIDs = 32 + SPI (base.dts). */
#define TB371_BT_UART_SPI           607u     /* 0x25f */
#define TB371_BT_UART_INTID         (32u + TB371_BT_UART_SPI) /* 639 */
#define TB371_BT_TLMM_SPI           208u     /* 0xd0: pinctrl@f000000 summary IRQ */
#define TB371_BT_TLMM_INTID         (32u + TB371_BT_TLMM_SPI) /* 240 */

/* QUPv3 HW version threshold for halved UART oversampling (qcom_geni_serial.c). */
#define TB371_BT_QUP_VER_2_5        0x20050000u

/* QCA6390 UART speeds (Linux hci_qca.c: QCA6390 init 115200, oper 3000000). */
#define TB371_BT_INIT_BAUD          115200u
#define TB371_BT_OPER_BAUD          3000000u

/* TLMM (0x0F000000): all TB371FC QCA6390 BT pins live in NORTH tile (+0x900000). */
#define TB371_BT_TLMM_BASE          0x0f000000ULL
#define TB371_BT_TLMM_NORTH_OFF     0x00900000u
#define TB371_BT_TLMM_NORTH_BASE    (TB371_BT_TLMM_BASE + TB371_BT_TLMM_NORTH_OFF)
#define TB371_BT_TLMM_NORTH_SIZE    0x00080000ULL /* covers GPIO 0..127 (0x00000..0x7ffff) */
#define TB371_BT_GPIO_STRIDE        0x00001000u

#define TB371_BT_GPIO_CTS           16u      /* qup6 func 1 */
#define TB371_BT_GPIO_RTS           17u      /* qup6 func 1 */
#define TB371_BT_GPIO_TX            18u      /* qup6 func 1 */
#define TB371_BT_GPIO_RX            19u      /* qup6 func 1 / IBS RX wake IRQ */
#define TB371_BT_GPIO_BT_EN         21u      /* qca,bt-reset-gpio = 0x15 */
#define TB371_BT_GPIO_SW_CTRL       124u     /* qca,bt-sw-ctrl-gpio = 0x7c */
#define TB371_BT_FUNC_QUP6          1u

/* TLMM CFG bits: pull[1:0] (0=none,1=down,3=up), func[5:2], drive[8:6] (mA/2 - 1), oe[9]. */
#define TB371_BT_PIN_PULL_NONE      0u
#define TB371_BT_PIN_PULL_DOWN      1u
#define TB371_BT_PIN_PULL_UP        3u
#define TB371_BT_PIN_FUNC(f)        (((uint32_t)(f) & 0xfu) << 2)
#define TB371_BT_PIN_DRIVE_16MA     (7u << 6)
#define TB371_BT_PIN_OE             (1u << 9)
#define TB371_BT_BT_EN_CFG          (TB371_BT_PIN_DRIVE_16MA | TB371_BT_PIN_OE)

/* SM8250 GCC (0x00100000): QUPv3 wrapper 0 + SE6 UART clocks (gcc-sm8250.c).
 *
 * CRITICAL: GCC_APCS_CLOCK_BRANCH_ENA_VOTE_1 (0x52008) is SHARED with PCIe0 Wi-Fi
 * (bits 0..5 = 0x3f). Always update atomically/safely preserving bits 0..5! */
#define TB371_BT_GCC_BASE           0x00100000ULL
#define TB371_BT_GCC_SIZE           0x00060000ULL
#define TB371_BT_GCC_GPLL0_MODE     0x00000u
#define TB371_BT_GCC_GPLL0_VOTE     0x52018u
#define TB371_BT_GCC_GPLL0_BIT      (1u << 0)
#define TB371_BT_GCC_VOTE           0x52008u
#define TB371_BT_GCC_PCIE0_MASK     0x0000003fu /* bits 0..5 owned by PCIe0 Wi-Fi */
#define TB371_BT_GCC_VOTE_M_AHB     (1u << 6)
#define TB371_BT_GCC_VOTE_S_AHB     (1u << 7)
#define TB371_BT_GCC_VOTE_CORE      (1u << 8)
#define TB371_BT_GCC_VOTE_CORE_2X   (1u << 9)
#define TB371_BT_GCC_VOTE_S6        (1u << 16)
#define TB371_BT_GCC_VOTE_WRAP0     (TB371_BT_GCC_VOTE_M_AHB | TB371_BT_GCC_VOTE_S_AHB | \
                                     TB371_BT_GCC_VOTE_CORE  | TB371_BT_GCC_VOTE_CORE_2X)
#define TB371_BT_GCC_VOTE_ALL       (TB371_BT_GCC_VOTE_WRAP0 | TB371_BT_GCC_VOTE_S6)

#define TB371_BT_CBCR_M_AHB         0x17004u
#define TB371_BT_CBCR_S_AHB         0x17008u /* HW_CTL bit 1 may be set */
#define TB371_BT_CBCR_CORE          0x23000u
#define TB371_BT_CBCR_CORE_2X       0x23008u
#define TB371_BT_CBCR_S6            0x1772cu
#define TB371_BT_CBCR_CLK_OFF       (1u << 31)
#define TB371_BT_CBCR_HW_CTL        (1u << 1)

/* gcc_qupv3_wrap0_s6_clk_src (mnd_width=16, hid_width=5).
 * Parent map: 0 = BI_TCXO (19.2 MHz), 1 = GPLL0_OUT_MAIN (600 MHz), 6 = GPLL0_OUT_EVEN (300 MHz). */
#define TB371_BT_RCG_S6_CMD         0x17730u
#define TB371_BT_RCG_S6_CFG         0x17734u
#define TB371_BT_RCG_S6_M           0x17738u
#define TB371_BT_RCG_S6_N           0x1773cu
#define TB371_BT_RCG_S6_D           0x17740u
#define TB371_BT_RCG_S6_DFS_CTRL    0x17744u
#define TB371_BT_RCG_CMD_UPDATE     (1u << 0)
#define TB371_BT_RCG_CMD_ROOT_OFF   (1u << 31)

#define TB371_BT_RCG_SRC_CXO        0u
#define TB371_BT_RCG_SRC_GPLL0_MAIN 1u
#define TB371_BT_RCG_SRC_GPLL0_EVEN 6u
#define TB371_BT_RCG_MODE_BYPASS    0u
#define TB371_BT_RCG_MODE_DUAL_EDGE 2u

typedef struct {
    uint32_t target_hz;
    uint32_t cfg_rcgr;
    uint32_t m_reg;
    uint32_t n_reg;
    uint32_t d_reg;
    uint8_t use_mnd;
} Tb371BtRcgPlan;

static inline uint32_t tb371_bt_tlmm_north_off(unsigned gpio)
{
    if (gpio >= 128u) return UINT32_MAX;
    return gpio * TB371_BT_GPIO_STRIDE;
}

static inline unsigned tb371_bt_uart_oversampling(uint32_t qup_hw_ver)
{
    return (qup_hw_ver >= TB371_BT_QUP_VER_2_5) ? 16u : 32u;
}

/* Safe bit update helper for shared GCC vote register 0x52008: never modifies PCIe0 bits 0..5. */
static inline uint32_t tb371_bt_vote_next(uint32_t current, uint32_t bt_bits, int enable)
{
    const uint32_t safe = bt_bits & ~TB371_BT_GCC_PCIE0_MASK;
    return enable ? (current | safe) : (current & ~safe);
}

/* Compute exact SM8250 gcc_qupv3_wrap0_s6_clk_src RCG2 registers from GPLL0_OUT_MAIN (600 MHz).
 * Using GPLL0_OUT_MAIN avoids any dependency on GPLL0_OUT_EVEN while achieving 0% baud error. */
static inline int tb371_bt_rcg_plan(uint32_t baud, unsigned sampling, Tb371BtRcgPlan *out)
{
    if (!out || (sampling != 16u && sampling != 32u)) return -22;
    uint32_t hid = 0u, m = 0u, n = 0u, target_hz = 0u;
    uint8_t use_mnd = 0u;

    if (baud == 115200u) {
        /* 600 MHz / 2 * (384 / 15625) = 7,372,800 Hz (div=4 @ 16x, div=2 @ 32x). */
        target_hz = 7372800u;
        hid = 3u; /* 2*2 - 1 */
        m = 384u;
        n = 15625u;
        use_mnd = 1u;
    } else if (baud == 3000000u && sampling == 16u) {
        /* 600 MHz / 12.5 = 48,000,000 Hz exact (no MND fractional jitter, div=1 @ 16x). */
        target_hz = 48000000u;
        hid = 24u; /* 2*12.5 - 1 */
        use_mnd = 0u;
    } else if (baud == 3000000u && sampling == 32u) {
        /* 600 MHz / 2 * (8 / 25) = 96,000,000 Hz exact (div=1 @ 32x). */
        target_hz = 96000000u;
        hid = 3u;
        m = 8u;
        n = 25u;
        use_mnd = 1u;
    } else if (baud == 3200000u && sampling == 16u) {
        /* 600 MHz / 2 * (64 / 375) = 51,200,000 Hz exact (div=1 @ 16x). */
        target_hz = 51200000u;
        hid = 3u;
        m = 64u;
        n = 375u;
        use_mnd = 1u;
    } else if (baud == 4000000u && sampling == 16u) {
        /* 600 MHz / 2 * (16 / 75) = 64,000,000 Hz exact (div=1 @ 16x). */
        target_hz = 64000000u;
        hid = 3u;
        m = 16u;
        n = 75u;
        use_mnd = 1u;
    } else {
        return -22;
    }

    out->target_hz = target_hz;
    out->use_mnd = use_mnd;
    out->cfg_rcgr = (hid & 0x1fu) |
                    ((TB371_BT_RCG_SRC_GPLL0_MAIN & 0x7u) << 8) |
                    (((use_mnd ? TB371_BT_RCG_MODE_DUAL_EDGE : TB371_BT_RCG_MODE_BYPASS) & 0x3u) << 12);
    if (use_mnd) {
        out->m_reg = m & 0xffffu;
        out->n_reg = (~(n - m)) & 0xffffu;
        out->d_reg = (~n) & 0xffffu;
    } else {
        out->m_reg = 0u;
        out->n_reg = 0u;
        out->d_reg = 0u;
    }
    return 0;
}

/* Decode actual RCG output frequency (Hz) from CFG/M/N registers (matches Tb371fcTouchProbe). */
static inline uint64_t tb371_bt_rcg_rate(uint32_t cfg, uint32_t m, uint32_t n_reg)
{
    const unsigned source = (cfg >> 8) & 7u;
    const unsigned hid = cfg & 31u;
    const unsigned mode = (cfg >> 12) & 3u;
    uint64_t hz = source == TB371_BT_RCG_SRC_CXO        ? 19200000ULL
                : source == TB371_BT_RCG_SRC_GPLL0_MAIN ? 600000000ULL
                : source == TB371_BT_RCG_SRC_GPLL0_EVEN ? 300000000ULL
                                                        : 0ULL;
    if (!hz) return 0ULL;
    if (hid) hz = (hz * 2ULL) / (uint64_t)(hid + 1u);
    if (mode) {
        const uint64_t mv = m & 0xffffu;
        const uint64_t nv = ((~n_reg) & 0xffffu) + mv;
        if (!nv) return 0ULL;
        hz = (hz * mv) / nv;
    }
    return hz;
}

/* Map Linux btqca firmware request ("qca/htbtfw20.tlv") to bluetooth_a FAT path ("image/htbtfw20.tlv").
 * Rejects path traversal, subdirectories, empty names, or non-printable ASCII. */
static inline int tb371_bt_fw_map_path(const char *qca_name, char *out, size_t cap)
{
    if (!qca_name || !out || cap < 8u) return -22;
    const char *base = qca_name;
    if (base[0] == 'q' && base[1] == 'c' && base[2] == 'a' && base[3] == '/') base += 4;
    if (!base[0]) return -22;

    size_t len = 0u;
    while (base[len]) {
        const unsigned char c = (unsigned char)base[len];
        if (c == '/' || c == '\\' || c < 0x21u || c > 0x7eu) return -22;
        if (c == '.' && base[len + 1u] == '.') return -22;
        ++len;
        if (len > 48u) return -36;
    }
    /* "image/" (6) + len + NUL */
    if (6u + len + 1u > cap) return -36;
    out[0] = 'i'; out[1] = 'm'; out[2] = 'a'; out[3] = 'g'; out[4] = 'e'; out[5] = '/';
    for (size_t i = 0; i < len; ++i) out[6u + i] = base[i];
    out[6u + len] = '\0';
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* TB371FC_BT_BOARD_H */
