/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Lenovo Xiaoxin Pad Pro 12.7 (2023, TB371FC / spinel, SM8250-AC) PCIe0 + QCA6390 board constants
 * and pure-C helpers (host-tested under ASan/UBSan by Tb371fcPcieBoardTest.c).
 *
 * Verified directly against TB371FC stock DTB (base.dts + dtbo_2.dts) and mainline Linux v6.12:
 *   - drivers/clk/qcom/gcc-sm8250.c
 *   - drivers/pinctrl/qcom/pinctrl-sm8250.c
 *   - drivers/pci/controller/dwc/pcie-qcom.c (cfg_1_9_0 / ops_1_9_0)
 *   - drivers/pci/controller/dwc/pcie-designware.h
 *   - drivers/phy/qualcomm/phy-qcom-qmp-pcie.c (sm8250_qmp_gen3x1_pciephy_cfg)
 *   - drivers/power/sequencing/pwrseq-qcom-wcn.c (qca6390)
 *   - drivers/bus/mhi/common.h & drivers/net/wireless/ath/ath11k/pci.c
 */
#ifndef TB371FC_PCIE_BOARD_H
#define TB371FC_PCIE_BOARD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RPMh AOP command database & APPS RSC drv-2 (base.dts: rsc@18200000, drv-id=2, tcs-offset=0xd00) */
#define TB_WIFI_CMD_DB_BASE            0x80860000ULL
#define TB_WIFI_CMD_DB_SIZE            0x00020000ULL
#define TB_WIFI_RSC_DRV_BASE           0x18220000ULL
#define TB_WIFI_RSC_DRV_SIZE           0x00010000ULL
#define TB_WIFI_RSC_TCS_OFFSET         0x0d00u

/* PMIC5 VRM offsets & mode values (qcom-rpmh-regulator.c) */
#define TB_VRM_REG_VOLTAGE             0x0u
#define TB_VRM_REG_ENABLE              0x4u
#define TB_VRM_REG_MODE                0x8u
#define TB_PMIC5_MODE_HPM              7u

/* APPS SMMU (base.dts: apps-smmu@15000000, pcie0 iommu-map 0x0->0x1c00, 0x100->0x1c01) */
#define TB_WIFI_SMMU_BASE              0x15000000ULL
#define TB_WIFI_SMMU_SIZE              0x00100000ULL
#define TB_PCIE0_SMMU_SID_BASE         0x1c00u
#define TB_PCIE0_SMMU_SID_RC           0x1c00u
#define TB_PCIE0_SMMU_SID_EP           0x1c01u
#define TB_PCIE0_BDF_RC                0x0000u
#define TB_PCIE0_BDF_EP                0x0100u

/* TLMM NORTH tile (pinctrl-sm8250.c: GPIOs 20, 21, 79, 80, 81, 124 are all NORTH = +0x900000) */
#define TB_WIFI_TLMM_NORTH_BASE        0x0f900000ULL
#define TB_WIFI_TLMM_GPIO_STRIDE       0x1000u
#define TB_WIFI_TLMM_CFG_OFF           0x0u
#define TB_WIFI_TLMM_IN_OUT_OFF        0x4u
#define TB_WIFI_GPIO_WLAN_EN           20u   /* base.dts: cnss wlan-en-gpio (active high) */
#define TB_WIFI_GPIO_BT_EN             21u   /* base.dts: qcom,bt-en-gpio */
#define TB_WIFI_GPIO_PERST_N           79u   /* base.dts: pcie0 perst-gpio (active low) */
#define TB_WIFI_GPIO_CLKREQ_N          80u   /* base.dts: pcie0 clkreq (func 1 = pci_e0) */
#define TB_WIFI_GPIO_WAKE_N            81u   /* base.dts: pcie0 wake-gpio (input pull-up) */
#define TB_WIFI_GPIO_SW_CTRL           124u  /* base.dts: qcom,sw-ctrl-gpio */

/* SM8250 GCC (0x00100000): PCIe0 GDSC, resets, RCGs, CBCRs, votes */
#define TB_WIFI_GCC_BASE               0x00100000ULL
#define TB_GCC_GPLL0_MODE              0x00000u
#define TB_GCC_VOTE_REG                0x52008u
#define TB_GCC_GPLL0_VOTE              0x52018u

#define TB_GCC_PCIE_0_BCR              0x6b000u
#define TB_GCC_PCIE_0_GDSCR            0x6b004u
#define TB_GCC_PCIE_0_SLV_Q2A_CBCR     0x6b010u /* vote 0x52008 BIT(5) */
#define TB_GCC_PCIE_0_SLV_AXI_CBCR     0x6b014u /* vote 0x52008 BIT(0) */
#define TB_GCC_PCIE_0_MSTR_AXI_CBCR    0x6b01cu /* vote 0x52008 BIT(1) */
#define TB_GCC_PCIE_0_CFG_AHB_CBCR     0x6b024u /* vote 0x52008 BIT(2) */
#define TB_GCC_PCIE_0_AUX_CBCR         0x6b028u /* vote 0x52008 BIT(3) */
#define TB_GCC_PCIE_0_PIPE_CBCR        0x6b02cu /* vote 0x52008 BIT(4), HALT_SKIP */
#define TB_GCC_PCIE_0_AUX_CMD_RCGR     0x6b038u
#define TB_GCC_PCIE_0_AUX_CFG_RCGR     0x6b03cu
#define TB_GCC_PCIE_0_AUX_M            0x6b040u
#define TB_GCC_PCIE_0_AUX_N            0x6b044u
#define TB_GCC_PCIE_0_AUX_D            0x6b048u

#define TB_GCC_PCIE_0_LINK_DOWN_BCR    0x6c014u
#define TB_GCC_PCIE_0_PHY_BCR          0x6c01cu
#define TB_GCC_PCIE_0_NOCSR_COM_BCR    0x6c020u
#define TB_GCC_PCIE_0_PHY_NOCSR_BCR    0x6c028u

#define TB_GCC_PCIE_PHY_BCR            0x6f000u
#define TB_GCC_PCIE_PHY_AUX_CBCR       0x6f004u
#define TB_GCC_PCIE_PHY_REFGEN_CMD     0x6f014u
#define TB_GCC_PCIE_PHY_REFGEN_CFG     0x6f018u
#define TB_GCC_PCIE0_PHY_REFGEN_CBCR   0x6f02cu

#define TB_GCC_PCIE_WIFI_CLKREF_EN     0x8c004u
#define TB_GCC_DDRSS_PCIE_SF_TBU_CBCR  0x8d058u
#define TB_GCC_AGGRE_NOC_PCIE_TBU_CBCR 0x9000cu

#define TB_GCC_VOTE_PCIE0_SLV_AXI      (1u << 0)
#define TB_GCC_VOTE_PCIE0_MSTR_AXI     (1u << 1)
#define TB_GCC_VOTE_PCIE0_CFG_AHB      (1u << 2)
#define TB_GCC_VOTE_PCIE0_AUX          (1u << 3)
#define TB_GCC_VOTE_PCIE0_PIPE         (1u << 4)
#define TB_GCC_VOTE_PCIE0_SLV_Q2A      (1u << 5)
#define TB_GCC_VOTE_PCIE0_PRE_PHY \
    (TB_GCC_VOTE_PCIE0_SLV_AXI | TB_GCC_VOTE_PCIE0_MSTR_AXI | \
     TB_GCC_VOTE_PCIE0_CFG_AHB | TB_GCC_VOTE_PCIE0_AUX | TB_GCC_VOTE_PCIE0_SLV_Q2A)

#define TB_GCC_CBCR_ENABLE             (1u << 0)
#define TB_GCC_CBCR_HW_CTL             (1u << 1)
#define TB_GCC_CBCR_CLK_OFF            (1u << 31)
#define TB_GCC_GDSCR_SW_COLLAPSE       (1u << 0)
#define TB_GCC_GDSCR_PWR_ON            (1u << 31)
#define TB_GCC_RCG_CMD_UPDATE          (1u << 0)

/* PCIe0 MMIO windows (base.dts & sm8250.dtsi) */
#define TB_PCIE0_PARF_BASE             0x01c00000ULL
#define TB_PCIE0_PARF_SIZE             0x00003000ULL
#define TB_PCIE0_PHY_BASE              0x01c06000ULL
#define TB_PCIE0_PHY_SIZE              0x00001000ULL
#define TB_PCIE0_DBI_BASE              0x60000000ULL
#define TB_PCIE0_DBI_SIZE              0x00001000ULL
#define TB_PCIE0_ELBI_OFF              0x00000f20u
#define TB_PCIE0_ATU_BASE              0x60001000ULL
#define TB_PCIE0_ATU_SIZE              0x00001000ULL
#define TB_PCIE0_CFG_BASE              0x60100000ULL
#define TB_PCIE0_CFG_SIZE              0x00100000ULL
#define TB_PCIE0_MEM_BASE              0x60300000ULL
#define TB_PCIE0_MEM_SIZE              0x03d00000ULL
#define TB_PCIE0_EP_BAR0_ADDR          0x60400000ULL

/* PARF register offsets (pcie-qcom.c v2.7.0 / v1.9.0) */
#define TB_PARF_SYS_CTRL               0x0000u
#define TB_PARF_PM_CTRL                0x0020u
#define TB_PARF_PHY_CTRL               0x0040u
#define TB_PARF_MHI_CLOCK_RESET_CTRL   0x0174u
#define TB_PARF_AXI_MSTR_WR_ADDR_HALT2 0x01a8u
#define TB_PARF_LTSSM                  0x01b0u
#define TB_PARF_INT_ALL_STATUS         0x0224u
#define TB_PARF_DBI_BASE_ADDR_V2       0x0350u
#define TB_PARF_DBI_BASE_ADDR_V2_HI    0x0354u
#define TB_PARF_SLV_ADDR_SPACE_SZ_V2   0x0358u
#define TB_PARF_SLV_ADDR_SPACE_SZ_V2HI 0x035cu
#define TB_PARF_ATU_BASE_ADDR          0x0634u
#define TB_PARF_ATU_BASE_ADDR_HI       0x0638u
#define TB_PARF_DEVICE_TYPE            0x1000u
#define TB_PARF_BDF_TO_SID_TABLE_N     0x2000u
#define TB_PARF_BDF_TO_SID_CFG         0x2c00u

#define TB_PARF_SYS_CTRL_MAC_PWRDN_MUX (1u << 29)
#define TB_PARF_PM_CTRL_REQ_NOT_L1     (1u << 5)
#define TB_PARF_PHY_CTRL_PWR_DOWN      (1u << 0)
#define TB_PARF_MHI_BYPASS             (1u << 4)
#define TB_PARF_WR_ADDR_HALT_EN        (1u << 31)
#define TB_PARF_LTSSM_EN               (1u << 8)
#define TB_PARF_DEVICE_TYPE_RC         0x4u
#define TB_PARF_SLV_ADDR_SPACE_HI_VAL  0x80000000u
#define TB_PARF_BDF_TO_SID_BYPASS      (1u << 0)

/* QMP PCIe PHY v4 status register (base.dts: phy-status-offset=0x814, bit 6) */
#define TB_QMP_PCS_SW_RESET            0x0800u
#define TB_QMP_PCS_STATUS1             0x0814u
#define TB_QMP_PCS_STATUS1_PHYSTATUS   (1u << 6)
#define TB_QMP_PCS_PWRDN_CTRL          0x0840u
#define TB_QMP_PCS_START_CTRL          0x0844u

/* DWC PCIe DBI & Port Logic offsets (pcie-designware.h) */
#define TB_PCI_VENDOR_DEVICE_ID        0x000u
#define TB_PCI_COMMAND                 0x004u
#define TB_PCI_CLASS_REVISION          0x008u
#define TB_PCI_BAR0                    0x010u
#define TB_PCI_BAR1                    0x014u
#define TB_PCI_PRIMARY_BUS             0x018u
#define TB_PCI_MEMORY_BASE             0x020u
#define TB_PCI_PREF_MEMORY_BASE        0x024u
#define TB_PCI_CAP_PTR                 0x034u
#define TB_PCI_INTERRUPT_LINE          0x03cu
#define TB_PCI_CAP_ID_EXP              0x10u
#define TB_PCI_EXP_LNKCAP              0x0cu
#define TB_PCI_EXP_LNKCTL              0x10u
#define TB_PCI_EXP_LNKSTA              0x12u
#define TB_PCI_EXP_SLTCAP              0x14u
#define TB_PCI_EXP_LNKSTA_DLLLA        (1u << 13)
#define TB_PCI_EXP_SLTCAP_HPC          (1u << 6)
#define TB_PCI_EXP_LNKCAP_ASPM_L0S     (1u << 10)
#define TB_PCI_CMD_IO                  (1u << 0)
#define TB_PCI_CMD_MEMORY              (1u << 1)
#define TB_PCI_CMD_MASTER              (1u << 2)
#define TB_PCI_CMD_SERR                (1u << 8)

#define TB_DWC_PORT_LINK_CTRL          0x710u
#define TB_DWC_PORT_LINK_DLL_EN        (1u << 5)
#define TB_DWC_PORT_LINK_FAST_MODE     (1u << 7)
#define TB_DWC_PORT_LINK_MODE_MASK     (0x3fu << 16)
#define TB_DWC_PORT_LINK_MODE_1_LANE   (0x01u << 16)
#define TB_DWC_PORT_DEBUG0             0x728u
#define TB_DWC_PORT_DEBUG1             0x72cu
#define TB_DWC_PORT_DEBUG1_LINK_UP     (1u << 4)
#define TB_DWC_PORT_DEBUG1_TRAINING    (1u << 29)
#define TB_DWC_LINK_WIDTH_SPEED_CTRL   0x80cu
#define TB_DWC_PORT_LOGIC_SPEED_CHANGE (1u << 17)
#define TB_DWC_PORT_LOGIC_WIDTH_MASK   (0x1fu << 8)
#define TB_DWC_PORT_LOGIC_WIDTH_1_LANE (0x01u << 8)
#define TB_DWC_MISC_CONTROL_1          0x8bcu
#define TB_DWC_DBI_RO_WR_EN            (1u << 0)
#define TB_DWC_VERSION_NUMBER          0x8f8u
#define TB_DWC_ATU_VIEWPORT            0x900u

/* DWC iATU unrolled region offsets (v4.80a+, base 0x60001000) */
#define TB_ATU_REGION_CTRL1            0x000u
#define TB_ATU_REGION_CTRL2            0x004u
#define TB_ATU_LOWER_BASE              0x008u
#define TB_ATU_UPPER_BASE              0x00cu
#define TB_ATU_LIMIT                   0x010u
#define TB_ATU_LOWER_TARGET            0x014u
#define TB_ATU_UPPER_TARGET            0x018u
#define TB_ATU_UPPER_LIMIT             0x020u
#define TB_ATU_TYPE_MEM                0x0u
#define TB_ATU_TYPE_CFG0               0x4u
#define TB_ATU_ENABLE                  (1u << 31)

/* Qualcomm QCA6390 / WCN6855 PCI IDs & BAR0 MHI/BHI offsets */
#define TB_QCOM_PCI_VENDOR_ID          0x17cbu
#define TB_QCA6390_PCI_DEVICE_ID       0x1101u
#define TB_WCN6855_PCI_DEVICE_ID       0x1103u
#define TB_MHI_REGLEN                  0x000u
#define TB_MHI_VER                     0x008u
#define TB_MHI_CFG                     0x010u
#define TB_MHI_CHDBOFF                 0x018u
#define TB_MHI_ERDBOFF                 0x020u
#define TB_MHI_BHIOFF                  0x028u
#define TB_MHI_BHIEOFF                 0x02cu
#define TB_MHI_CTRL                    0x038u
#define TB_MHI_STATUS                  0x048u
#define TB_TCSR_SOC_HW_VERSION         0x224u
#define TB_BHI_VERSION_MINOR           0x000u
#define TB_BHI_VERSION_MAJOR           0x004u
#define TB_BHI_EXECENV                 0x028u
#define TB_BHI_STATUS                  0x02cu
#define TB_BHI_ERRCODE                 0x030u
#define TB_BHI_SERIALNU                0x040u

typedef struct {
    uint16_t offset;
    uint8_t value;
    uint8_t delay_us;
} Tb371fcPhyRegWrite;

/* Exact 99-entry QMP Gen3x1 PHY sequence from TB371FC stock base.dts (qcom,phy-sequence).
 * Entries [0..96] program SerDes/TX/RX/PCS/PCS_MISC; entries [97..98] clear SW_RESET (0x800=0)
 * and assert SERDES_START|PCS_START (0x844=3) after gcc_pcie_0_pipe_clk is enabled. */
#define TB_PCIE0_PHY_SEQ_PRE_PIPE_COUNT 97u
#define TB_PCIE0_PHY_SEQ_TOTAL_COUNT    99u

static const Tb371fcPhyRegWrite kTb371fcPcie0PhySeq[TB_PCIE0_PHY_SEQ_TOTAL_COUNT] = {
    { 0x840u, 0x03u, 0u }, { 0x094u, 0x08u, 0u }, { 0x154u, 0x34u, 0u },
    { 0x16cu, 0x08u, 0u }, { 0x058u, 0x0fu, 0u }, { 0x0a4u, 0x42u, 0u },
    { 0x110u, 0x24u, 0u }, { 0x11cu, 0x03u, 0u }, { 0x118u, 0xb4u, 0u },
    { 0x10cu, 0x02u, 0u }, { 0x1bcu, 0x11u, 0u }, { 0x0bcu, 0x82u, 0u },
    { 0x0d4u, 0x03u, 0u }, { 0x0d0u, 0x55u, 0u }, { 0x0ccu, 0x55u, 0u },
    { 0x0b0u, 0x1au, 0u }, { 0x0acu, 0x0au, 0u }, { 0x0c4u, 0x68u, 0u },
    { 0x0e0u, 0x02u, 0u }, { 0x0dcu, 0xaau, 0u }, { 0x0d8u, 0xabu, 0u },
    { 0x0b8u, 0x34u, 0u }, { 0x0b4u, 0x14u, 0u }, { 0x158u, 0x01u, 0u },
    { 0x074u, 0x06u, 0u }, { 0x07cu, 0x16u, 0u }, { 0x084u, 0x36u, 0u },
    { 0x078u, 0x06u, 0u }, { 0x080u, 0x16u, 0u }, { 0x088u, 0x36u, 0u },
    { 0x1b0u, 0x1eu, 0u }, { 0x1acu, 0xcau, 0u }, { 0x1b8u, 0x18u, 0u },
    { 0x1b4u, 0xa2u, 0u }, { 0x050u, 0x07u, 0u }, { 0x010u, 0x01u, 0u },
    { 0x01cu, 0x31u, 0u }, { 0x020u, 0x01u, 0u }, { 0x024u, 0xdeu, 0u },
    { 0x028u, 0x07u, 0u }, { 0x030u, 0x4cu, 0u }, { 0x034u, 0x06u, 0u },
    { 0x29cu, 0x12u, 0u }, { 0x284u, 0x35u, 0u }, { 0x23cu, 0x11u, 0u },
    { 0x51cu, 0x03u, 0u }, { 0x518u, 0x1cu, 0u }, { 0x524u, 0x1eu, 0u },
    { 0x4e8u, 0x00u, 0u }, { 0x4ecu, 0x0eu, 0u }, { 0x4f0u, 0x4au, 0u },
    { 0x4f4u, 0x0fu, 0u }, { 0x5b4u, 0x04u, 0u }, { 0x434u, 0x7fu, 0u },
    { 0x444u, 0x70u, 0u }, { 0x510u, 0x17u, 0u }, { 0x4d4u, 0x04u, 0u },
    { 0x4d8u, 0x07u, 0u }, { 0x598u, 0xd4u, 0u }, { 0x59cu, 0x54u, 0u },
    { 0x5a0u, 0xdbu, 0u }, { 0x5a4u, 0x3bu, 0u }, { 0x5a8u, 0x31u, 0u },
    { 0x584u, 0x24u, 0u }, { 0x588u, 0xe4u, 0u }, { 0x58cu, 0xecu, 0u },
    { 0x590u, 0x3bu, 0u }, { 0x594u, 0x36u, 0u }, { 0x570u, 0x3fu, 0u },
    { 0x574u, 0x3fu, 0u }, { 0x578u, 0xffu, 0u }, { 0x57cu, 0x7fu, 0u },
    { 0x580u, 0x14u, 0u }, { 0x4fcu, 0x00u, 0u }, { 0x4f8u, 0xc0u, 0u },
    { 0x460u, 0x30u, 0u }, { 0x464u, 0x00u, 0u }, { 0x5bcu, 0x0cu, 0u },
    { 0x4dcu, 0x1bu, 0u }, { 0x408u, 0x0cu, 0u }, { 0x414u, 0x03u, 0u },
    { 0x5b8u, 0x30u, 0u }, { 0x9a4u, 0x01u, 0u }, { 0xc90u, 0x00u, 0u },
    { 0xc40u, 0x01u, 0u }, { 0xc48u, 0x01u, 0u }, { 0xc50u, 0x00u, 0u },
    { 0xcb4u, 0x33u, 0u }, { 0xcbcu, 0x00u, 0u }, { 0xce0u, 0x58u, 0u },
    { 0xca4u, 0x0fu, 0u }, { 0x048u, 0x90u, 0u }, { 0xc1cu, 0xc1u, 0u },
    { 0x988u, 0x77u, 0u }, { 0x998u, 0x0bu, 0u }, { 0x8dcu, 0x0du, 0u },
    { 0x9ecu, 0x12u, 0u },
    /* Post-pipe-clk release & start */
    { 0x800u, 0x00u, 0u }, { 0x844u, 0x03u, 0u },
};

/* MSB-first CRC-8 over big-endian 16-bit BDF with QCOM_PCIE_CRC8_POLYNOMIAL = 0x07
 * (matches Linux pcie-qcom.c qcom_pcie_config_sid_1_9_0). */
static inline uint8_t tb371fc_pcie_crc8_bdf(uint16_t bdf)
{
    const uint8_t bytes[2] = { (uint8_t)(bdf >> 8), (uint8_t)(bdf & 0xffu) };
    uint8_t crc = 0u;
    for (unsigned b = 0u; b < 2u; ++b) {
        crc ^= bytes[b];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

static inline uint32_t tb371fc_pcie_bdf_to_sid_entry(uint16_t bdf, uint16_t sid, uint16_t sid_base)
{
    const uint32_t sid_delta = (uint32_t)(sid - sid_base) & 0xffu;
    return ((uint32_t)bdf << 16) | (sid_delta << 8);
}

static inline uint32_t tb371fc_pcie_atu_ob_off(uint32_t index, uint32_t reg)
{
    return (index << 9) + reg;
}

static inline uint32_t tb371fc_pcie_atu_cfg_target(uint8_t bus, uint8_t dev, uint8_t func)
{
    return ((uint32_t)bus << 24) | (((uint32_t)dev & 0x1fu) << 19) | (((uint32_t)func & 0x7u) << 16);
}

static inline uint64_t tb371fc_pcie_bar_size(uint32_t mask_lo, uint32_t mask_hi, int is_64bit)
{
    const uint32_t addr_lo = mask_lo & ~0xfu;
    if (is_64bit) {
        const uint64_t mask = ((uint64_t)mask_hi << 32) | (uint64_t)addr_lo;
        if (!mask) return 0ULL;
        return (~mask) + 1ULL;
    }
    if (!addr_lo) return 0ULL;
    return (uint64_t)((~addr_lo) + 1u);
}

static inline uint64_t tb371fc_pcie_tlmm_north_gpio_phys(uint32_t gpio)
{
    return TB_WIFI_TLMM_NORTH_BASE + (uint64_t)gpio * TB_WIFI_TLMM_GPIO_STRIDE;
}

static inline uint32_t tb371fc_pcie_tlmm_cfg_val(uint32_t pull, uint32_t func, uint32_t drv_2ma_step, uint32_t oe)
{
    return (pull & 0x3u) | ((func & 0xfu) << 2) | ((drv_2ma_step & 0x7u) << 6) | ((oe & 0x1u) << 9);
}

static inline const char *tb371fc_pcie_bhi_ee_name(uint32_t ee)
{
    switch (ee) {
        case 0u: return "PBL";
        case 1u: return "SBL";
        case 2u: return "AMSS";
        case 3u: return "RDDM";
        case 4u: return "WFW";
        case 5u: return "PTHRU";
        case 6u: return "EDL";
        default: return "UNK";
    }
}

#ifdef __cplusplus
}
#endif

#endif /* TB371FC_PCIE_BOARD_H */
