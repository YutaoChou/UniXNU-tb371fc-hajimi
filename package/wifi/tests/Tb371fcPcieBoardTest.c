/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan/UBSan unit test for Tb371fcPcieBoard.h pure-C PCIe0 / QCA6390 helpers. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../Tb371fcPcieBoard.h"

/* Independent reference implementation of Linux lib/crc8.c crc8_populate_msb(poly=0x07) */
static uint8_t linux_ref_crc8_bdf(uint16_t bdf)
{
    uint8_t table[256];
    for (int i = 0; i < 256; ++i) {
        uint8_t crc = (uint8_t)i;
        for (int j = 0; j < 8; ++j) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
        }
        table[i] = crc;
    }
    uint8_t bytes[2] = { (uint8_t)(bdf >> 8), (uint8_t)(bdf & 0xffu) };
    uint8_t crc = 0u;
    crc = table[(crc ^ bytes[0]) & 0xffu];
    crc = table[(crc ^ bytes[1]) & 0xffu];
    return crc;
}

int main(void)
{
    /* 1. Verify CRC-8 matches Linux lib/crc8.c across all relevant BDFs */
    const uint16_t bdfs[] = { 0x0000u, 0x0100u, 0x0101u, 0x0200u, 0x1234u, 0xffffu };
    for (size_t i = 0; i < sizeof(bdfs) / sizeof(bdfs[0]); ++i) {
        uint8_t got = tb371fc_pcie_crc8_bdf(bdfs[i]);
        uint8_t exp = linux_ref_crc8_bdf(bdfs[i]);
        assert(got == exp);
    }
    assert(tb371fc_pcie_crc8_bdf(0x0000u) == 0x00u);
    assert(tb371fc_pcie_crc8_bdf(0x0100u) != 0x00u);

    /* 2. Verify BDF-to-SID entry packing */
    assert(tb371fc_pcie_bdf_to_sid_entry(0x0000u, 0x1c00u, 0x1c00u) == 0x00000000u);
    assert(tb371fc_pcie_bdf_to_sid_entry(0x0100u, 0x1c01u, 0x1c00u) == 0x01000100u);

    /* 3. Verify iATU unroll offsets & CFG0 target encoding */
    assert(tb371fc_pcie_atu_ob_off(0u, TB_ATU_REGION_CTRL1) == 0x000u);
    assert(tb371fc_pcie_atu_ob_off(0u, TB_ATU_LOWER_BASE) == 0x008u);
    assert(tb371fc_pcie_atu_ob_off(1u, TB_ATU_REGION_CTRL2) == 0x204u);
    assert(tb371fc_pcie_atu_cfg_target(1u, 0u, 0u) == 0x01000000u);
    assert(tb371fc_pcie_atu_cfg_target(1u, 3u, 2u) == ((1u << 24) | (3u << 19) | (2u << 16)));

    /* 4. Verify 32-bit and 64-bit BAR size decoding */
    assert(tb371fc_pcie_bar_size(0xfff00004u, 0xffffffffu, 1) == 0x00100000ULL); /* 1 MiB 64-bit */
    assert(tb371fc_pcie_bar_size(0xffe00004u, 0xffffffffu, 1) == 0x00200000ULL); /* 2 MiB 64-bit */
    assert(tb371fc_pcie_bar_size(0xfff00000u, 0x00000000u, 0) == 0x00100000ULL); /* 1 MiB 32-bit */
    assert(tb371fc_pcie_bar_size(0x00000000u, 0x00000000u, 0) == 0ULL);

    /* 5. Verify TLMM NORTH tile addresses for PCIe0 + QCA6390 GPIOs */
    assert(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_WLAN_EN) == 0x0f914000ULL);
    assert(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_PERST_N) == 0x0f94f000ULL);
    assert(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_CLKREQ_N) == 0x0f950000ULL);
    assert(tb371fc_pcie_tlmm_north_gpio_phys(TB_WIFI_GPIO_WAKE_N) == 0x0f951000ULL);

    /* 6. Verify 99-entry stock PHY sequence integrity */
    assert(TB_PCIE0_PHY_SEQ_TOTAL_COUNT == 99u);
    assert(TB_PCIE0_PHY_SEQ_PRE_PIPE_COUNT == 97u);
    assert(kTb371fcPcie0PhySeq[0].offset == 0x840u && kTb371fcPcie0PhySeq[0].value == 0x03u);
    assert(kTb371fcPcie0PhySeq[97].offset == 0x800u && kTb371fcPcie0PhySeq[97].value == 0x00u);
    assert(kTb371fcPcie0PhySeq[98].offset == 0x844u && kTb371fcPcie0PhySeq[98].value == 0x03u);
    for (unsigned i = 0; i < TB_PCIE0_PHY_SEQ_TOTAL_COUNT; ++i) {
        assert(kTb371fcPcie0PhySeq[i].offset < TB_PCIE0_PHY_SIZE);
    }

    /* 7. Verify BHI EE strings */
    assert(strcmp(tb371fc_pcie_bhi_ee_name(0u), "PBL") == 0);
    assert(strcmp(tb371fc_pcie_bhi_ee_name(1u), "SBL") == 0);
    assert(strcmp(tb371fc_pcie_bhi_ee_name(2u), "AMSS") == 0);
    assert(strcmp(tb371fc_pcie_bhi_ee_name(99u), "UNK") == 0);

    printf("Tb371fcPcieBoardTest: PASS\n");
    return 0;
}
