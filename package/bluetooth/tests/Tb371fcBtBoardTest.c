/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit tests for TB371FC QCA6390 Bluetooth board math and bluetooth_a FAT16 loader.
 * Run under ASan/UBSan; optionally tests real OEM BTFM.bin if TB371_BTFM_BIN is set. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FatVolume.h"
#include "Tb371fcBtBoard.h"

static void test_rcg_math(void)
{
    Tb371BtRcgPlan p = {0};

    /* 115200 @ 16x and 32x -> exact 7,372,800 Hz */
    assert(tb371_bt_rcg_plan(115200u, 16u, &p) == 0);
    assert(p.target_hz == 7372800u);
    assert(tb371_bt_rcg_rate(p.cfg_rcgr, p.m_reg, p.n_reg) == 7372800ULL);
    assert(tb371_bt_rcg_plan(115200u, 32u, &p) == 0);
    assert(tb371_bt_rcg_rate(p.cfg_rcgr, p.m_reg, p.n_reg) == 7372800ULL);

    /* 3,000,000 @ 16x -> exact 48,000,000 Hz bypass MND (0 jitter) */
    assert(tb371_bt_rcg_plan(3000000u, 16u, &p) == 0);
    assert(p.target_hz == 48000000u);
    assert(p.use_mnd == 0u);
    assert(tb371_bt_rcg_rate(p.cfg_rcgr, p.m_reg, p.n_reg) == 48000000ULL);

    /* 3,000,000 @ 32x -> exact 96,000,000 Hz */
    assert(tb371_bt_rcg_plan(3000000u, 32u, &p) == 0);
    assert(p.target_hz == 96000000u);
    assert(tb371_bt_rcg_rate(p.cfg_rcgr, p.m_reg, p.n_reg) == 96000000ULL);

    /* 3,200,000 @ 16x -> exact 51,200,000 Hz */
    assert(tb371_bt_rcg_plan(3200000u, 16u, &p) == 0);
    assert(p.target_hz == 51200000u);
    assert(tb371_bt_rcg_rate(p.cfg_rcgr, p.m_reg, p.n_reg) == 51200000ULL);

    /* Reject unsupported baud or oversampling */
    assert(tb371_bt_rcg_plan(9600u, 16u, &p) != 0);
    assert(tb371_bt_rcg_plan(3000000u, 8u, &p) != 0);
    assert(tb371_bt_rcg_plan(3000000u, 16u, NULL) != 0);

    /* QUPv3 oversampling selection */
    assert(tb371_bt_uart_oversampling(0x20050000u) == 16u);
    assert(tb371_bt_uart_oversampling(0x30020000u) == 16u);
    assert(tb371_bt_uart_oversampling(0x20020000u) == 32u);
}

static void test_gcc_vote_safety(void)
{
    /* PCIe0 Wi-Fi owns bits 0..5 (0x3f); BT updates must NEVER disturb them. */
    uint32_t v = 0x3fu;
    v = tb371_bt_vote_next(v, TB371_BT_GCC_VOTE_ALL, 1);
    assert((v & TB371_BT_GCC_PCIE0_MASK) == 0x3fu);
    assert((v & TB371_BT_GCC_VOTE_ALL) == TB371_BT_GCC_VOTE_ALL);

    /* Gate only S6 during IBS sleep: wrapper0 and PCIe0 must stay untouched */
    v = tb371_bt_vote_next(v, TB371_BT_GCC_VOTE_S6, 0);
    assert((v & TB371_BT_GCC_PCIE0_MASK) == 0x3fu);
    assert((v & TB371_BT_GCC_VOTE_WRAP0) == TB371_BT_GCC_VOTE_WRAP0);
    assert((v & TB371_BT_GCC_VOTE_S6) == 0u);

    /* Even if caller erroneously passed PCIe0 bits, tb371_bt_vote_next masks them out */
    v = tb371_bt_vote_next(0x3fu, 0xffffffffu, 0);
    assert((v & TB371_BT_GCC_PCIE0_MASK) == 0x3fu);
}

static void test_tlmm_and_paths(void)
{
    assert(tb371_bt_tlmm_north_off(TB371_BT_GPIO_CTS) == 16u * 0x1000u);
    assert(tb371_bt_tlmm_north_off(TB371_BT_GPIO_RX) == 19u * 0x1000u);
    assert(tb371_bt_tlmm_north_off(TB371_BT_GPIO_BT_EN) == 21u * 0x1000u);
    assert(tb371_bt_tlmm_north_off(TB371_BT_GPIO_SW_CTRL) == 124u * 0x1000u);
    assert(tb371_bt_tlmm_north_off(128u) == UINT32_MAX);

    char out[64];
    assert(tb371_bt_fw_map_path("qca/htbtfw20.tlv", out, sizeof(out)) == 0);
    assert(strcmp(out, "image/htbtfw20.tlv") == 0);
    assert(tb371_bt_fw_map_path("qca/htnv20.bin", out, sizeof(out)) == 0);
    assert(strcmp(out, "image/htnv20.bin") == 0);
    assert(tb371_bt_fw_map_path("htnv20.bin", out, sizeof(out)) == 0);
    assert(strcmp(out, "image/htnv20.bin") == 0);

    /* Reject traversal, nested dirs, empty, and too-small buffer */
    assert(tb371_bt_fw_map_path("qca/../etc/passwd", out, sizeof(out)) != 0);
    assert(tb371_bt_fw_map_path("qca/sub/file.bin", out, sizeof(out)) != 0);
    assert(tb371_bt_fw_map_path("qca/", out, sizeof(out)) != 0);
    assert(tb371_bt_fw_map_path("", out, sizeof(out)) != 0);
    assert(tb371_bt_fw_map_path("qca/htbtfw20.tlv", out, 10u) != 0);
}

struct mem_vol {
    const uint8_t *buf;
    size_t len;
};

static int mem_read(void *ctx, uint64_t off, void *to, size_t n)
{
    const struct mem_vol *m = (const struct mem_vol *)ctx;
    if (off > m->len || n > m->len - off) return 1;
    memcpy(to, m->buf + off, n);
    return 0;
}

static uint64_t le16(const uint8_t *p) { return (uint64_t)p[0] | ((uint64_t)p[1] << 8); }
static uint64_t le32(const uint8_t *p)
{
    return (uint64_t)p[0] | ((uint64_t)p[1] << 8) | ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24);
}

static void test_btfm_fat_if_present(void)
{
    const char *path = getenv("TB371_BTFM_BIN");
    if (!path || !path[0]) {
        printf("Tb371fcBtBoardTest: TB371_BTFM_BIN not set, skipping OEM BTFM.bin FAT check\n");
        return;
    }
    FILE *f = fopen(path, "rb");
    assert(f != NULL);
    assert(fseek(f, 0, SEEK_END) == 0);
    long sz = ftell(f);
    assert(sz > 4096);
    rewind(f);
    uint8_t *img = (uint8_t *)malloc((size_t)sz);
    assert(img != NULL);
    assert(fread(img, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);

    struct mem_vol mv = { img, (size_t)sz };
    const uint64_t bps = le16(img + 11);
    const uint64_t total = le16(img + 19) ? le16(img + 19) : le32(img + 32);
    uint64_t vol_bytes = total * bps;
    if (vol_bytes < (uint64_t)sz) vol_bytes = (uint64_t)sz;

    FatVolume v;
    assert(fat_mount(&v, vol_bytes, mem_read, &mv) == FatOk);

    char fat_path[64];
    FatFile ff;

    assert(tb371_bt_fw_map_path("qca/htbtfw20.tlv", fat_path, sizeof(fat_path)) == 0);
    assert(fat_open(&v, fat_path, &ff) == FatOk);
    assert(!ff.directory && ff.size == 205772u);
    uint8_t *fw = (uint8_t *)malloc(ff.size);
    assert(fw != NULL);
    assert(fat_read(&v, &ff, 0, fw, ff.size) == FatOk);
    assert(fw[0] == 0x01u); /* TLV_TYPE_PATCH */
    free(fw);

    assert(tb371_bt_fw_map_path("qca/htnv20.bin", fat_path, sizeof(fat_path)) == 0);
    assert(fat_open(&v, fat_path, &ff) == FatOk);
    assert(!ff.directory && ff.size == 5839u);
    uint8_t *nvm = (uint8_t *)malloc(ff.size);
    assert(nvm != NULL);
    assert(fat_read(&v, &ff, 0, nvm, ff.size) == FatOk);
    assert(nvm[0] == 0x02u); /* TLV_TYPE_NVM */
    free(nvm);

    free(img);
    printf("Tb371fcBtBoardTest: real BTFM.bin FAT16 LFN load PASS (htbtfw20.tlv=205772 B, htnv20.bin=5839 B)\n");
}

int main(void)
{
    test_rcg_math();
    test_gcc_vote_safety();
    test_tlmm_and_paths();
    test_btfm_fat_if_present();
    printf("Tb371fcBtBoardTest: ALL PASS\n");
    return 0;
}
