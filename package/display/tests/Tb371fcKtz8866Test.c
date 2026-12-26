/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit tests (compiled with -fsanitize=address,undefined) for the TB371FC KTZ8866 pair: board constants, the byte
 * sequences the two engines put on the wire, register read-back and parsing, the three ways a transfer can end (done, bus error,
 * timeout), and level clamping. Two fake GENI engines stand in for SE5 and SE11: they decode M_CMD0 / TX_FIFO into I2C bytes,
 * answer register reads from a KTZ8866 register model, and can NACK or stop answering on a chosen step. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "GeniI2c.h"
#include "Tb371fcKtz8866.h"
#include "Tb371fcKtz8866Board.h"

#define WIRE_MAX 256u
#define KTZ_MODEL_REGS 0x16u

typedef struct {
    uint8_t rw;   /* 0: the bytes after a write address, 1: the byte the chip answered to a read */
    uint8_t addr; /* 7-bit address the command went to */
    uint8_t b0, b1;
    uint8_t n;    /* bytes of data, 1 or 2 */
} Wire;

typedef struct {
    /* what the driver sees */
    uint32_t fw_rev, clk_cfg, scl_counters, irq_status, tx_len, rx_count, rx_word, ctrl_seen;
    /* the script this test gives the engine */
    uint8_t model[KTZ_MODEL_REGS]; /* what a register read returns and where a register write lands */
    int nack_at;                   /* step (0-based) that answers with a NACK; -1 for none */
    int hold_writes_reg;           /* 2-byte writes to this register are acknowledged but never stored; -1 for none */
    int hang_from;                 /* first step the engine never finishes; -1 for none */
    int cancel_ack, abort_ack;     /* whether CANCEL and ABORT are acknowledged */
    unsigned cancel_ack_polls;     /* polls whose status read stays clean after a CANCEL before its ack shows up (0 = the next poll acks) */
    int cancel_armed;              /* a CANCEL is waiting for its delayed acknowledgement */
    unsigned cancel_reads;         /* status reads since that CANCEL */
    /* what the driver did */
    unsigned reads, writes, steps, cmd0s;
    uint32_t cmd0[WIRE_MAX];
    Wire wire[WIRE_MAX];
    unsigned nw;
    /* between the two commands of a register read */
    uint32_t address, hold, reg, value;
} FakeEngine;

static uint32_t fakeRead(void *ctx, uint32_t reg)
{
    FakeEngine *e = (FakeEngine *)ctx;
    ++e->reads;
    switch (reg) {
    case GENI_FW_REVISION:    return e->fw_rev;
    case GENI_CLK_CFG:        return e->clk_cfg;
    case GENI_SCL_COUNTERS:   return e->scl_counters;
    case GENI_M_IRQ_STATUS:
        /* A delayed CANCEL acknowledgement only shows up in the status after cancel_ack_polls clean reads. */
        if (e->cancel_armed && ++e->cancel_reads > e->cancel_ack_polls) {
            e->irq_status |= GENI_M_CMD_CANCEL;
            e->cancel_armed = 0;
        }
        return e->irq_status;
    case GENI_RX_FIFO_STATUS: return e->rx_count;
    case GENI_RX_FIFO:        return e->rx_word;
    default:                  return 0u;
    }
}

static void logWire(FakeEngine *e, uint8_t rw, uint8_t b0, uint8_t b1, uint8_t n)
{
    assert(e->nw < WIRE_MAX);
    e->wire[e->nw].rw = rw;
    e->wire[e->nw].addr = (uint8_t)e->address;
    e->wire[e->nw].b0 = b0;
    e->wire[e->nw].b1 = b1;
    e->wire[e->nw].n = n;
    ++e->nw;
}

static void fakeWrite(void *ctx, uint32_t reg, uint32_t val)
{
    FakeEngine *e = (FakeEngine *)ctx;
    ++e->writes;
    switch (reg) {
    case GENI_TX_LEN:
        e->tx_len = val;
        break;
    case GENI_M_CMD0: {
        const uint32_t op = (val >> 27) & 7u;
        e->address = (val >> 9) & 0x3ffu;
        e->hold = val & GENI_STOP_STRETCH;
        assert(e->cmd0s < WIRE_MAX);
        e->cmd0[e->cmd0s++] = val;
        if (op == GENI_OP_WRITE) {
            /* A step begins with a write command; the engine asks for its bytes with the TX watermark. */
            ++e->steps;
            e->irq_status |= GENI_M_TX_WATERMARK;
        } else {
            assert(op == GENI_OP_READ);
            logWire(e, 1u, e->model[e->reg], 0u, 1u);
            if (e->hang_from >= 0 && e->steps - 1u >= (unsigned)e->hang_from) break;
            e->rx_count = 1u;
            e->rx_word = e->model[e->reg];
            e->irq_status |= GENI_M_CMD_DONE;
        }
        break;
    }
    case GENI_TX_FIFO: {
        const uint8_t b0 = (uint8_t)(val & 0xffu), b1 = (uint8_t)((val >> 8) & 0xffu);
        const uint8_t n = e->tx_len == 2u ? 2u : 1u;
        const unsigned step = e->steps - 1u;
        e->irq_status &= ~GENI_M_TX_WATERMARK;
        e->reg = b0;
        e->value = b1;
        logWire(e, 0u, b0, n == 2u ? b1 : 0u, n);
        if (e->nack_at >= 0 && step == (unsigned)e->nack_at) {
            e->irq_status |= GENI_M_CMD_DONE | GENI_M_GP_IRQ;
        } else if (e->hang_from >= 0 && step >= (unsigned)e->hang_from) {
            break; /* never finishes */
        } else {
            /* A plain 2-byte write lands in the register model; the 1-byte half of a read only sets the index. A write to
             * hold_writes_reg is acknowledged but dropped, so the driver's read-back compare sees the stale value. */
            if (n == 2u && !e->hold && b0 != (uint8_t)e->hold_writes_reg) e->model[b0] = b1;
            e->irq_status |= GENI_M_CMD_DONE;
        }
        break;
    }
    case GENI_M_CMD_CTRL:
        e->ctrl_seen |= val;
        if ((val & GENI_CMD_CTRL_CANCEL) && e->cancel_ack) {
            e->cancel_armed = 1;
            e->cancel_reads = 0u;
        }
        if ((val & GENI_CMD_CTRL_ABORT) && e->abort_ack) e->irq_status |= GENI_M_CMD_ABORT;
        break;
    case GENI_M_IRQ_CLEAR:
        e->irq_status &= ~val;
        break;
    default:
        break;
    }
}

static FakeEngine gEngine[KtzChipCount];
static uint32_t gNow; /* the owner's clock, microseconds; the probe pumps every 250 us, these tests step it 1 ms per pump */

static void resetEngine(FakeEngine *e, int proto)
{
    memset(e, 0, sizeof *e);
    e->fw_rev = ((uint32_t)proto << 8) | 0x01u;
    e->clk_cfg = (TB371FC_KTZ_SE_CLK_DIV << 4) | 1u;
    e->scl_counters = (TB371FC_KTZ_SE_T_HIGH << 20) | (TB371FC_KTZ_SE_T_LOW << 10) | TB371FC_KTZ_SE_T_CYCLE;
    e->nack_at = -1;
    e->hold_writes_reg = -1;
    e->hang_from = -1;
    for (unsigned i = 0; i < KTZ_MODEL_REGS; ++i) e->model[i] = (uint8_t)(i * 7u + (unsigned)(e - gEngine) * 0x40u);
}

static Tb371fcKtz8866 gKtz;

static unsigned initPair(int protoA, int protoB)
{
    resetEngine(&gEngine[KtzChipA], protoA);
    resetEngine(&gEngine[KtzChipB], protoB);
    const GeniIo io[KtzChipCount] = {
        {fakeRead, fakeWrite, &gEngine[KtzChipA]},
        {fakeRead, fakeWrite, &gEngine[KtzChipB]},
    };
    const uint8_t address[KtzChipCount] = {TB371FC_KTZ_ADDR_A, TB371FC_KTZ_ADDR_B};
    gNow = 1000u;
    return tb371fc_ktz_init(&gKtz, io, address, TB371FC_KTZ_XFER_TIMEOUT_US);
}

/* Pumps once per millisecond until the job is over; a state machine that never converges trips the assert. */
static unsigned runJob(void)
{
    unsigned rounds = 0u;
    while (tb371fc_ktz_pump(&gKtz, gNow)) {
        gNow += 1000u;
        assert(++rounds < 100000u);
    }
    return rounds;
}

/* Makes the engines count steps from zero again, so that a fault script refers to the job about to start. */
static void newJob(void)
{
    for (unsigned c = 0; c < KtzChipCount; ++c) gEngine[c].steps = 0u;
}

/* Pumps once per millisecond until one chip's part of the job is over; returns how many microseconds that took. */
static uint32_t runUntilEnded(unsigned chip)
{
    const uint32_t startUs = gNow;
    unsigned rounds = 0u;
    while (!gKtz.chip[chip].ended) {
        assert(tb371fc_ktz_busy(&gKtz));
        (void)tb371fc_ktz_pump(&gKtz, gNow);
        gNow += 1000u;
        assert(++rounds < 100000u);
    }
    return gNow - startUs;
}

static void expectWire(const FakeEngine *e, unsigned at, uint8_t rw, uint8_t addr, uint8_t b0, uint8_t b1, uint8_t n)
{
    assert(at < e->nw);
    assert(e->wire[at].rw == rw && e->wire[at].addr == addr);
    assert(e->wire[at].b0 == b0 && e->wire[at].b1 == b1 && e->wire[at].n == n);
}

/* Every command the engine was given went to the chip's address with the right direction. */
static void expectCommands(const FakeEngine *e, uint8_t addr)
{
    for (unsigned i = 0; i < e->cmd0s; ++i) {
        assert(((e->cmd0[i] >> 9) & 0x3ffu) == addr);
        assert(((e->cmd0[i] >> 27) & 7u) == GENI_OP_WRITE || ((e->cmd0[i] >> 27) & 7u) == GENI_OP_READ);
    }
}

/* The boot-loader state the real machine read back (2026-12-26, stable across a reboot), on the registers the init
 * table and the set-level job touch. */
static void setBootModel(void)
{
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        gEngine[c].model[0x02] = 0xca;
        gEngine[c].model[0x03] = 0xed;
        gEngine[c].model[0x08] = 0x4f;
        gEngine[c].model[0x11] = 0x77;
        gEngine[c].model[0x14] = 0xaa;
        gEngine[c].model[0x15] = 0xa5;
    }
}

/* Runs the stage-1 init (bl.init) to a verified end on both chips, from the boot-model state. */
static void runStage1Init(void)
{
    setBootModel();
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        assert(gKtz.chip[c].init_ok && !gKtz.chip[c].init_restored && !gKtz.chip[c].init_restoring);
        assert(gKtz.chip[c].error == GeniOk);
        assert(gEngine[c].model[0x02] == 0xDAu && gEngine[c].model[0x11] == 0x77u);
    }
    assert(!gKtz.job_failed && gKtz.last_error == GeniOk);
}

static void test_board_constants(void)
{
    assert(TB371FC_KTZ_SE_A_BASE == 0x00994000ULL && TB371FC_KTZ_SE_B_BASE == 0x00a8c000ULL);
    assert(TB371FC_KTZ_SE_SIZE == 0x4000u);
    assert(TB371FC_KTZ_ADDR_A == 0x11u && TB371FC_KTZ_ADDR_B == 0x11u);
    assert(TB371FC_KTZ_GPIO_HWEN == 54u && TB371FC_KTZ_GPIO_ENP == 77u && TB371FC_KTZ_GPIO_ENN == 78u);

    /* The vote register is wrapper 0/1's 0x52008, not SmartPA's 0x52010; our ten bits are exactly SE5's, SE11's and the two
     * wrappers' branches, and they miss the PCIe0 (0..5), battery SE3 (13) and Bluetooth SE6 (16) bits kept there. */
    assert(TB371FC_KTZ_GCC_VOTE == 0x52008u);
    assert(TB371FC_KTZ_GCC_VOTE_ALL == 0x023c83c0u); /* bits 6-9, 15, 18-21, 25 */
    assert((TB371FC_KTZ_GCC_VOTE_ALL & 0x3fu) == 0u);
    assert((TB371FC_KTZ_GCC_VOTE_ALL & ((1u << 13) | (1u << 16))) == 0u);
    assert((0xffffffffu | TB371FC_KTZ_GCC_VOTE_ALL) == 0xffffffffu); /* OR-ing can only add */

    /* SE11 is wrapper 1's third engine: the branch that votes bit 25 halts at 0x1839c. */
    assert(kTb371fcKtzBus[KtzChipA].rcg_cmd == 0x17600u && kTb371fcKtzBus[KtzChipA].cbcr == 0x175fcu);
    assert(kTb371fcKtzBus[KtzChipB].rcg_cmd == 0x183a0u && kTb371fcKtzBus[KtzChipB].cbcr == 0x1839cu);
    assert(kTb371fcKtzBus[KtzChipA].se_base == TB371FC_KTZ_SE_A_BASE && kTb371fcKtzBus[KtzChipB].se_base == TB371FC_KTZ_SE_B_BASE);
    assert(kTb371fcKtzBus[KtzChipA].rcg_cmd + TB371FC_KTZ_RCG_DFS_CTRL_OFF == 0x17614u);
    assert(kTb371fcKtzBus[KtzChipB].rcg_cmd + TB371FC_KTZ_RCG_DFS_CTRL_OFF == 0x183b4u);
    static const uint32_t expectCbcr[KtzChipCount][5] = {
        {0x17004u, 0x17008u, 0x23000u, 0x23008u, 0x175fcu},
        {0x18004u, 0x18008u, 0x23138u, 0x23140u, 0x1839cu},
    };
    for (unsigned b = 0; b < KtzChipCount; ++b) {
        for (unsigned i = 0; i < 5u; ++i) assert(kTb371fcKtzCbcr[b][i] == expectCbcr[b][i]);
    }

    /* gpio12/gpio13 sit in the NORTH tile, gpio60/gpio61 in the SOUTH one (offsets inside the TLMM window). */
    assert(kTb371fcKtzBus[KtzChipA].gpio[0] == 12u && kTb371fcKtzBus[KtzChipA].gpio[1] == 13u);
    assert(kTb371fcKtzBus[KtzChipB].gpio[0] == 60u && kTb371fcKtzBus[KtzChipB].gpio[1] == 61u);
    assert(tb371fc_ktz_pin_ctl(KtzChipA, 0u) == 0x0090c000u && tb371fc_ktz_pin_ctl(KtzChipA, 1u) == 0x0090d000u);
    assert(tb371fc_ktz_pin_ctl(KtzChipB, 0u) == 0x0053c000u && tb371fc_ktz_pin_ctl(KtzChipB, 1u) == 0x0053d000u);
    assert(tb371fc_ktz_pin_ctl(KtzChipA, 0u) + TB371FC_KTZ_TLMM_BASE == 0x0f90c000u);

    /* Muxing keeps every other field, selects function 1 (qup5 / qup11), 2 mA and no pull. */
    assert(kTb371fcKtzBus[KtzChipA].func == 1u && kTb371fcKtzBus[KtzChipB].func == 1u);
    const uint32_t muxed = tb371fc_ktz_pin_mux(0xffffffffu, KtzChipA);
    assert(muxed == 0xfffffe04u);
    assert((muxed & TB371FC_KTZ_PIN_DRIVE_BITS) == 0u && (muxed & TB371FC_KTZ_PIN_PULL_BITS) == 0u);
    assert(tb371fc_ktz_pin_mux(0u, KtzChipB) == (1u << TB371FC_KTZ_PIN_FUNC_SHIFT));
    assert(tb371fc_ktz_pin_mux(0x0604u, KtzChipA) == 0x0604u); /* already muxed: no change */

    assert(TB371FC_KTZ_SE_CLK_SEL == 0x7cu && TB371FC_KTZ_SE_CLK_DIV == 7u);
    assert(TB371FC_KTZ_SE_T_HIGH == 10u && TB371FC_KTZ_SE_T_LOW == 12u && TB371FC_KTZ_SE_T_CYCLE == 26u);
    assert(TB371FC_KTZ_XFER_TIMEOUT_US == 20000u);

    /* iOS level to chip brightness: 0..1023 onto 0..2047, clamped. */
    assert(ktz_brightness(0u) == 0u);
    assert(ktz_brightness(512u) == 1024u);
    assert(ktz_brightness(1023u) == 2047u);
    assert(ktz_brightness(2000u) == 2047u);
    assert(ktz_brightness(0xffffffffu) == 2047u);
}

/* The 0..1023 -> 0..2047 map and the split of one brightness value across the
 * register pair: 0x04 carries the low three bits, 0x05 the upper eight. */
static void test_brightness_conversion_and_byte_order(void)
{
    static const unsigned kLevels[] = {1u, 2u, 7u, 8u, 100u, 511u, 512u, 1022u, 1023u};
    for (unsigned i = 0; i < sizeof kLevels / sizeof kLevels[0]; ++i) {
        assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
        runStage1Init(); /* the gate: set-level is refused until an init verified */
        for (unsigned c = 0; c < KtzChipCount; ++c) gEngine[c].model[KTZ_REG_BL_EN] = 0xffu;
        const unsigned nwBase = gEngine[KtzChipA].nw;
        const unsigned level = kLevels[i];
        const uint16_t br = ktz_brightness(level);
        assert(br == (uint16_t)(level * KTZ_BRIGHTNESS_MAX / KTZ_LEVEL_MAX));
        assert(br <= KTZ_BRIGHTNESS_MAX);
        assert(tb371fc_ktz_set_level(&gKtz, level) == 0);
        runJob();
        for (unsigned c = 0; c < KtzChipCount; ++c) {
            const FakeEngine *e = &gEngine[c];
            /* BL_EN read and left alone (bit 6 already set), then the pair: LSB first. */
            assert(e->nw == nwBase + 4u);
            expectWire(e, nwBase + 0u, 0u, 0x11u, KTZ_REG_BL_EN, 0u, 1u);
            expectWire(e, nwBase + 2u, 0u, 0x11u, KTZ_REG_BRT_LSB, (uint8_t)(br & 7u), 2u);
            expectWire(e, nwBase + 3u, 0u, 0x11u, KTZ_REG_BRT_MSB, (uint8_t)(br >> 3), 2u);
            assert(e->model[KTZ_REG_BRT_LSB] == (br & 7u) && e->model[KTZ_REG_BRT_MSB] == (br >> 3));
            assert(e->model[KTZ_REG_BL_EN] == 0xffu);
        }
    }
    /* Monotonic, in range and exact at both ends over the whole 0..1023 scale. */
    for (unsigned level = 0u; level <= KTZ_LEVEL_MAX; ++level) {
        const uint16_t br = ktz_brightness(level);
        assert(br <= KTZ_BRIGHTNESS_MAX);
        if (level) assert(br >= ktz_brightness(level - 1u));
    }
    assert(ktz_brightness(0u) == 0u && ktz_brightness(KTZ_LEVEL_MAX) == KTZ_BRIGHTNESS_MAX);
}

static void test_set_level_wire_sequence(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    runStage1Init(); /* the gate */
    /* Chip A has the backlight enable bit clear, chip B already has it set. */
    gEngine[KtzChipA].model[KTZ_REG_BL_EN] = 0x3fu;
    gEngine[KtzChipB].model[KTZ_REG_BL_EN] = 0x4au;
    const unsigned nwA = gEngine[KtzChipA].nw, nwB = gEngine[KtzChipB].nw;

    assert(tb371fc_ktz_set_level(&gKtz, 512u) == 0);
    assert(tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobSetLevel && gKtz.level == 512u);
    assert(runJob() > 0u);
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);

    /* 512 -> brightness 1024: LSB = 1024 & 7 = 0, MSB = 1024 >> 3 = 128. Chip A: BL_EN read, BL_EN | bit 6, then the pair. */
    const FakeEngine *a = &gEngine[KtzChipA];
    assert(a->nw == nwA + 5u);
    expectWire(a, nwA + 0u, 0u, 0x11u, 0x08u, 0u, 1u); /* register index held for the read */
    expectWire(a, nwA + 1u, 1u, 0x11u, 0x3fu, 0u, 1u); /* BL_EN as answered */
    expectWire(a, nwA + 2u, 0u, 0x11u, 0x08u, 0x7fu, 2u);
    expectWire(a, nwA + 3u, 0u, 0x11u, 0x04u, 0x00u, 2u);
    expectWire(a, nwA + 4u, 0u, 0x11u, 0x05u, 0x80u, 2u);
    expectCommands(a, 0x11u);
    /* Chip B: BL_EN already enabled, so it is read and left alone; the same brightness bytes follow. */
    const FakeEngine *b = &gEngine[KtzChipB];
    assert(b->nw == nwB + 4u);
    expectWire(b, nwB + 0u, 0u, 0x11u, 0x08u, 0u, 1u);
    expectWire(b, nwB + 1u, 1u, 0x11u, 0x4au, 0u, 1u);
    expectWire(b, nwB + 2u, 0u, 0x11u, 0x04u, 0x00u, 2u);
    expectWire(b, nwB + 3u, 0u, 0x11u, 0x05u, 0x80u, 2u);
    expectCommands(b, 0x11u);

    /* What the chips now hold. */
    assert(a->model[KTZ_REG_BL_EN] == 0x7fu && a->model[KTZ_REG_BRT_LSB] == 0u && a->model[KTZ_REG_BRT_MSB] == 0x80u);
    assert(b->model[KTZ_REG_BL_EN] == 0x4au && b->model[KTZ_REG_BRT_LSB] == 0u && b->model[KTZ_REG_BRT_MSB] == 0x80u);
    assert(gKtz.chip[KtzChipA].write_ok && gKtz.chip[KtzChipB].write_ok);
    assert(gKtz.chip[KtzChipA].error == GeniOk && gKtz.chip[KtzChipB].error == GeniOk);
    assert(gKtz.last_error == GeniOk);
    assert(gKtz.transfers == 2u * (2u * KTZ_REG_COUNT + 1u) + 4u + 3u); /* the init job's, then one per set-level step */

    /* Level 0 writes zero brightness and leaves the enable bit on. */
    assert(tb371fc_ktz_set_level(&gKtz, 0u) == 0);
    runJob();
    expectWire(a, a->nw - 2u, 0u, 0x11u, 0x04u, 0x00u, 2u);
    expectWire(a, a->nw - 1u, 0u, 0x11u, 0x05u, 0x00u, 2u);
    assert(a->nw == nwA + 5u + 4u); /* BL_EN bit 6 is now set: read, skipped, two writes */
    assert(a->model[KTZ_REG_BL_EN] == 0x7fu && a->model[KTZ_REG_BRT_LSB] == 0u && a->model[KTZ_REG_BRT_MSB] == 0u);
}

static void test_level_clamp(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    runStage1Init(); /* the gate */
    gEngine[KtzChipA].model[KTZ_REG_BL_EN] = 0x40u;
    gEngine[KtzChipB].model[KTZ_REG_BL_EN] = 0x40u;
    const unsigned nwBase = gEngine[KtzChipA].nw;
    assert(tb371fc_ktz_set_level(&gKtz, 4000u) == 0);
    assert(gKtz.level == KTZ_LEVEL_MAX);
    runJob();
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const FakeEngine *e = &gEngine[c];
        assert(e->nw == nwBase + 4u);
        expectWire(e, nwBase + 2u, 0u, 0x11u, 0x04u, 0x07u, 2u); /* 2047 & 7 */
        expectWire(e, nwBase + 3u, 0u, 0x11u, 0x05u, 0xffu, 2u); /* 2047 >> 3 */
        assert(e->model[KTZ_REG_BRT_LSB] == 0x07u && e->model[KTZ_REG_BRT_MSB] == 0xffu);
        assert(e->model[KTZ_REG_BL_EN] == 0x40u); /* never written when bit 6 was already set */
        assert(gKtz.chip[c].write_ok);
    }
    /* A second job cannot start while one runs. */
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    assert(tb371fc_ktz_set_level(&gKtz, 1u) == -1);
    assert(tb371fc_ktz_read_regs(&gKtz) == -1);
    assert(gKtz.job == KtzJobReadRegs);
    runJob();
}

static void test_read_regs_sequence_and_parsing(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        for (unsigned i = 0; i < KTZ_MODEL_REGS; ++i) {
            gEngine[c].model[i] = (uint8_t)(i * 7u + c * 0x40u);
        }
    }
    const unsigned transfers0 = gKtz.transfers;
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    assert(runJob() > 0u);
    assert(!tb371fc_ktz_busy(&gKtz));
    assert(gKtz.transfers == transfers0 + 2u * KTZ_REG_COUNT);
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const FakeEngine *e = &gEngine[c];
        const KtzChip *chip = &gKtz.chip[c];
        assert(e->nw == 2u * KTZ_REG_COUNT);
        for (unsigned i = 0; i < KTZ_REG_COUNT; ++i) {
            const uint8_t reg = (uint8_t)(KTZ_REG_FIRST + i);
            expectWire(e, 2u * i, 0u, 0x11u, reg, 0u, 1u);      /* index, stop held */
            expectWire(e, 2u * i + 1u, 1u, 0x11u, e->model[reg], 0u, 1u); /* the chip's answer */
            assert(chip->regs[i] == e->model[reg]);
        }
        expectCommands(e, 0x11u);
        assert(chip->valid == 0x1fffffu && chip->read_ok && chip->error == GeniOk && chip->ended);
        assert(chip->regs[KTZ_REG_LAST - KTZ_REG_FIRST] == e->model[0x15u]);
    }
    assert(gKtz.last_error == GeniOk && gKtz.errors == 0u);
    /* The engines were left in FIFO mode with the interrupts this core handles, as GeniI2c prepares them. */
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        assert(gEngine[c].writes > 0u && gKtz.chip[c].config >> 24 == GENI_PROTO_I2C);
        assert(gKtz.chip[c].ready);
    }
}

/* The stage-1 init (bl.init): the TB371FC-aligned table values, the wire order (21 snapshot reads, the single 0x02=0xDA
 * write, 21 compare reads), the boot image it keeps, the verified outcome - then a bl.init full and a stage-1 rerun that
 * reuse the boot image instead of re-snapshotting chips the driver already changed. Both chips start in the state the
 * real machine read back before any of this: 02=ca 03=ed 08=4f 11=77 14=aa 15=a5. */
static void test_init_seq_wire_and_boot_image(void)
{
    assert(KTZ_INIT_COUNT == 2u && KTZ_INIT_STAGE1 == 1u);
    assert(ktz_init_seq[0][0] == 0x02u && ktz_init_seq[0][1] == 0xDAu);
    assert(ktz_init_seq[1][0] == 0x11u && ktz_init_seq[1][1] == 0x37u);

    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    setBootModel();
    const unsigned transfers0 = gKtz.transfers;
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    assert(gKtz.job == KtzJobInit && gKtz.full == 0u);
    assert(runJob() > 0u);
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const FakeEngine *e = &gEngine[c];
        const KtzChip *ch = &gKtz.chip[c];
        /* 21 snapshot reads (index+answer pairs), the one 2-byte write, 21 compare reads. */
        assert(e->nw == 2u * KTZ_REG_COUNT + 1u + 2u * KTZ_REG_COUNT);
        for (unsigned i = 0; i < KTZ_REG_COUNT; ++i) expectWire(e, 2u * i, 0u, 0x11u, (uint8_t)(KTZ_REG_FIRST + i), 0u, 1u);
        expectWire(e, 2u * KTZ_REG_COUNT, 0u, 0x11u, 0x02u, 0xDAu, 2u);
        for (unsigned i = 0; i < KTZ_REG_COUNT; ++i) {
            expectWire(e, 2u * KTZ_REG_COUNT + 1u + 2u * i, 0u, 0x11u, (uint8_t)(KTZ_REG_FIRST + i), 0u, 1u);
        }
        expectCommands(e, 0x11u);
        assert(ch->boot_valid == 0x1fffffu && ch->valid == 0x1fffffu);
        assert(ch->boot[0x02 - KTZ_REG_FIRST] == 0xca && ch->boot[0x11 - KTZ_REG_FIRST] == 0x77);
        assert(ch->init_ok && !ch->init_restored && !ch->init_restoring && ch->error == GeniOk && ch->ended);
        /* The chips now hold the stock-aligned 0x02; every other register keeps its boot-loader value. */
        assert(e->model[0x02] == 0xDA);
        assert(e->model[0x03] == 0xed && e->model[0x08] == 0x4f && e->model[0x11] == 0x77 && e->model[0x14] == 0xaa &&
               e->model[0x15] == 0xa5);
        assert(e->model[0x09] == (uint8_t)(0x09u * 7u + c * 0x40u));
    }
    assert(gKtz.transfers == transfers0 + 2u * (2u * KTZ_REG_COUNT + 1u));
    assert(gKtz.last_error == GeniOk && !gKtz.job_failed && gKtz.errors == 0u);

    /* bl.init full: no snapshot reads at all (the boot image is reused), both entries go out, the compare verifies. The
     * boot image must still be the boot loader's 0xca/0x77 - a rerun must not mistake a changed chip for boot state. */
    newJob();
    const unsigned nwFull = gEngine[KtzChipA].nw;
    assert(tb371fc_ktz_init_seq(&gKtz, 1u) == 0);
    assert(gKtz.full == 1u);
    runJob();
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const FakeEngine *e = &gEngine[c];
        const KtzChip *ch = &gKtz.chip[c];
        assert(e->nw == nwFull + 2u + 2u * KTZ_REG_COUNT);
        expectWire(e, nwFull + 0u, 0u, 0x11u, 0x02u, 0xDAu, 2u);
        expectWire(e, nwFull + 1u, 0u, 0x11u, 0x11u, 0x37u, 2u);
        assert(ch->boot_valid == 0x1fffffu);
        assert(ch->boot[0x02 - KTZ_REG_FIRST] == 0xca && ch->boot[0x11 - KTZ_REG_FIRST] == 0x77);
        assert(ch->init_ok && !ch->init_restored && !ch->init_restoring);
        assert(e->model[0x02] == 0xDA && e->model[0x11] == 0x37);
    }

    /* A stage-1 rerun on top: again no snapshot, the single write (0xDA again - a harmless rewrite), verified again, and
     * the full run's 0x11=0x37 stays because stage 1 does not write 0x11. */
    newJob();
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const FakeEngine *e = &gEngine[c];
        assert(e->nw == nwFull + 2u + 2u * KTZ_REG_COUNT + 1u + 2u * KTZ_REG_COUNT);
        expectWire(e, nwFull + 2u + 2u * KTZ_REG_COUNT, 0u, 0x11u, 0x02u, 0xDAu, 2u);
        assert(gKtz.chip[c].init_ok && gKtz.chip[c].boot[0x02 - KTZ_REG_FIRST] == 0xca);
        assert(e->model[0x02] == 0xDA && e->model[0x11] == 0x37);
    }

    /* A set-level right after the init looks exactly like before: BL_EN read (bit 6 of 0x4f already set: no write), then the
     * brightness pair. */
    newJob();
    const unsigned nw = gEngine[KtzChipA].nw;
    assert(tb371fc_ktz_set_level(&gKtz, 600u) == 0);
    runJob();
    assert(gEngine[KtzChipA].nw == nw + 4u);
    expectWire(&gEngine[KtzChipA], nw + 2u, 0u, 0x11u, KTZ_REG_BRT_LSB, 0x00u, 2u); /* 600*2047/1023 = 1200 */
    expectWire(&gEngine[KtzChipA], nw + 3u, 0u, 0x11u, KTZ_REG_BRT_MSB, 0x96u, 2u);
}

/* The joint verdict: chip A accepts the 0x02 write but does not hold it (its compare mismatches) - and BOTH chips then
 * rewrite their boot values over the sequence, so the two half-screens never sit in different dimming modes. Chip B's own
 * compare was clean; it still goes back to 0xca. */
static void test_init_joint_rollback(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    setBootModel();
    gEngine[KtzChipA].hold_writes_reg = 0x02; /* chip A accepts 0x02=0xDA but keeps 0xca */
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    const KtzChip *a = &gKtz.chip[KtzChipA], *b = &gKtz.chip[KtzChipB];
    const FakeEngine *ea = &gEngine[KtzChipA], *eb = &gEngine[KtzChipB];
    assert(a->mismatch && (a->mismatch_mask & (1u << (0x02 - KTZ_REG_FIRST))));
    assert(!b->mismatch && b->mismatch_mask == 0u);
    assert(!a->init_ok && a->init_restored && !a->init_restoring && a->error == KTZ_ERR_INIT_MISMATCH);
    assert(!b->init_ok && b->init_restored && !b->init_restoring && b->error == KTZ_ERR_INIT_MISMATCH);
    assert(gKtz.job_failed && gKtz.last_error == KTZ_ERR_INIT_MISMATCH);
    /* Both wires: 21 snapshot reads, the write, 21 compare reads, the rollback write, the verify re-read. */
    const unsigned roll = 2u * KTZ_REG_COUNT + 1u + 2u * KTZ_REG_COUNT;
    const unsigned expectNw = roll + 3u;
    assert(ea->nw == expectNw && eb->nw == expectNw);
    expectWire(ea, roll + 0u, 0u, 0x11u, 0x02u, 0xca, 2u);
    expectWire(eb, roll + 0u, 0u, 0x11u, 0x02u, 0xca, 2u); /* chip B also gets the writeback */
    expectWire(ea, roll + 1u, 0u, 0x11u, 0x02u, 0u, 1u);   /* its verify re-read */
    expectWire(eb, roll + 1u, 0u, 0x11u, 0x02u, 0u, 1u);
    /* Both chips end the job holding exactly their boot values. */
    assert(ea->model[0x02] == 0xca && eb->model[0x02] == 0xca);
    assert(ea->model[0x11] == 0x77 && eb->model[0x11] == 0x77);

    /* bl.init full on top, chip A still not holding 0x02: its 0x11 write lands, the 0x02 mismatch still sends both chips
     * home, and the boot image that comes back out is still the boot loader's. */
    newJob();
    assert(tb371fc_ktz_init_seq(&gKtz, 1u) == 0);
    runJob();
    assert(a->boot[0x02 - KTZ_REG_FIRST] == 0xca && a->boot[0x11 - KTZ_REG_FIRST] == 0x77);
    assert(!a->init_ok && a->init_restored && !b->init_ok && b->init_restored);
    assert(ea->model[0x02] == 0xca && ea->model[0x11] == 0x77);
    assert(eb->model[0x02] == 0xca && eb->model[0x11] == 0x77);
}

/* Bus deaths at each phase of an init job, and the state they leave: a rollback-write NACK keeps the mismatch record and
 * the bus error side by side with init_restored unset (the writeback never confirmed); a compare-read NACK leaves the
 * landed sequence in the chip with NO writeback (partial) while the partner still restores; a snapshot-read NACK ends the
 * partner before any write; a verify re-read NACK leaves the rewrite unconfirmed. */
static void test_init_bus_error_states(void)
{
    /* (a) full stage: chip A mismatches on 0x02, and its first rollback write then NACKs (transfers 0..20 are the
     * snapshot, 21/22 the writes, 23..43 the compare reads). The bus error lands in error, the mismatch record stays,
     * init_restored waits for a verified end that never comes; chip B still restores. */
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    setBootModel();
    gEngine[KtzChipA].hold_writes_reg = 0x02;
    gEngine[KtzChipA].nack_at = (int)(KTZ_REG_COUNT + KTZ_INIT_COUNT + KTZ_REG_COUNT); /* the first rollback write */
    assert(tb371fc_ktz_init_seq(&gKtz, 1u) == 0);
    runJob();
    const KtzChip *a = &gKtz.chip[KtzChipA], *b = &gKtz.chip[KtzChipB];
    const FakeEngine *ea = &gEngine[KtzChipA], *eb = &gEngine[KtzChipB];
    assert(a->mismatch && (a->mismatch_mask & (1u << (0x02 - KTZ_REG_FIRST))));
    assert(a->init_restoring && !a->init_restored && !a->init_ok);
    assert(a->error == GeniErrBus && (a->error_status & GENI_M_GP_IRQ));
    assert(gKtz.last_error == GeniErrBus);
    assert(ea->model[0x02] == 0xca); /* nothing more went into the dying bus */
    assert(ea->model[0x11] == 0x37); /* but the sequence's 0x11 landed before the mismatch was even seen */
    assert(!b->init_ok && b->init_restored && b->error == KTZ_ERR_INIT_MISMATCH);
    assert(eb->model[0x02] == 0xca && eb->model[0x11] == 0x77);

    /* (b) stage 1: chip A's first compare read NACKs (transfers 0..20 snapshot, 21 the write). Chip A keeps the landed
     * 0x02=0xDA with no writeback and no compare verdict; chip B, diverted by A's failure, still restores its boot value. */
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    setBootModel();
    gEngine[KtzChipA].nack_at = (int)(KTZ_REG_COUNT + 1u);
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    a = &gKtz.chip[KtzChipA];
    b = &gKtz.chip[KtzChipB];
    ea = &gEngine[KtzChipA];
    eb = &gEngine[KtzChipB];
    assert(a->ended && a->error == GeniErrBus);
    assert(a->seq_done == 1u && !a->mismatch && !a->compared);
    assert(!a->init_ok && !a->init_restored && !a->init_restoring); /* the partial, un-restored state */
    assert(ea->model[0x02] == 0xDA);
    assert(!b->init_ok && b->init_restored && b->error == KTZ_ERR_INIT_MISMATCH);
    assert(eb->model[0x02] == 0xca);
    assert(gKtz.last_error == GeniErrBus);

    /* (c) stage 1: chip A NACKs inside the snapshot (nothing written yet anywhere): chip B still finishes its own
     * snapshot (reads capture its untouched state for the boot image), then ends without a single write - both chips
     * stay at their boot values, and B's boot image is usable by a later restore. */
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    setBootModel();
    gEngine[KtzChipA].nack_at = 0;
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    a = &gKtz.chip[KtzChipA];
    b = &gKtz.chip[KtzChipB];
    ea = &gEngine[KtzChipA];
    eb = &gEngine[KtzChipB];
    assert(a->ended && a->error == GeniErrBus && !a->init_ok && !a->init_restored && !a->init_restoring);
    assert(ea->nw == 1u); /* the NACKed register index and nothing more */
    assert(b->ended && b->error == GeniOk && !b->init_ok && !b->init_restored && !b->init_restoring);
    assert(eb->nw == 2u * KTZ_REG_COUNT); /* its snapshot reads, then no write */
    assert(b->boot_valid == 0x1fffffu);
    assert(eb->model[0x02] == 0xca && eb->model[0x11] == 0x77);
    assert(gKtz.job_failed && gKtz.last_error == GeniErrBus);

    /* (d) stage 1: chip A's verify re-read after its rollback write NACKs (transfers 0..42 + the rollback write): the
     * rewrite is unconfirmed, so init_restored stays unset while init_restoring names the interrupted writeback. */
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    setBootModel();
    gEngine[KtzChipA].hold_writes_reg = 0x02;
    gEngine[KtzChipA].nack_at = (int)(KTZ_REG_COUNT + 1u + KTZ_REG_COUNT + 1u);
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    a = &gKtz.chip[KtzChipA];
    b = &gKtz.chip[KtzChipB];
    assert(a->mismatch && a->init_restoring && !a->init_restored && !a->init_ok);
    assert(a->error == GeniErrBus);
    assert(!b->init_ok && b->init_restored);
    assert(gKtz.last_error == GeniErrBus);
}

/* bl.init restore: no snapshot, no compare - the boot values go straight back out (one write + one verify re-read per
 * table entry) and the gate re-locks until an init verifies again. Without a boot image it refuses before any traffic. */
static void test_init_restore(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    const unsigned traffic0 = gEngine[KtzChipA].nw + gEngine[KtzChipB].nw;
    assert(tb371fc_ktz_init_restore(&gKtz) == KTZ_ERR_NO_BOOT);
    assert(gKtz.job == KtzJobNone);
    assert(gEngine[KtzChipA].nw + gEngine[KtzChipB].nw == traffic0); /* nothing went out */

    runStage1Init(); /* the chips now hold 0x02=0xDA */
    newJob();
    const unsigned nw0 = gEngine[KtzChipA].nw;
    assert(tb371fc_ktz_init_restore(&gKtz) == 0);
    assert(gKtz.job == KtzJobRestore);
    runJob();
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const FakeEngine *e = &gEngine[c];
        const KtzChip *ch = &gKtz.chip[c];
        /* One rollback write + one verify re-read per table entry; no snapshot reads, and the writeback is verified. */
        assert(e->nw == nw0 + 3u * KTZ_INIT_COUNT);
        expectWire(e, nw0 + 0u, 0u, 0x11u, 0x02u, 0xca, 2u);
        expectWire(e, nw0 + 1u, 0u, 0x11u, 0x11u, 0x77, 2u);
        assert(e->model[0x02] == 0xca && e->model[0x11] == 0x77);
        assert(!ch->init_ok && ch->init_restored && !ch->init_restoring && ch->error == GeniOk);
        assert(ch->boot[0x02 - KTZ_REG_FIRST] == 0xca && ch->boot[0x11 - KTZ_REG_FIRST] == 0x77);
    }
    assert(!gKtz.job_failed && gKtz.last_error == GeniOk);
    /* The undo re-locks the gate: init_ok is clear after a restore. */
    assert(tb371fc_ktz_set_level(&gKtz, 5u) == KTZ_ERR_INIT_GATE);
    /* A verifying init opens it again - and reuses the boot image (no snapshot reads). */
    newJob();
    const unsigned nw1 = gEngine[KtzChipA].nw;
    assert(tb371fc_ktz_init_seq(&gKtz, 1u) == 0);
    runJob();
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        assert(gKtz.chip[c].init_ok);
        assert(gEngine[c].nw == nw1 + 2u + 2u * KTZ_REG_COUNT); /* two writes + compare reads, no snapshot */
    }
    assert(tb371fc_ktz_set_level(&gKtz, 5u) == 0);
    runJob();
}

/* The set-level gate: refused with KTZ_ERR_INIT_GATE before any init, after a joint rollback and again after a restore -
 * never once an init verified; a register read is never gated. */
static void test_init_gate(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    unsigned traffic = gEngine[KtzChipA].nw + gEngine[KtzChipB].nw;
    assert(tb371fc_ktz_set_level(&gKtz, 5u) == KTZ_ERR_INIT_GATE);
    assert(gKtz.job == KtzJobNone);
    assert(gEngine[KtzChipA].nw + gEngine[KtzChipB].nw == traffic); /* nothing went out */
    assert(tb371fc_ktz_read_regs(&gKtz) == 0); /* reads stay open */
    runJob();

    /* A joint rollback (chip B holds the write this time) re-locks the gate. */
    setBootModel();
    gEngine[KtzChipB].hold_writes_reg = 0x02;
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    assert(gKtz.chip[KtzChipA].init_restored && gKtz.chip[KtzChipB].init_restored);
    assert(tb371fc_ktz_set_level(&gKtz, 5u) == KTZ_ERR_INIT_GATE);

    /* A verifying init opens it. */
    gEngine[KtzChipB].hold_writes_reg = -1;
    newJob();
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    assert(gKtz.chip[KtzChipA].init_ok && gKtz.chip[KtzChipB].init_ok);
    assert(tb371fc_ktz_set_level(&gKtz, 5u) == 0);
    runJob();
}

static void test_bus_error_converges(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    /* Chip A NACKs the read of register 0x06 (its sixth step); chip B answers everything. */
    gEngine[KtzChipA].nack_at = 5;
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    assert(runJob() > 0u);
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    const KtzChip *a = &gKtz.chip[KtzChipA], *b = &gKtz.chip[KtzChipB];
    assert(a->ended && !a->read_ok && a->error == GeniErrBus);
    assert(a->error_status & GENI_M_GP_IRQ);
    assert(a->valid == 0x1fu);
    assert(a->regs[KTZ_REG_BRT_LSB - KTZ_REG_FIRST] == gEngine[KtzChipA].model[KTZ_REG_BRT_LSB]); /* 0x01..0x05 in the image */
    assert(a->regs[KTZ_REG_LAST - KTZ_REG_FIRST] == 0u); /* 0x06 and later are not */
    assert(gEngine[KtzChipA].nw == 2u * 5u + 1u); /* five reads, then the failed index and nothing more */
    assert(b->ended && b->read_ok && b->error == GeniOk && gEngine[KtzChipB].nw == 2u * KTZ_REG_COUNT);
    assert(gKtz.last_error == GeniErrBus && gKtz.errors == 1u);

    /* A chip that does not answer the BL_EN read gets nothing written (a verified init first: the gate must be open). */
    gEngine[KtzChipA].nack_at = -1;
    gEngine[KtzChipB].nack_at = -1;
    runStage1Init();
    newJob();
    gEngine[KtzChipA].nack_at = 0;
    const unsigned nwA = gEngine[KtzChipA].nw;
    const uint8_t lsbA = gEngine[KtzChipA].model[KTZ_REG_BRT_LSB], msbA = gEngine[KtzChipA].model[KTZ_REG_BRT_MSB];
    gEngine[KtzChipA].model[KTZ_REG_BL_EN] = 0x00u;
    assert(tb371fc_ktz_set_level(&gKtz, 300u) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz));
    assert(!gKtz.chip[KtzChipA].write_ok && gKtz.chip[KtzChipA].error == GeniErrBus);
    assert(gKtz.chip[KtzChipB].write_ok && gKtz.chip[KtzChipB].error == GeniOk);
    assert(gEngine[KtzChipA].nw == nwA + 1u); /* the index, which nobody acknowledged */
    assert(gEngine[KtzChipA].model[KTZ_REG_BL_EN] == 0u);
    assert(gEngine[KtzChipA].model[KTZ_REG_BRT_LSB] == lsbA && gEngine[KtzChipA].model[KTZ_REG_BRT_MSB] == msbA);
    assert(gKtz.last_error == GeniErrBus);
}

static void checkTimeout(int cancelAck, int abortAck)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    /* Chip A stops answering on its third step; chip B carries on. */
    gEngine[KtzChipA].hang_from = 2;
    gEngine[KtzChipA].cancel_ack = cancelAck;
    gEngine[KtzChipA].abort_ack = abortAck;
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    const uint32_t elapsedUs = runUntilEnded(KtzChipA);
    assert(tb371fc_ktz_busy(&gKtz)); /* chip B is still reading */
    const unsigned rounds = runJob();
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    const KtzChip *a = &gKtz.chip[KtzChipA], *b = &gKtz.chip[KtzChipB];
    assert(a->ended && !a->read_ok && a->error == GeniErrTimeout);
    assert(a->valid == 0x3u); /* registers 0x01 and 0x02 made it into the image */
    assert(b->ended && b->read_ok && b->error == GeniOk);
    assert(gKtz.last_error == GeniErrTimeout && gKtz.errors == 1u);
    assert(gEngine[KtzChipA].nw == 2u * 2u + 1u); /* two reads, the silent index, and nothing after it */
    /* Nothing was declared before the deadline, and not much later either: the step deadline, then - when the cancel is not
     * acknowledged - one full timeout_us of cancel grace before the ABORT escalation, then the acknowledgements. */
    assert(elapsedUs >= TB371FC_KTZ_XFER_TIMEOUT_US);
    assert(elapsedUs < (cancelAck ? 1u : 2u) * TB371FC_KTZ_XFER_TIMEOUT_US + 10000u);
    assert(rounds > 0u);
    assert(gEngine[KtzChipA].ctrl_seen & GENI_CMD_CTRL_CANCEL);
    if (cancelAck) {
        assert(!(gEngine[KtzChipA].ctrl_seen & GENI_CMD_CTRL_ABORT)); /* the cancel was enough */
    } else {
        assert(gEngine[KtzChipA].ctrl_seen & GENI_CMD_CTRL_ABORT); /* unacknowledged cancel escalates */
    }
    /* The pair is reusable: chip B still reads, chip A times out again instead of blocking it. */
    newJob();
    gEngine[KtzChipA].hang_from = 0;
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.chip[KtzChipB].read_ok && gKtz.chip[KtzChipA].error == GeniErrTimeout);
}

static void test_timeout_converges(void)
{
    checkTimeout(1, 1);
    checkTimeout(0, 1);
    checkTimeout(0, 0); /* an abort nobody acknowledges still ends the transfer */
}

/* A cancel whose acknowledgement is slower than one poll period gets a full timeout_us of grace: the ack arriving on the second
 * poll after the cancel is taken and no ABORT escalation is written. */
static void test_cancel_grace_before_abort(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    gEngine[KtzChipA].hang_from = 2;
    gEngine[KtzChipA].cancel_ack = 1;
    gEngine[KtzChipA].cancel_ack_polls = 1u; /* the first poll after the CANCEL stays clean, the second one acks */
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    const KtzChip *a = &gKtz.chip[KtzChipA];
    assert(a->ended && !a->read_ok && a->error == GeniErrTimeout);
    assert(gEngine[KtzChipA].ctrl_seen & GENI_CMD_CTRL_CANCEL);
    assert(!(gEngine[KtzChipA].ctrl_seen & GENI_CMD_CTRL_ABORT)); /* the late ack was in time: no escalation */
    assert(gKtz.last_error == GeniErrTimeout);
    assert(gKtz.chip[KtzChipB].read_ok && gEngine[KtzChipB].nw == 2u * KTZ_REG_COUNT);
}

/* A start while a job runs fails atomically: -1, and neither the running job's fields nor either engine's step or wire history
 * change - the loser of the claim must not reset the winner's progress. */
static void test_job_start_rejected_leaves_state(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    runStage1Init(); /* the gate */
    gEngine[KtzChipA].model[KTZ_REG_BL_EN] = 0xffu;
    gEngine[KtzChipB].model[KTZ_REG_BL_EN] = 0xffu;
    assert(tb371fc_ktz_set_level(&gKtz, 100u) == 0);
    /* Pump until both engines are past their first step, so a reset would be visible. */
    for (unsigned i = 0u; i < 10u && gKtz.chip[KtzChipA].step == 0u && gKtz.chip[KtzChipB].step == 0u; ++i) {
        assert(tb371fc_ktz_pump(&gKtz, gNow) == 1);
        gNow += 1000u;
    }
    const unsigned nwA = gEngine[KtzChipA].nw, nwB = gEngine[KtzChipB].nw;
    const uint8_t stepA = gKtz.chip[KtzChipA].step, stepB = gKtz.chip[KtzChipB].step;
    assert(stepA > 0u || stepB > 0u);

    assert(tb371fc_ktz_read_regs(&gKtz) == -1);
    assert(tb371fc_ktz_set_level(&gKtz, 7u) == -1);
    assert(tb371fc_ktz_init_seq(&gKtz, 1u) == -1);
    assert(tb371fc_ktz_init_restore(&gKtz) == -1);
    assert(gKtz.job == KtzJobSetLevel && gKtz.level == 100u); /* not clobbered with the rejected job or level */
    assert(!gKtz.job_failed);
    assert(gKtz.chip[KtzChipA].step == stepA && gKtz.chip[KtzChipB].step == stepB);
    assert(gEngine[KtzChipA].nw == nwA && gEngine[KtzChipB].nw == nwB);

    runJob();
    assert(!tb371fc_ktz_busy(&gKtz) && gKtz.job == KtzJobNone);
    assert(gKtz.chip[KtzChipA].write_ok && gKtz.chip[KtzChipB].write_ok && !gKtz.job_failed);
    assert(gKtz.last_error == GeniOk);
}

/* BL_EN read-back boundaries: all six current-sink enables clear (0x00) means the chip is unpowered or never brought up (the
 * tb371-backlight GPIO stage holds the shared HWEN low at its level 0) - nothing more goes out and the chip fails the job with
 * KTZ_ERR_BL_SINKS_OFF; one sink set turns bit 6 on; bit 6 already set is left alone and the brightness still written. */
static void test_bl_en_readback_boundaries(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    runStage1Init(); /* the gate */
    gEngine[KtzChipA].model[KTZ_REG_BL_EN] = 0x00u;
    gEngine[KtzChipB].model[KTZ_REG_BL_EN] = 0x01u;
    const unsigned nwA0 = gEngine[KtzChipA].nw;
    const uint8_t lsbA = gEngine[KtzChipA].model[KTZ_REG_BRT_LSB], msbA = gEngine[KtzChipA].model[KTZ_REG_BRT_MSB];
    assert(tb371fc_ktz_set_level(&gKtz, 100u) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz));
    const KtzChip *a = &gKtz.chip[KtzChipA], *b = &gKtz.chip[KtzChipB];
    const FakeEngine *ea = &gEngine[KtzChipA], *eb = &gEngine[KtzChipB];
    /* Chip A: the BL_EN read answered 0x00 and nothing else went out. */
    assert(a->ended && !a->write_ok && a->error == KTZ_ERR_BL_SINKS_OFF);
    assert(ea->nw == nwA0 + 2u); /* the register index, the chip's 0x00 answer, and nothing after it */
    expectWire(ea, nwA0 + 0u, 0u, 0x11u, KTZ_REG_BL_EN, 0u, 1u);
    expectWire(ea, nwA0 + 1u, 1u, 0x11u, 0x00u, 0u, 1u);
    assert(ea->model[KTZ_REG_BL_EN] == 0x00u);
    assert(ea->model[KTZ_REG_BRT_LSB] == lsbA && ea->model[KTZ_REG_BRT_MSB] == msbA);
    /* Chip B read 0x01: its single sink stays and bit 6 goes on top, then the pair. */
    assert(b->ended && b->write_ok && b->error == GeniOk);
    assert(eb->model[KTZ_REG_BL_EN] == 0x41u);
    assert(gKtz.job_failed && gKtz.last_error == KTZ_ERR_BL_SINKS_OFF);

    /* Bit 6 already set (whatever the sinks do): read, left alone, brightness pair still written. */
    newJob();
    gEngine[KtzChipA].model[KTZ_REG_BL_EN] = 0x40u;
    assert(tb371fc_ktz_set_level(&gKtz, 8u) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz));
    assert(gKtz.chip[KtzChipA].write_ok && gKtz.chip[KtzChipB].write_ok);
    assert(ea->model[KTZ_REG_BL_EN] == 0x40u); /* never written when bit 6 was already set */
    assert(ea->model[KTZ_REG_BRT_LSB] == 0u && ea->model[KTZ_REG_BRT_MSB] == 0x02u); /* 8 -> brightness 16 */
    assert(gKtz.last_error == GeniOk);
}

static void test_unusable_engine(void)
{
    /* SE11 still runs other firmware: the pair comes up with chip A alone, and B is never touched. */
    assert(initPair(GENI_PROTO_I2C, 1u) == 1u); /* protocol 1 is not GENI_PROTO_I2C */
    assert(gKtz.chip[KtzChipA].ready && !gKtz.chip[KtzChipB].ready);
    const unsigned writesB = gEngine[KtzChipB].writes;
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    assert(runJob() > 0u);
    assert(!tb371fc_ktz_busy(&gKtz));
    assert(gKtz.chip[KtzChipA].read_ok && gKtz.chip[KtzChipA].error == GeniOk);
    assert(!gKtz.chip[KtzChipB].read_ok && gKtz.chip[KtzChipB].ended);
    assert(gKtz.chip[KtzChipB].error == KTZ_ERR_NO_ENGINE && gKtz.last_error == KTZ_ERR_NO_ENGINE);
    assert(gEngine[KtzChipB].writes == writesB && gEngine[KtzChipB].nw == 0u);

    /* An init job is judged jointly: with chip B unreachable, chip A ends after its snapshot without writing a byte (the
     * half-screens must not sit in different dimming modes), and the gate then refuses set-level. */
    setBootModel();
    newJob();
    const unsigned nwA0 = gEngine[KtzChipA].nw;
    assert(tb371fc_ktz_init_seq(&gKtz, 0u) == 0);
    runJob();
    assert(!tb371fc_ktz_busy(&gKtz));
    const KtzChip *a = &gKtz.chip[KtzChipA];
    assert(a->ended && !a->init_ok && !a->init_restored && !a->init_restoring && a->error == GeniOk);
    /* its snapshot reads (untouched state, kept as the boot image), then nothing */
    assert(gEngine[KtzChipA].nw == nwA0 + 2u * KTZ_REG_COUNT);
    assert(a->boot_valid == 0x1fffffu && a->boot[0x02 - KTZ_REG_FIRST] == 0xca);
    assert(gEngine[KtzChipA].model[0x02] == 0xca); /* untouched */
    assert(gEngine[KtzChipB].writes == writesB);
    assert(gKtz.job_failed && gKtz.last_error == KTZ_ERR_NO_ENGINE);
    assert(tb371fc_ktz_set_level(&gKtz, 8u) == KTZ_ERR_INIT_GATE);

    /* Should a job ever reach an engine geni_i2c_prepare rejected, it ends there without one register access. */
    const unsigned accessB = gEngine[KtzChipB].reads + gEngine[KtzChipB].writes;
    assert(tb371fc_ktz_read_regs(&gKtz) == 0);
    gKtz.chip[KtzChipB].ended = 0;
    assert(tb371fc_ktz_pump(&gKtz, gNow) == 1);
    assert(gKtz.chip[KtzChipB].ended && gKtz.chip[KtzChipB].error == KTZ_ERR_NO_ENGINE);
    assert(gEngine[KtzChipB].reads + gEngine[KtzChipB].writes == accessB);
    runJob();
    assert(gKtz.chip[KtzChipA].read_ok && gKtz.last_error == KTZ_ERR_NO_ENGINE);
}

static void test_nothing_runs_before_a_job(void)
{
    assert(initPair(GENI_PROTO_I2C, GENI_PROTO_I2C) == 3u);
    const unsigned nw = gEngine[KtzChipA].nw + gEngine[KtzChipB].nw;
    assert(!tb371fc_ktz_busy(&gKtz));
    assert(tb371fc_ktz_pump(&gKtz, gNow) == 0);
    assert(tb371fc_ktz_pump(&gKtz, gNow + 1000u) == 0);
    assert(gEngine[KtzChipA].nw + gEngine[KtzChipB].nw == nw);
    assert(gKtz.last_error == GeniOk && gKtz.level == 0u);
}

int main(void)
{
    test_board_constants();
    test_brightness_conversion_and_byte_order();
    test_set_level_wire_sequence();
    test_level_clamp();
    test_read_regs_sequence_and_parsing();
    test_init_seq_wire_and_boot_image();
    test_init_joint_rollback();
    test_init_bus_error_states();
    test_init_restore();
    test_init_gate();
    test_bus_error_converges();
    test_timeout_converges();
    test_cancel_grace_before_abort();
    test_job_start_rejected_leaves_state();
    test_bl_en_readback_boundaries();
    test_unusable_engine();
    test_nothing_runs_before_a_job();
    puts("TB371FC_KTZ8866_TEST_PASS");
    return 0;
}
