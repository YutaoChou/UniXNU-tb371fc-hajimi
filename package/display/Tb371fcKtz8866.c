/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Tb371fcKtz8866.h"

/* The stock TB371FC backlight init, in the vendor probe order minus BL_ENABLE (see Tb371fcKtz8866.h for the full provenance). */
const uint8_t ktz_init_seq[KTZ_INIT_COUNT][2] = {
    {0x03u, 0xEDu}, /* BL_CFG2: current ramp + PWM hysteresis, ktz8866a.c:350 */
    {0x02u, 0xFAu}, /* BL_CFG1: OVP=40V, linear dimming, PWM disabled - the dimming-source bits the boot loader left at 0xCA, ktz8866a.c:351 */
    {0x14u, 0xAAu}, /* BL_DIMMING: on/off ramp 512 ms, ktz8866a.c:352 */
    {0x11u, 0x37u}, /* BL_OPTION2: 4.7 uH inductor, 2.5 A limit, ktz8866a.c:353 */
    {0x15u, 0xADu}, /* FULL_CURRENT: 22 mA per channel, ktz8866a.c:354 */
};

/* The steps of an init job on one chip: 21 snapshot reads, 5 sequence writes, 21 compare reads, then up to 5 rollback writes. */
enum {KtzInitWriteBase = KTZ_REG_COUNT, KtzInitVfyBase = KtzInitWriteBase + KTZ_INIT_COUNT,
      KtzInitRollBase = KtzInitVfyBase + KTZ_REG_COUNT, KtzInitEnd = KtzInitRollBase + KTZ_INIT_COUNT};

/* The steps of a set-level job on one chip. */
enum {KtzStepReadBlEn = 0, KtzStepWriteBlEn, KtzStepWriteLsb, KtzStepWriteMsb, KtzStepCount};

static void fail(Tb371fcKtz8866 *k, KtzChip *ch, int error, uint32_t status)
{
    ch->error = (int8_t)error;
    ch->error_status = status;
    ch->ended = 1;
    k->job_failed = 1;
    k->last_error = (int8_t)error;
}

/* The compare at the end of an init job: every register the sequence wrote must have read back the written value (and the
 * snapshot must be whole, since the rollback writes reach for it). Returns 1 when the chip is done and well. */
static int init_verified(Tb371fcKtz8866 *k, KtzChip *ch)
{
    unsigned bad = 0;
    if (ch->boot_valid != ((1u << KTZ_REG_COUNT) - 1u)) ++bad;
    for (unsigned i = 0; i < KTZ_INIT_COUNT; ++i) {
        const unsigned r = ktz_init_seq[i][0] - KTZ_REG_FIRST;
        if (!(ch->valid & (1u << r)) || ch->regs[r] != ktz_init_seq[i][1]) ++bad;
    }
    if (bad == 0u) {
        ch->init_ok = 1;
        return 1;
    }
    /* The failure marks the job like fail() would, minus ended: the rollback writes follow right here. */
    ch->init_restored = 1;
    ch->error = KTZ_ERR_INIT_MISMATCH;
    k->job_failed = 1;
    k->last_error = KTZ_ERR_INIT_MISMATCH;
    return 0;
}

/* A transfer ended well: keep what it read and move on. Writes are not folded into the register image; only a read fills it. */
static void step_done(Tb371fcKtz8866 *k, KtzChip *ch)
{
    if (k->job == KtzJobReadRegs) {
        ch->regs[ch->step] = ch->bus.data;
        ch->valid |= 1u << ch->step;
    } else if (k->job == KtzJobInit) {
        if (ch->step < KtzInitWriteBase) {
            ch->boot[ch->step] = ch->bus.data;
            ch->boot_valid |= 1u << ch->step;
        } else if (ch->step >= KtzInitVfyBase && ch->step < KtzInitRollBase) {
            const unsigned r = ch->step - KtzInitVfyBase;
            ch->regs[r] = ch->bus.data;
            ch->valid |= 1u << r;
        }
        /* the sequence writes (21..25) and rollback writes (47..51) fill nothing */
    } else if (ch->step == KtzStepReadBlEn) {
        ch->bl_en = ch->bus.data;
        ch->regs[KTZ_REG_BL_EN - KTZ_REG_FIRST] = ch->bus.data;
        ch->valid |= 1u << (KTZ_REG_BL_EN - KTZ_REG_FIRST);
    }
    ++ch->step;
}

/* Starts the chip's next transfer, or ends the chip's part of the job. Nothing waits: the data goes in when the engine asks. */
static void start_step(Tb371fcKtz8866 *k, KtzChip *ch, uint32_t now_us)
{
    int rc = 0;
    if (!ch->ready) {
        fail(k, ch, KTZ_ERR_NO_ENGINE, 0);
        return;
    }
    if (k->job == KtzJobReadRegs) {
        if (ch->step >= KTZ_REG_COUNT) {
            ch->read_ok = 1;
            ch->ended = 1;
            return;
        }
        rc = geni_i2c_start_read(&ch->bus, (uint8_t)(KTZ_REG_FIRST + ch->step));
    } else if (k->job == KtzJobInit) {
        if (ch->step >= KtzInitRollBase) {
            /* The compare runs once, on arrival at the rollback base: a clean sequence ends the chip's job here, a mismatched
             * one falls through into rewriting the boot values over it, step by step. */
            if (ch->step == KtzInitRollBase && init_verified(k, ch)) {
                ch->ended = 1;
                return;
            }
            const unsigned i = ch->step - KtzInitRollBase;
            if (i >= KTZ_INIT_COUNT) {
                ch->ended = 1;
                return;
            }
            rc = geni_i2c_start_write(&ch->bus, ktz_init_seq[i][0], ch->boot[ktz_init_seq[i][0] - KTZ_REG_FIRST]);
        } else if (ch->step >= KtzInitVfyBase) {
            rc = geni_i2c_start_read(&ch->bus, (uint8_t)(KTZ_REG_FIRST + ch->step - KtzInitVfyBase));
        } else if (ch->step >= KtzInitWriteBase) {
            const uint8_t *e = ktz_init_seq[ch->step - KtzInitWriteBase];
            rc = geni_i2c_start_write(&ch->bus, e[0], e[1]);
        } else {
            rc = geni_i2c_start_read(&ch->bus, (uint8_t)(KTZ_REG_FIRST + ch->step));
        }
    } else {
        const uint16_t brightness = ktz_brightness(k->level);
        /* BL_EN stays as it is when bit 6 is already set: read-modify-write only when the read showed it clear. When the read
         * showed all six current-sink enables clear the chip is unpowered or never brought up (e.g. the tb371-backlight GPIO
         * stage holds the shared HWEN low at its level 0), so bit 6 is not lit into it alone and the chip fails the job. */
        if (ch->step == KtzStepWriteBlEn) {
            if (ch->bl_en & KTZ_BL_EN_BIT) ch->step = KtzStepWriteLsb;
            else if (!(ch->bl_en & KTZ_BL_EN_SINKS_MASK)) {
                fail(k, ch, KTZ_ERR_BL_SINKS_OFF, 0);
                return;
            }
        }
        switch (ch->step) {
        case KtzStepReadBlEn:
            rc = geni_i2c_start_read(&ch->bus, KTZ_REG_BL_EN);
            break;
        case KtzStepWriteBlEn:
            rc = geni_i2c_start_write(&ch->bus, KTZ_REG_BL_EN, (uint8_t)(ch->bl_en | KTZ_BL_EN_BIT));
            break;
        case KtzStepWriteLsb:
            rc = geni_i2c_start_write(&ch->bus, KTZ_REG_BRT_LSB, (uint8_t)(brightness & 7u));
            break;
        case KtzStepWriteMsb:
            rc = geni_i2c_start_write(&ch->bus, KTZ_REG_BRT_MSB, (uint8_t)(brightness >> 3));
            break;
        default:
            ch->write_ok = 1;
            ch->ended = 1;
            return;
        }
    }
    if (rc) {
        fail(k, ch, GeniErrBusy, 0);
        return;
    }
    ch->step_started_us = now_us;
}

static int start_job(Tb371fcKtz8866 *k, unsigned job, unsigned level)
{
    /* The job slot is claimed atomically: two concurrent starts (bl.level on the USB debug thread while the boot probe runs)
     * can both pass a check-then-set, and the loser would then reset the winner's per-chip progress below. The loser of this
     * compare-exchange returns -1 without touching anything. */
    uint8_t expected = KtzJobNone;
    if (!__atomic_compare_exchange_n(&k->job, &expected, (uint8_t)job, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return -1;
    k->level = (uint16_t)level;
    k->job_failed = 0;
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        KtzChip *ch = &k->chip[c];
        ch->step = 0;
        ch->write_ok = 0;
        ch->error = ch->ready ? GeniOk : KTZ_ERR_NO_ENGINE;
        ch->error_status = 0;
        ch->ended = (uint8_t)!ch->ready;
        if (job == KtzJobReadRegs) {
            ch->read_ok = 0;
            ch->valid = 0;
        }
        if (job == KtzJobInit) {
            ch->valid = 0;
            ch->boot_valid = 0;
            ch->init_ok = 0;
            ch->init_restored = 0;
        }
        if (!ch->ready) {
            k->job_failed = 1;
            k->last_error = KTZ_ERR_NO_ENGINE;
        }
    }
    return 0;
}

unsigned tb371fc_ktz_init(Tb371fcKtz8866 *k, const GeniIo io[KtzChipCount], const uint8_t address[KtzChipCount],
                          uint32_t timeout_us)
{
    for (unsigned i = 0; i < sizeof *k; ++i) ((uint8_t *)k)[i] = 0;
    unsigned ready = 0;
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        KtzChip *ch = &k->chip[c];
        ch->ended = 1;
        ch->error = KTZ_ERR_NO_ENGINE;
        if (geni_i2c_prepare(&ch->bus, &io[c], address[c], &ch->config) == 0) {
            ch->ready = 1;
            ch->error = GeniOk;
            ready |= 1u << c;
        }
    }
    k->timeout_us = timeout_us;
    return ready;
}

int tb371fc_ktz_read_regs(Tb371fcKtz8866 *k)
{
    return start_job(k, KtzJobReadRegs, 0);
}

int tb371fc_ktz_set_level(Tb371fcKtz8866 *k, unsigned level)
{
    return start_job(k, KtzJobSetLevel, level > KTZ_LEVEL_MAX ? KTZ_LEVEL_MAX : level);
}

int tb371fc_ktz_init_seq(Tb371fcKtz8866 *k)
{
    return start_job(k, KtzJobInit, 0);
}

int tb371fc_ktz_pump(Tb371fcKtz8866 *k, uint32_t now_us)
{
    if (k->job == KtzJobNone) return 0;
    unsigned running = 0;
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        KtzChip *ch = &k->chip[c];
        if (ch->ended) continue;
        if (geni_i2c_busy(&ch->bus)) {
            int state = geni_i2c_poll(&ch->bus);
            /* Past the deadline: cancel, then abort, as the engine documents; the polls after that deliver the acknowledgements.
             * A cancel in flight restarts the deadline at itself: its acknowledgement can be slower than one poll period, so it
             * gets a full timeout_us before the ABORT escalation. */
            const uint32_t deadline = (ch->bus.phase == GeniCancelling || ch->bus.phase == GeniAborting)
                                          ? ch->cancel_started_us
                                          : ch->step_started_us;
            if (state == GeniPending && (uint32_t)(now_us - deadline) >= k->timeout_us) {
                state = geni_i2c_timeout(&ch->bus);
                if (ch->bus.phase == GeniCancelling) ch->cancel_started_us = now_us;
            }
            if (state == GeniPending) {
                running = 1;
                continue;
            }
            if (state == GeniDone) {
                k->transfers++;
                step_done(k, ch);
            } else {
                k->errors++;
                fail(k, ch, ch->bus.error, ch->bus.error_status);
                continue;
            }
        }
        start_step(k, ch, now_us);
        running |= (unsigned)!ch->ended;
    }
    if (running) return 1;
    k->job = KtzJobNone;
    if (!k->job_failed) k->last_error = GeniOk;
    return 0;
}
