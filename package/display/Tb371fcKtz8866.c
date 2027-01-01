/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <stdbool.h>
#include "Tb371fcKtz8866.h"

/* The TB371FC-aligned init entries, in the stock probe order: bl.init (stage 1) writes entry 0 only, bl.init full adds entry 1.
 * Tb371fcKtz8866.h carries the provenance and why these two are the only writes. */
const uint8_t ktz_init_seq[KTZ_INIT_COUNT][2] = {
    {0x02u, 0xDAu}, /* BL_CFG1: the stock kernel's ktz8866_bl_cfg1_value() for this machine's spinel BOE NT36532 DSC panel; the boot loader left 0xCA - exactly bit 4 differs */
    {0x11u, 0x37u}, /* BL_OPTION2: 4.7 uH inductor, 2.5 A current limit, agreed by all TB371FC stock trees; the boot loader left 0x77 - bit 6 differs */
};

/* The steps of an init job on one chip: 21 snapshot reads (registers an earlier job of this boot already snapshotted are
 * skipped), up to 2 sequence writes (stage 1: entry 0 only), 21 compare reads, then - only once the joint verdict is in - up
 * to 2 rollback writes and up to 2 verify re-reads. A restore job starts directly at the rollback base. The geometry is fixed
 * by KTZ_INIT_COUNT for both stages: skipped entries simply start no transfer. */
enum {KtzInitWriteBase = KTZ_REG_COUNT, KtzInitVfyBase = KtzInitWriteBase + KTZ_INIT_COUNT,
      KtzInitRollBase = KtzInitVfyBase + KTZ_REG_COUNT, KtzInitRollVfyBase = KtzInitRollBase + KTZ_INIT_COUNT,
      KtzInitEnd = KtzInitRollVfyBase + KTZ_INIT_COUNT};

/* The steps of a set-level job on one chip. */
enum {KtzStepReadBlEn = 0, KtzStepWriteBlEn, KtzStepWriteLsb, KtzStepWriteMsb, KtzStepCount};

static KtzChip *partner(Tb371fcKtz8866 *k, const KtzChip *ch)
{
    return &k->chip[ch == &k->chip[KtzChipA] ? KtzChipB : KtzChipA];
}

/* How many ktz_init_seq entries the running job writes, rolls back and verifies: a restore job covers the whole table, a full
 * init both entries, a stage-1 init entry 0 only. */
static unsigned jobCount(const Tb371fcKtz8866 *k)
{
    if (k->job == KtzJobRestore) return KTZ_INIT_COUNT;
    return k->full ? KTZ_INIT_COUNT : KTZ_INIT_STAGE1;
}

static void fail(Tb371fcKtz8866 *k, KtzChip *ch, int error, uint32_t status)
{
    ch->error = (int8_t)error;
    ch->error_status = status;
    ch->ended = 1;
    k->job_failed = 1;
    k->last_error = (int8_t)error;
    /* An init job is judged jointly: once one chip fails, the other must not carry the sequence on (the two half-screens
     * never sit in different dimming modes). Its next start_step reacts - ending it untouched while no sequence byte has
     * landed, diverting it into rewriting its boot values once they have. */
    if (k->job == KtzJobInit) {
        KtzChip *o = partner(k, ch);
        if (!o->ended) o->abort_seq = 1;
    }
}

/* One chip's own compare verdict: every register this job wrote must have read back the written value. The verdict counts
 * for nothing on its own - no chip is failed and no error recorded here - it only feeds jointDecide. */
static void compareOwn(Tb371fcKtz8866 *k, KtzChip *ch)
{
    ch->compared = 1;
    for (unsigned i = 0; i < jobCount(k); ++i) {
        const unsigned r = ktz_init_seq[i][0] - KTZ_REG_FIRST;
        if (!(ch->valid & (1u << r)) || ch->regs[r] != ktz_init_seq[i][1]) {
            ch->mismatch = 1;
            ch->mismatch_mask |= 1u << r;
        }
    }
}

/* The joint verdict, taken once both chips' compares are resolved (compared, or ended without one): both clean ends the job
 * verified on both; anything else sends both chips that still hold sequence writes into rewriting their boot values. Chips
 * already ended or rolling back are left alone - a re-entry must not rewind a writeback in progress. */
static void jointDecide(Tb371fcKtz8866 *k)
{
    const bool bad = k->chip[KtzChipA].mismatch || k->chip[KtzChipB].mismatch ||
                     k->chip[KtzChipA].rollback || k->chip[KtzChipB].rollback ||
                     k->chip[KtzChipA].abort_seq || k->chip[KtzChipB].abort_seq;
    if (!bad) {
        for (unsigned c = 0; c < KtzChipCount; ++c) {
            k->chip[c].init_ok = 1;
            k->chip[c].ended = 1;
        }
        return;
    }
    k->job_failed = 1;
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        KtzChip *ch = &k->chip[c];
        if (ch->ended || ch->rollback) continue;
        ch->rollback = 1;
        ch->init_restoring = 1; /* the "writeback running" state: init_restored waits for the verified end */
        ch->compared = 1;
        ch->step = KtzInitRollBase;
    }
}

/* The end of the rollback phases: the verify re-reads say whether the boot values really stick - only then is init_restored
 * set. This is also where the mismatch error is finally recorded; a bus code already sitting on a chip (a chip that failed is
 * ended and never reaches here) is never overwritten by it. */
static void endRollback(Tb371fcKtz8866 *k, KtzChip *ch)
{
    unsigned bad = 0, covered = 0;
    for (unsigned i = 0; i < jobCount(k); ++i) {
        const unsigned r = ktz_init_seq[i][0] - KTZ_REG_FIRST;
        if (!(ch->boot_valid & (1u << r))) continue; /* never snapshotted: never rewritten, nothing to verify */
        ++covered;
        if (!(ch->valid & (1u << r)) || ch->regs[r] != ch->boot[r]) ++bad;
    }
    if (covered == 0u) {
        ch->error = KTZ_ERR_NO_BOOT; /* a restore job on a chip that never snapshotted any table register */
    } else if (bad == 0u) {
        ch->init_restored = 1;
        ch->init_restoring = 0; /* the writeback is done and verified: no longer "in progress" */
    }
    if (bad != 0u || covered == 0u || k->job == KtzJobInit) {
        /* An init job whose verdict was "rewrite" failed as a whole even when the rewrite itself verified; a restore whose
         * rewrite did not stick fails the same way. */
        k->job_failed = 1;
        if (ch->error == GeniOk) ch->error = (covered == 0u) ? KTZ_ERR_NO_BOOT : KTZ_ERR_INIT_MISMATCH;
        if (k->last_error == GeniOk) k->last_error = ch->error;
    }
    ch->ended = 1;
}

/* A transfer ended well: keep what it read and move on. Writes are not folded into the register image; only a read fills it. */
static void step_done(Tb371fcKtz8866 *k, KtzChip *ch)
{
    if (k->job == KtzJobReadRegs) {
        ch->regs[ch->step] = ch->bus.data;
        ch->valid |= 1u << ch->step;
    } else if (k->job == KtzJobInit || k->job == KtzJobRestore) {
        if (ch->step < KtzInitWriteBase) {
            ch->boot[ch->step] = ch->bus.data;
            ch->boot_valid |= 1u << ch->step;
        } else if (ch->step < KtzInitVfyBase) {
            ++ch->seq_done; /* a sequence write landed; the register image stays read-only */
        } else if (ch->step < KtzInitRollBase) {
            const unsigned r = ch->step - KtzInitVfyBase;
            ch->regs[r] = ch->bus.data;
            ch->valid |= 1u << r;
        } else if (ch->step >= KtzInitRollVfyBase) {
            /* the verify re-reads walk the table entries, not the sequential register map: entry i reads register
             * ktz_init_seq[i][0], and its answer belongs at regs[register - KTZ_REG_FIRST] */
            const unsigned r = ktz_init_seq[ch->step - KtzInitRollVfyBase][0] - KTZ_REG_FIRST;
            ch->regs[r] = ch->bus.data;
            ch->valid |= 1u << r;
        }
        /* the rollback writes (KtzInitRollBase..KtzInitRollVfyBase-1) fill nothing */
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
    } else if (k->job == KtzJobInit || k->job == KtzJobRestore) {
        for (;;) {
            if (ch->step >= KtzInitEnd) {
                endRollback(k, ch);
                return;
            }
            if (ch->abort_seq && !ch->rollback && ch->step >= KtzInitWriteBase) {
                /* The partner failed this init job: no sequence byte may land here on its own. Snapshot reads finish
                 * first - they capture this chip's (still untouched) state for the boot image - then, with no sequence
                 * byte written yet, the chip ends exactly at its boot values; otherwise it rewrites them. */
                if (ch->seq_done == 0u) {
                    ch->ended = 1;
                    return;
                }
                ch->rollback = 1;
                ch->init_restoring = 1;
                ch->compared = 1;
                ch->step = KtzInitRollBase;
                continue;
            }
            if (k->job == KtzJobInit && ch->step == KtzInitRollBase && !ch->rollback) {
                if (!ch->compared) compareOwn(k, ch);
                /* The verdict is joint: hold here until the partner's compare is resolved too. */
                const KtzChip *o = partner(k, ch);
                if (!o->compared && !o->ended) return;
                jointDecide(k);
                if (ch->ended) return; /* both verified */
                continue;
            }
            if (ch->step >= KtzInitRollVfyBase) {
                const unsigned i = ch->step - KtzInitRollVfyBase;
                if (i >= jobCount(k) || !(ch->boot_valid & (1u << (ktz_init_seq[i][0] - KTZ_REG_FIRST)))) {
                    ++ch->step;
                    continue;
                }
                rc = geni_i2c_start_read(&ch->bus, ktz_init_seq[i][0]);
                break;
            }
            if (ch->step >= KtzInitRollBase) {
                const unsigned i = ch->step - KtzInitRollBase;
                if (i >= jobCount(k) || !(ch->boot_valid & (1u << (ktz_init_seq[i][0] - KTZ_REG_FIRST)))) {
                    ++ch->step;
                    continue;
                }
                rc = geni_i2c_start_write(&ch->bus, ktz_init_seq[i][0], ch->boot[ktz_init_seq[i][0] - KTZ_REG_FIRST]);
                break;
            }
            if (ch->step >= KtzInitVfyBase) {
                rc = geni_i2c_start_read(&ch->bus, (uint8_t)(KTZ_REG_FIRST + ch->step - KtzInitVfyBase));
                break;
            }
            if (ch->step >= KtzInitWriteBase) {
                const unsigned i = ch->step - KtzInitWriteBase;
                if (i >= jobCount(k)) { /* a stage-1 job skips the second entry without a transfer */
                    ++ch->step;
                    continue;
                }
                rc = geni_i2c_start_write(&ch->bus, ktz_init_seq[i][0], ktz_init_seq[i][1]);
                break;
            }
            /* Snapshot: registers a previous init job of this boot already captured are skipped - re-reading them would
             * mistake a chip this driver already changed for the boot loader's state. */
            if (ch->boot_valid & (1u << ch->step)) {
                ++ch->step;
                continue;
            }
            rc = geni_i2c_start_read(&ch->bus, (uint8_t)(KTZ_REG_FIRST + ch->step));
            break;
        }
    } else {
        const uint16_t brightness = ktz_brightness(k->level);
        /* Match the mainline ktz8866 driver: brightness 0 clears BL_EN bit 6 (backlight off), brightness > 0 sets it
         * again. The six current-sink enables stay as the boot loader left them; when all six read clear the chip is
         * unpowered or never brought up, so bit 6 is not lit into it alone and the chip fails the job. */
        const bool wantOn = brightness > 0u;
        const uint8_t wantBlEn = wantOn ? (uint8_t)(ch->bl_en | KTZ_BL_EN_BIT)
                                        : (uint8_t)(ch->bl_en & ~KTZ_BL_EN_BIT);
        if (ch->step == KtzStepWriteBlEn) {
            if (wantBlEn == ch->bl_en) ch->step = KtzStepWriteLsb;
            else if (wantOn && !(ch->bl_en & KTZ_BL_EN_SINKS_MASK)) {
                fail(k, ch, KTZ_ERR_BL_SINKS_OFF, 0);
                return;
            }
        }
        switch (ch->step) {
        case KtzStepReadBlEn:
            rc = geni_i2c_start_read(&ch->bus, KTZ_REG_BL_EN);
            break;
        case KtzStepWriteBlEn:
            rc = geni_i2c_start_write(&ch->bus, KTZ_REG_BL_EN, wantBlEn);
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

static int start_job(Tb371fcKtz8866 *k, unsigned job, unsigned level, unsigned full)
{
    /* The job slot is claimed atomically: two concurrent starts (bl.level on the USB debug thread while the boot probe runs)
     * can both pass a check-then-set, and the loser would then reset the winner's per-chip progress below. The loser of this
     * compare-exchange returns -1 without touching anything. */
    uint8_t expected = KtzJobNone;
    if (!__atomic_compare_exchange_n(&k->job, &expected, (uint8_t)job, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return -1;
    k->level = (uint16_t)level;
    k->full = (uint8_t)(full ? 1u : 0u);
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
            /* boot[] and boot_valid deliberately survive: the first init job of this boot captured the boot loader's state,
             * and a rerun (forced bl.init, bl.init full) must keep it - re-snapshotting would record a chip this driver
             * already changed as "boot values" and a later restore would then restore the experiment, not the boot. */
            ch->init_ok = 0;
            ch->init_restored = 0;
            ch->init_restoring = 0;
            ch->mismatch = 0;
            ch->mismatch_mask = 0;
            ch->seq_done = 0;
            ch->rollback = 0;
            ch->compared = 0;
            ch->abort_seq = 0;
        }
        if (job == KtzJobRestore) {
            ch->valid = 0;
            ch->init_ok = 0;
            ch->init_restored = 0;
            ch->init_restoring = 1;
            ch->mismatch = 0;
            ch->mismatch_mask = 0;
            ch->seq_done = 0;
            ch->rollback = 1;
            ch->compared = 1;
            ch->abort_seq = 0;
            ch->step = KtzInitRollBase; /* no snapshot, no compare: straight to the boot-value rewrite + verify tail */
        }
        if (!ch->ready) {
            k->job_failed = 1;
            k->last_error = KTZ_ERR_NO_ENGINE;
            if (job == KtzJobInit) partner(k, ch)->abort_seq = 1;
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
    return start_job(k, KtzJobReadRegs, 0, 0);
}

int tb371fc_ktz_set_level(Tb371fcKtz8866 *k, unsigned level)
{
    /* A chip that has not verified an init job may still be dimming from its PWM input: the brightness writes would be
     * accepted and the LED current would not follow. Refuse with a code of its own until every ready chip has init_ok -
     * run tb371fc_ktz_init_seq; after bl.init restore, init must verify again first. */
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        if (k->chip[c].ready && !k->chip[c].init_ok) return KTZ_ERR_INIT_GATE;
    }
    return start_job(k, KtzJobSetLevel, level > KTZ_LEVEL_MAX ? KTZ_LEVEL_MAX : level, 0);
}

int tb371fc_ktz_init_seq(Tb371fcKtz8866 *k, unsigned full)
{
    return start_job(k, KtzJobInit, 0, full);
}

int tb371fc_ktz_init_restore(Tb371fcKtz8866 *k)
{
    unsigned any = 0;
    for (unsigned c = 0; c < KtzChipCount; ++c) {
        const KtzChip *ch = &k->chip[c];
        for (unsigned i = 0; i < KTZ_INIT_COUNT; ++i) {
            any |= (ch->boot_valid >> (ktz_init_seq[i][0] - KTZ_REG_FIRST)) & 1u;
        }
    }
    if (!any) return KTZ_ERR_NO_BOOT; /* no init job of this boot ever snapshotted a table register */
    return start_job(k, KtzJobRestore, 0, 0);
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
