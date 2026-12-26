/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Brightness of the two Kinetic KTZ8866 backlight chips of Lenovo Xiaoxin Pad Pro 12.7 (TB371FC, SM8250), as an event-driven
 * state machine over two GENI serial engines (GeniI2c): chip A on qupv3_se5_i2c and chip B on qupv3_se11_i2c, both at 0x11. The
 * owner starts a job (read registers 0x01..0x15, set the brightness of both chips to one level, run the TB371FC-aligned init
 * sequence with read-back verification, or restore the boot values over it), then calls the pump from its
 * thread, interrupt handler or timer until it returns 0. Every call does a few register accesses and returns; nothing here waits or
 * spins, and a transfer that stops answering is cancelled, then aborted, once its deadline passes. Pure C, no IOKit: host-tested
 * by package/display/tests/Tb371fcKtz8866Test.c. */
#ifndef TB371FC_KTZ8866_H
#define TB371FC_KTZ8866_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#include "GeniI2c.h"

enum {KtzChipA = 0, KtzChipB = 1, KtzChipCount = 2};

/* KTZ8866 register map (mainline drivers/video/backlight/leds-ktz8866.c:20-39). */
#define KTZ_REG_FIRST 0x01u            /* DEVICE_ID (ktz8866.c:21) */
#define KTZ_REG_LAST 0x15u             /* PWM_RAMP_TIME (ktz8866.c:39); REG_MAX (ktz8866.c:18) */
#define KTZ_REG_COUNT (KTZ_REG_LAST - KTZ_REG_FIRST + 1u)
#define KTZ_REG_BRT_LSB 0x04u          /* ktz8866.c:24 */
#define KTZ_REG_BRT_MSB 0x05u          /* ktz8866.c:25 */
#define KTZ_REG_BL_EN 0x08u            /* ktz8866.c:26: current-sink enables in bits 5:0, backlight enable in bit 6 */
#define KTZ_BL_EN_BIT (1u << 6)        /* BL_EN_BIT (ktz8866.c:42) */
#define KTZ_BL_EN_SINKS_MASK 0x3fu     /* bits 5:0: the six current-sink enables */
#define KTZ_BRIGHTNESS_MAX 2047u       /* MAX_BRIGHTNESS (ktz8866.c:17) */
#define KTZ_LEVEL_MAX 1023u            /* the iPadOS brightness scale */

/* Jobs. */
enum {KtzJobNone = 0, KtzJobReadRegs = 1, KtzJobSetLevel = 2, KtzJobInit = 3, KtzJobRestore = 4};
/* Why a chip's part of a job ended badly. The positive codes are GeniErrBus, GeniErrTimeout, GeniErrNoData, GeniErrState and
 * GeniErrBusy from GeniI2c, passed on as they are; the negative ones are this driver's:
 *   KTZ_ERR_NO_ENGINE       geni_i2c_prepare rejected the engine;
 *   KTZ_ERR_BL_SINKS_OFF    the BL_EN read-back showed all six current-sink enables clear (the chip is unpowered or never
 *                           brought up - e.g. the tb371-backlight GPIO stage holds the shared HWEN low), so bit 6 was not lit
 *                           into it;
 *   KTZ_ERR_INIT_MISMATCH   an init-sequence register did not read back the value the sequence wrote, or a chip failed and its
 *                           partner had to give the sequence up too (the verdict is joint), or a rollback rewrite did not stick -
 *                           in every case the chip's boot values were (being) rewritten over the sequence, see
 *                           tb371fc_ktz_init_seq;
 *   KTZ_ERR_INIT_GATE       tb371fc_ktz_set_level refused to run: a ready chip has not verified an init job, so its brightness
 *                           writes might be accepted and ignored;
 *   KTZ_ERR_NO_BOOT         tb371fc_ktz_init_restore refused (no init job ever snapshotted the table registers) or a chip of the
 *                           restore job had no snapshot for any of them. */
#define KTZ_ERR_NO_ENGINE (-1)
#define KTZ_ERR_BL_SINKS_OFF (-2)
#define KTZ_ERR_INIT_MISMATCH (-3)
#define KTZ_ERR_INIT_GATE (-4)
#define KTZ_ERR_NO_BOOT (-5)

/* The backlight registers this driver's init writes, and where the values come from. Two families of stock drivers disagree, and
 * the first revision of this table had picked the wrong one (review finding: 2f418c0 shipped generic huanqin values as "the stock
 * TB371FC values"):
 *   - The generic huanqin/ColorOS KTZ8866 driver - Qinyibo's ColorOS port tree (drivers/video/backlight/ktz8866a.c:350-354,
 *     lcd_bl_i2c_probe / lcd_bl_set_reg) and the Lenovo kirby/Y700-Gen-3 copy (akarin-kirby.c:328-332) are one and the same
 *     driver, not independent confirmation - writes 0x03=0xED, 0x02=0xFA, 0x14=0xAA, 0x11=0x37, 0x15=0xAD (+BL_ENABLE 0x08=0x7F).
 *   - The TB371FC stock kernel (smith-dog/kernel-tb371fc commit e31718c714 "align ktz8866 backlight stock paths, values, and
 *     lifecycle"; bampudding/android_kernel_lenovo_tb371fc has the same logic) instead picks BL_CFG1 by panel: 0x02 =
 *     ktz8866_bl_cfg1_value() = 0xDA when the cmdline names this machine's panel mdss_dsi_panel_spinel_boe_nt36532_dsc_3k_video
 *     (product spinel), else 0xDB - plus 0x03=0xED, 0x14=0xAA, 0x11=0x37 (all three TB371FC trees agree) and BL_ENABLE 0x08=0x4F.
 * The real machine boots with 0x02=0xCA 0x03=0xED 0x08=0x4F 0x11=0x77 0x14=0xAA 0x15=0xA5 (re-read 2026-12-26; a reboot returns
 * every register to these). Against boot, the stock TB371FC writes that change anything are exactly 0x02 (0xDA vs 0xCA: bit 4)
 * and 0x11 (0x37 vs 0x77: bit 6) - and that is all this table writes:
 *   stage 1 (bl.init)          {0x02, 0xDA}  one register, one attributable bit vs boot
 *   stage 2 (bl.init full)     adds {0x11, 0x37}
 * Registers deliberately NOT written: 0x03/0x14 (the stock values equal boot - writing them is a no-op that costs bus
 * transactions); 0x15 FULL_CURRENT (the trees disagree - huanqin 0xAD, bampudding 0xFD, boot 0xA5 - and boot works); BL_ENABLE 0x08
 * (stays with the set-level job's read-modify-write of bit 6); bias/boost 0x09/0x0C/0x0D/0x0E (the read-back shows a working,
 * per-chip different bias configuration - A 09=18 0c=28, B 09=9e 0c=2e, both 0d=1e 0e=1c - that one hard-coded value would clobber).
 * Register names from include/linux/ktz8866ab.h:16-34 against mainline ktz8866.c:21-39.
 * WHY 0x02 is the interesting byte is a HYPOTHESIS, not established fact: the boot loader's 0xCA differs from stock 0xDA exactly in
 * bit 4 (and from huanqin's 0xFA in bits 5:4), which reads like a dimming-source select ("linear dimming, PWM disabled" per the
 * stock comment) - but mainline ktz8866.c never writes 0x02 at all, and both TB371FC mainline ports dim fine writing only the
 * brightness pair 0x04/0x05 and BL_ENABLE 0x08. Stage 1 exists to test the hypothesis in isolation: write only 0x02, then
 * bl.level, and watch whether the screen follows the brightness registers (boot left 0x04=0x03 0x05=0x20 = 259/2047, about 13%). */
#define KTZ_INIT_STAGE1 1u             /* entries bl.init (stage 1) writes */
#define KTZ_INIT_COUNT 2u              /* entries the table defines; bl.init full writes all of them */
extern const uint8_t ktz_init_seq[KTZ_INIT_COUNT][2]; /* {register, value}, stock probe order */

typedef struct {
    GeniI2c bus;
    uint32_t config;              /* proto << 24 | CLK_CFG bits 23:0, as geni_i2c_prepare read them */
    uint32_t step_started_us;     /* owner's clock: when the running transfer began */
    uint32_t cancel_started_us;   /* owner's clock: when the running transfer's cancel went out (the abort escalation waits a full timeout_us past it) */
    uint32_t error_status;        /* the engine's M_IRQ status at the last failure */
    uint8_t regs[KTZ_REG_COUNT];  /* register 0x01 + n */
    uint8_t boot[KTZ_REG_COUNT];  /* the boot-time state: read by the first init job of this boot (later init jobs reuse it instead of re-snapshotting a chip they may already have changed), kept for the log, the restore and the rollback writes */
    uint32_t valid;               /* bit n: regs[n] was read without error by the last job that fills regs */
    uint32_t boot_valid;          /* bit n: boot[n] was read without error by some init job of this boot */
    uint8_t init_ok;              /* the last init job verified on this chip: every register it wrote read back the written value */
    uint8_t init_restored;        /* the last init job (or restore) rewrote the boot values over the sequence AND the rewrite re-verified */
    uint8_t init_restoring;       /* the writeback of the boot values is running or was interrupted: set when a compare mismatched (here or on the partner) or a restore started, cleared only by being superseded by init_restored */
    uint8_t mismatch;             /* this chip's own compare in the last init job found a mismatched register */
    uint32_t mismatch_mask;       /* bits (register - KTZ_REG_FIRST): which compares mismatched, for the expected/read log */
    uint8_t seq_done;             /* sequence writes that landed in the running/last init job (a compare-phase bus death leaves these in the chip with no writeback) */
    uint8_t rollback;             /* this chip is rewriting its boot values over the sequence (own mismatch, partner failure, or a restore job) */
    uint8_t compared;             /* this chip's own compare verdict is in (or it was diverted/ended before one existed) */
    uint8_t abort_seq;            /* the partner chip failed the running init job: stop the sequence at the next safe step */
    uint8_t step;                 /* next step of the running job */
    uint8_t bl_en;                /* BL_EN as read at the start of a set-level job */
    int8_t error;                 /* GeniErr* or KTZ_ERR_* of the last failure, GeniOk when none */
    uint8_t ready;                /* geni_i2c_prepare accepted this engine */
    uint8_t ended;                /* this chip's part of the running job is over, well or badly */
    uint8_t read_ok;              /* the last read-register job read every register */
    uint8_t write_ok;             /* the last set-level job wrote every byte it meant to write */
} KtzChip;

typedef struct {
    KtzChip chip[KtzChipCount];
    uint32_t timeout_us;          /* per-transfer deadline the pump enforces */
    uint32_t transfers, errors;   /* finished transfers, on both engines */
    int8_t last_error;            /* failure of the most recent job that had one; GeniOk after a job without */
    uint16_t level;               /* the level of the running or last set-level job, 0..1023 */
    uint8_t job;                  /* KtzJobNone or the running job */
    uint8_t full;                 /* the running/last init job is a full one (writes both table entries, not just stage 1) */
    uint8_t job_failed;           /* some chip failed in the running job */
} Tb371fcKtz8866;

/* iOS brightness 0..1023 (anything above is clamped) mapped linearly onto the chip's 0..2047. */
static inline uint16_t ktz_brightness(unsigned level)
{
    if (level > KTZ_LEVEL_MAX) level = KTZ_LEVEL_MAX;
    return (uint16_t)(level * KTZ_BRIGHTNESS_MAX / KTZ_LEVEL_MAX);
}

/* Resets *k and prepares both engines with geni_i2c_prepare. Returns a bitmask (1 << chip) of the engines that are usable; a job
 * on an unusable engine ends at once with KTZ_ERR_NO_ENGINE instead of touching its registers. */
unsigned tb371fc_ktz_init(Tb371fcKtz8866 *k, const GeniIo io[KtzChipCount], const uint8_t address[KtzChipCount],
                          uint32_t timeout_us);

/* Starts reading registers KTZ_REG_FIRST..KTZ_REG_LAST of both chips into chip[].regs. */
int tb371fc_ktz_read_regs(Tb371fcKtz8866 *k);
/* Starts setting both chips to level (clamped to 0..1023). Refused with KTZ_ERR_INIT_GATE while any ready chip lacks init_ok
 * (an init has not verified: the chip may still dim from its PWM input, so the brightness writes would be accepted and ignored) -
 * run tb371fc_ktz_init_seq first. Each chip first reads BL_EN; a chip that does not answer is left alone. BL_EN is rewritten as
 * read | KTZ_BL_EN_BIT only when bit 6 was clear; a read-back of a value with all six current-sink enables clear
 * (KTZ_BL_EN_SINKS_MASK) fails the chip with KTZ_ERR_BL_SINKS_OFF instead of lighting bit 6 into an unpowered chip. The brightness
 * then goes out as ktz8866.c:85-86 writes it: BL_BRT_LSB = brightness & 7, BL_BRT_MSB = brightness >> 3.
 * Bit 6 is never cleared: a level of 0 sets the brightness to 0 and leaves the sinks on. */
int tb371fc_ktz_set_level(Tb371fcKtz8866 *k, unsigned level);
/* Starts the TB371FC-aligned init sequence on both chips, to run once after bring-up and before the first set-level.
 * full=0 is stage 1 (bl.init): only ktz_init_seq entry 0 (0x02=0xDA) is written - one register, exactly bit 4 away from the boot
 * loader's 0xCA, so any screen change is attributable to that one bit. full=1 is stage 2 (bl.init full): entry 1 (0x11=0x37)
 * goes out as well. The job, per chip: the registers 0x01..0x15 a previous init job has not snapshotted yet are read into boot
 * (the first init of a boot captures the boot loader's configuration, printable for comparison; a rerun reuses that image instead
 * of re-snapshotting a chip it may already have changed), then the stage's entries are written in stock probe order, then
 * 0x01..0x15 are re-read and compared - and the verdict is JOINT, taken once both chips' compares are resolved: both verified
 * ends the job with init_ok on both; a mismatch on either chip, or either chip failing on the bus, sends BOTH chips into
 * rewriting their boot values over the sequence (init_restoring marks the writeback as running), so the two half-screens never
 * sit in different dimming modes. init_restored is set only after the rewrite's re-reads confirm the boot values stuck (and a
 * chip whose bus died mid-sequence or mid-compare is left with whatever landed, named as such in the log and snapshot - nothing
 * more is written into a bus that stopped answering). No GPIO, no BL_EN/sink bit and no bias register is touched.
 * Returns 0, or -1 while a job is running. */
int tb371fc_ktz_init_seq(Tb371fcKtz8866 *k, unsigned full);
/* Starts rewriting the boot values over the sequence on both chips (bl.init restore): no snapshot, no compare - the undo for a
 * sequence that reads back consistent but misbehaves on the screen. The other undo is a reboot (verified to return every register
 * to its boot value). Fails with KTZ_ERR_NO_BOOT when no init job of this boot snapshotted the table registers. init_ok ends up
 * clear either way: the set-level gate stays shut until an init job verifies again. */
int tb371fc_ktz_init_restore(Tb371fcKtz8866 *k);
/* Return 0 on start, -1 while a job is running; tb371fc_ktz_set_level can also return KTZ_ERR_INIT_GATE and
 * tb371fc_ktz_init_restore KTZ_ERR_NO_BOOT instead of starting. */

/* Feeds each engine one M_IRQ poll: an idle engine gets its next transfer, an engine past its deadline is cancelled or aborted
 * (a cancel in flight gets a full timeout_us of its own before the abort escalates, so an acknowledgement slower than one poll
 * period is still taken). Returns 0 once the job is over on both chips (1 while it runs). now_us is the owner's monotonic clock. */
int tb371fc_ktz_pump(Tb371fcKtz8866 *k, uint32_t now_us);
static inline int tb371fc_ktz_busy(const Tb371fcKtz8866 *k) {return k->job != KtzJobNone;}

#ifdef __cplusplus
}
#endif
#endif
