/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Brightness of the two Kinetic KTZ8866 backlight chips of Lenovo Xiaoxin Pad Pro 12.7 (TB371FC, SM8250), as an event-driven
 * state machine over two GENI serial engines (GeniI2c): chip A on qupv3_se5_i2c and chip B on qupv3_se11_i2c, both at 0x11. The
 * owner starts a job (read registers 0x01..0x15, or set the brightness of both chips to one level), then calls the pump from its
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
enum {KtzJobNone = 0, KtzJobReadRegs = 1, KtzJobSetLevel = 2};
/* Why a chip's part of a job ended badly. The positive codes are GeniErrBus, GeniErrTimeout, GeniErrNoData, GeniErrState and
 * GeniErrBusy from GeniI2c, passed on as they are; KTZ_ERR_NO_ENGINE means geni_i2c_prepare rejected the engine, and
 * KTZ_ERR_BL_SINKS_OFF means the BL_EN read-back showed all six current-sink enables clear (the chip is unpowered or never
 * brought up - e.g. the tb371-backlight GPIO stage holds the shared HWEN low), so bit 6 was not lit into it. */
#define KTZ_ERR_NO_ENGINE (-1)
#define KTZ_ERR_BL_SINKS_OFF (-2)

typedef struct {
    GeniI2c bus;
    uint32_t config;              /* proto << 24 | CLK_CFG bits 23:0, as geni_i2c_prepare read them */
    uint32_t valid;               /* bit n: regs[n] was read without error by the last read-register job */
    uint32_t step_started_us;     /* owner's clock: when the running transfer began */
    uint32_t cancel_started_us;   /* owner's clock: when the running transfer's cancel went out (the abort escalation waits a full timeout_us past it) */
    uint32_t error_status;        /* the engine's M_IRQ status at the last failure */
    uint8_t regs[KTZ_REG_COUNT];  /* register 0x01 + n */
    uint8_t step;                 /* next step of the running job */
    uint8_t bl_en;                /* BL_EN as read at the start of a set-level job */
    int8_t error;                 /* GeniErr* or KTZ_ERR_NO_ENGINE of the last failure, GeniOk when none */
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
/* Starts setting both chips to level (clamped to 0..1023). Each chip first reads BL_EN; a chip that does not answer is left
 * alone. BL_EN is rewritten as read | KTZ_BL_EN_BIT only when bit 6 was clear; a read-back of a value with all six current-sink
 * enables clear (KTZ_BL_EN_SINKS_MASK) fails the chip with KTZ_ERR_BL_SINKS_OFF instead of lighting bit 6 into an unpowered
 * chip. The brightness then goes out as ktz8866.c:85-86 writes it: BL_BRT_LSB = brightness & 7, BL_BRT_MSB = brightness >> 3.
 * Bit 6 is never cleared: a level of 0 sets the brightness to 0 and leaves the sinks on. */
int tb371fc_ktz_set_level(Tb371fcKtz8866 *k, unsigned level);
/* Both return 0, or -1 while a job is running. */

/* Feeds each engine one M_IRQ poll: an idle engine gets its next transfer, an engine past its deadline is cancelled or aborted
 * (a cancel in flight gets a full timeout_us of its own before the abort escalates, so an acknowledgement slower than one poll
 * period is still taken). Returns 0 once the job is over on both chips (1 while it runs). now_us is the owner's monotonic clock. */
int tb371fc_ktz_pump(Tb371fcKtz8866 *k, uint32_t now_us);
static inline int tb371fc_ktz_busy(const Tb371fcKtz8866 *k) {return k->job != KtzJobNone;}

#ifdef __cplusplus
}
#endif
#endif
