// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host sanitizer unit test for package/power/J716fBatteryBoard.h.
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "../J716fBatteryBoard.h"

int main(void) {
    // 1. MSOC percentage mapping (0..255)
    assert(battery_percent(0u) == 0u);
    assert(battery_percent(1u) == 1u);
    assert(battery_percent(128u) == 50u);
    assert(battery_percent(254u) == 99u);
    assert(battery_percent(255u) == 100u);
    assert(battery_percent(300u) == 100u);

    // 2. Voltage guard prevents false critical shutdown when MSOC is uncalibrated
    assert(battery_percent_with_voltage_guard(0u, 3200) == 0u);
    assert(battery_percent_with_voltage_guard(0u, 3350) == 10u);
    assert(battery_percent_with_voltage_guard(0u, 4350) == 96u);
    assert(battery_percent_with_voltage_guard(0u, 4500) == 96u);
    assert(battery_percent_with_voltage_guard(128u, 3800) == 50u);

    // 3. Voltage decoding: 122.070 uV/LSB -> 0x8000 = 32768 * 122.070 uV = 3999989 uV (~4000 mV)
    assert(battery_voltage_uv(0u) == 0);
    assert(battery_voltage_uv(0x8000u) / 1000 == 3999);
    assert(battery_voltage_uv(35000u) / 1000 == 4272);

    // 4. Signed 15-bit current decoding: 488.281 uA/LSB
    assert(battery_current_ua(0u) == 0);
    assert(battery_current_ua(2048u) / 1000 == 999);    // +1000 mA
    assert(battery_current_ua(0xFFFFu) == -488);        // -1 LSB
    assert(battery_current_ua(0xF800u) / 1000 == -999); // -2048 LSB (~-1000 mA)

    // 5. 10-bit signed temperature decoding: 0.25 C/LSB (250 mC)
    assert(battery_temp_millic(0u) == 0);
    assert(battery_temp_millic(101u) == 25250);       // +25.25 C
    assert(battery_temp_millic(0x3FFu) == -250);      // -0.25 C
    assert(battery_temp_millic(0x3D8u) == -10000);    // -10.00 C

    // 6. SMB5 charger stage classification
    assert(!battery_charging(0u));
    assert(battery_charging(1u)); // trickle
    assert(battery_charging(2u)); // pre
    assert(battery_charging(3u)); // full-on
    assert(battery_charging(4u)); // taper
    assert(!battery_charging(5u)); // terminate
    assert(!battery_charging(7u)); // disabled

    // 7. Little-endian 16-bit helper
    const uint8_t b[2] = {0x34u, 0x12u};
    assert(battery_u16(b) == 0x1234u);

    // 8. TB371FC Mitsumi MM8013C06 register decoding & sanity checks
    assert(mm8013_u16_le(0x00000FEAu) == 0x0FEAu); /* 4074 mV LE */
    assert(mm8013_u16_le(0x12345678u) == 0x5678u);
    assert(mm8013_soc_percent(0u) == 0u);
    assert(mm8013_soc_percent(83u) == 83u);
    assert(mm8013_soc_percent(100u) == 100u);
    assert(mm8013_soc_percent(150u) == 100u);

    /* Deci-Kelvin -> centi-Celsius: 2981 dK = 25.00 C, 2731 dK = 0.00 C, 2631 dK = -10.00 C */
    assert(mm8013_temp_centic(2981u) == 2500);
    assert(mm8013_temp_centic(2731u) == 0);
    assert(mm8013_temp_centic(2631u) == -1000);
    assert(mm8013_temp_valid(2981u));
    assert(!mm8013_temp_valid(0u));
    assert(!mm8013_temp_valid(5000u)); /* 226.9 C out of range */

    /* Signed 16-bit current in mA (+ charging, - discharging) */
    assert(mm8013_current_ma(0u) == 0);
    assert(mm8013_current_ma(1500u) == 1500);
    assert(mm8013_current_ma(0xFC18u) == -1000);

    /* Sanity guard rejects garbage/zero reads before publishing */
    assert(mm8013_sample_sane(72u, 3980u));
    assert(!mm8013_sample_sane(0u, 0u));
    assert(!mm8013_sample_sane(101u, 4000u));
    assert(!mm8013_sample_sane(50u, 6000u));

    /* Charging & full state combination (MM8013 + SMB5) */
    assert(mm8013_is_charging(MM8013_FLAG_CHG, 1, 3u, 1));
    assert(!mm8013_is_charging(MM8013_FLAG_DSG, 1, 7u, 0));
    assert(!mm8013_is_charging(MM8013_FLAG_CHG, 1, 3u, 0)); /* no VBUS */
    assert(mm8013_is_charging(MM8013_FLAG_CHG, 0, 0u, 0));  /* FG-only fallback */
    assert(mm8013_is_full(MM8013_FLAG_FC, 100u, 1, 5u, 1));
    assert(!mm8013_is_full(0u, 95u, 1, 3u, 1));
    assert(!mm8013_is_full(MM8013_FLAG_FC, 100u, 1, 5u, 0));

    printf("J716fBatteryBoardTest: PASS\n");
    return 0;
}
