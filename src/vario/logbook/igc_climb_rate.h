#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

// VAR extension of the IGC B record: climb rate in tenths of a metre per second.  Four characters
// cover -99.9 to 999.9 m/s; the minus sign takes one of them.
namespace igc_climb_rate {
  constexpr uint8_t WIDTH = 4;
  constexpr const char* UNAVAILABLE = "????";

  inline void format(int32_t climbRateCms, char (&out)[WIDTH + 1]) {
    // Round half away from zero
    int32_t tenths = climbRateCms >= 0 ? (climbRateCms + 5) / 10 : -((5 - climbRateCms) / 10);
    if (tenths > 9999) tenths = 9999;
    if (tenths < -999) tenths = -999;
    snprintf(out, sizeof(out), "%04d", static_cast<int>(tenths));
  }
}  // namespace igc_climb_rate
