#pragma once

#include <stddef.h>
#include <stdint.h>

// Three-character recorder serial for the IGC A record and filename.
//
// It comes from the factory MAC address, so it needs no storage and never changes.  There are only
// 46,656 serials, so two devices can share one.  Using the end of the address, rather than a hash,
// gives devices with nearby addresses different serials.
namespace igc_serial {
  constexpr size_t LENGTH = 3;

  inline void fromMac(const uint8_t (&mac)[6], char (&out)[LENGTH + 1]) {
    constexpr char DIGITS[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    uint64_t value = 0;
    for (uint8_t byte : mac) value = value << 8 | byte;
    for (size_t i = LENGTH; i-- > 0; value /= 36) out[i] = DIGITS[value % 36];
    out[LENGTH] = '\0';
  }
}  // namespace igc_serial
