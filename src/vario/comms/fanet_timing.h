#pragma once

#include <stddef.h>
#include <stdint.h>

// Time between our own tracking packets. FANET recommends floor((#neighbors/10 + 1) * 5s), so that
// a crowded channel is shared. Its reference firmware steps up once per ten whole neighbors.
constexpr uint32_t fanetTrackingIntervalMs(size_t neighbors) {
  return static_cast<uint32_t>(neighbors / 10 + 1) * 5000;
}
