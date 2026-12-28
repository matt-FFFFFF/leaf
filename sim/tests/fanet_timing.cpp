#include "comms/fanet_timing.h"

#include <stdio.h>

int main() {
  const struct {
    size_t neighbors;
    uint32_t intervalMs;
  } cases[] = {{0, 5000}, {1, 5000}, {9, 5000}, {10, 10000}, {19, 10000}, {20, 15000}, {30, 20000}};
  int failures = 0;
  for (const auto& c : cases) {
    const uint32_t actual = fanetTrackingIntervalMs(c.neighbors);
    if (actual == c.intervalMs) continue;
    fprintf(stderr, "FAILED: %u neighbors: %u ms, expected %u ms\n", (unsigned)c.neighbors,
            (unsigned)actual, (unsigned)c.intervalMs);
    ++failures;
  }
  if (failures) return 1;
  puts("FANET tracking interval passed");
  return 0;
}
