#include "logbook/igc_climb_rate.h"

#include <cassert>
#include <cstdio>
#include <cstring>

static void check(int32_t climbRateCms, const char* expected) {
  char text[igc_climb_rate::WIDTH + 1];
  igc_climb_rate::format(climbRateCms, text);
  if (strcmp(text, expected)) fprintf(stderr, "%d: %s, not %s\n", climbRateCms, text, expected);
  assert(!strcmp(text, expected));
}

int main() {
  check(0, "0000");
  check(4, "0000");
  check(-4, "0000");
  check(5, "0001");
  check(-5, "-001");
  check(120, "0012");
  check(-990, "-099");
  check(-1000, "-100");  // The old three-character field stopped at -9.9 m/s
  check(-1500, "-150");
  check(1500, "0150");
  check(-9990, "-999");
  check(-20000, "-999");
  check(99990, "9999");
  check(200000, "9999");
  assert(strlen(igc_climb_rate::UNAVAILABLE) == igc_climb_rate::WIDTH);
  puts("IGC climb rate formatting passed");
}
