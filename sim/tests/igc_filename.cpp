// The date in an IGC filename is the UTC date, as in the HFDTE record inside the file.
#include <Arduino.h>
#include <SD_MMC.h>

#include <cassert>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#include "dispatch/message_bus.h"
#include "dispatch/message_injector.h"
#include "instruments/gps.h"
#include "logbook/igc.h"
#include "runtime.h"
#include "sim/clock.h"
#include "ui/settings/settings.h"

extern MessageBus<11> bus;
extern Igc igcFlight;

namespace {
  MessageInjector injector;

  void sendNmea(const char* sentence) {
    uint8_t checksum = 0;
    for (const char* c = sentence; *c; ++c) checksum ^= *c;
    char line[200];
    snprintf(line, sizeof(line), "G%lu,$%s*%02X", (unsigned long)millis(), sentence, checksum);
    assert(injector.handleLine(line, strlen(line)));
  }

  // One fix at the given UTC time (HHMMSS) and date (DDMMYY).
  void sendFix(const char* time, const char* date) {
    sim::clock().advanceUs(1000000);
    char sentence[160];
    snprintf(sentence, sizeof(sentence),
             "GNGGA,%s.00,4730.0000,N,01112.0000,E,1,12,0.9,1000.0,M,47.0,M,,", time);
    sendNmea(sentence);
    snprintf(sentence, sizeof(sentence),
             "GNRMC,%s.00,A,4730.0000,N,01112.0000,E,0.00,0.00,%s,,,A", time, date);
    sendNmea(sentence);
    sendNmea("GNGSA,A,3,01,02,03,04,05,06,07,08,,,,,1.8,0.9,1.5");
    gps.update();
  }

  void checkFlight(int timeZoneMinutes, const char* time, const char* date, const char* localDate,
                   const char* expectedPath) {
    settings.system_timeZone = timeZoneMinutes;
    sendFix(time, date);

    // Make sure each case really has the local date it claims to test.
    tm local;
    assert(gps.getLocalDateTime(local));
    char text[11];
    strftime(text, sizeof(text), "%F", &local);
    assert(!strcmp(text, localDate));

    assert(igcFlight.startFlight());
    const String path = igcFlight.trackLogPath();
    igcFlight.end(FlightStats(), false);
    if (path != expectedPath) fprintf(stderr, "%s, not %s\n", path.c_str(), expectedPath);
    assert(path == expectedPath);

    File file = SD_MMC.open((String("/") + path).c_str());
    assert(file && file.readString().indexOf(String("\nHFDTE") + date + "\r\n") > 0);
  }
}  // namespace

int main() {
  std::filesystem::remove_all("sim/build-tests/igc-filename");
  sim::Runtime::Options options;
  options.httpPort = 0;
  options.speed = 0;
  options.acceptWarning = true;
  options.exitOnFatalError = true;
  options.statePath = "sim/build-tests/igc-filename/state";
  options.cardRoot = "sim/build-tests/igc-filename/card";
  sim::runtime().configure(options);
  sim::runtime().boot();
  settings.loadDefaults();
  injector.setBus(&bus);

  // A flight can't start until GPS has set the system clock, which takes a second fix.
  sendFix("120000", "010726");
  sendFix("120001", "010726");
  assert(gps.systemTimeSyncedThisBoot());

  // Behind UTC: an evening flight is already on the next UTC day.
  checkFlight(-7 * 60, "235900", "010726", "2026-07-01", "tracks/2026-07-01-XLV-000-01.igc");
  checkFlight(-7 * 60, "000100", "020726", "2026-07-01", "tracks/2026-07-02-XLV-000-01.igc");
  // Either side of local midnight is the same UTC day, so the flight number goes up.
  checkFlight(-7 * 60, "065900", "020726", "2026-07-01", "tracks/2026-07-02-XLV-000-02.igc");
  checkFlight(-7 * 60, "070100", "020726", "2026-07-02", "tracks/2026-07-02-XLV-000-03.igc");

  // Ahead of UTC: a morning flight is still on the previous UTC day.
  checkFlight(10 * 60, "135900", "100726", "2026-07-10", "tracks/2026-07-10-XLV-000-01.igc");
  checkFlight(10 * 60, "140100", "100726", "2026-07-11", "tracks/2026-07-10-XLV-000-02.igc");
  checkFlight(10 * 60, "235900", "100726", "2026-07-11", "tracks/2026-07-10-XLV-000-03.igc");
  checkFlight(10 * 60, "000100", "110726", "2026-07-11", "tracks/2026-07-11-XLV-000-01.igc");

  // Year end, with a part-hour offset.
  checkFlight(5 * 60 + 45, "230000", "311226", "2027-01-01", "tracks/2026-12-31-XLV-000-01.igc");

  puts("IGC filenames match the UTC date in the file and never repeat");
}
