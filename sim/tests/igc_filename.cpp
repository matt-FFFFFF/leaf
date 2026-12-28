// The date and serial in an IGC filename match the HFDTE and A records inside the file.  Files and
// logbook entries from firmware that used the local date and serial 000 still open.
#include <Arduino.h>
#include <SD_MMC.h>

#include <cassert>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>

#include "dispatch/message_bus.h"
#include "dispatch/message_injector.h"
#include "instruments/gps.h"
#include "logbook/igc.h"
#include "logbook/igc_serial.h"
#include "logbook/logbook_store.h"
#include "runtime.h"
#include "sim/clock.h"
#include "ui/settings/settings.h"

extern MessageBus<11> bus;
extern Igc igcFlight;

namespace {
  const char* CARD = "sim/build-tests/igc-filename/card";
  MessageInjector injector;

  // A flight at 19:00 on 14 July in California, saved by firmware that used the local date.
  const char* OLD_ENTRY = "/logbook/2026-07-14_19-00-00_0a1b2c3d.json";
  const char* OLD_TRACK = "/tracks/2026-07-14-XLV-000-01.igc";
  const char* OLD_TRACK_TEXT =
      "AXLVLeaf1\r\nHFDTE150726\r\nB0200004730000N01112000EA0100001000\r\n";
  const char* OLD_ENTRY_TEXT = R"({"schema":"leaf.logbook.flight","schema_version":"v0.1.0",
      "flight_id":"0a1b2c3d","revision":3,"complete":true,
      "start":{"time_valid":true,"time_utc":"2026-07-15T02:00:00Z",
               "time_local":"2026-07-14T19:00:00"},
      "end":{"time_valid":true,"time_utc":"2026-07-15T02:10:00Z",
             "time_local":"2026-07-14T19:10:00"},
      "metrics":{"duration_seconds":600},
      "track":{"saved":true,"format":"igc","path":"tracks/2026-07-14-XLV-000-01.igc"}})";

  void writeToCard(const char* path, const char* text) {
    const std::string target = std::string(CARD) + path;
    std::filesystem::create_directories(std::filesystem::path(target).parent_path());
    std::ofstream(target, std::ios::binary) << text;
  }

  void checkOldFlightOpens() {
    LogbookEntrySummary entry;
    assert(LogbookStore::readSummary(OLD_ENTRY, entry));
    assert(entry.startTimeLocal == "2026-07-14T19:00:00" && entry.durationSeconds == 600);
    assert(entry.trackSaved && String("/") + entry.trackPath == OLD_TRACK);
    File track = SD_MMC.open(OLD_TRACK);
    assert(track && track.readString() == OLD_TRACK_TEXT);

    // Leaf Log sync finds the track through the entry too.
    LeafLogCandidate candidate;
    assert(LogbookStore::classifyForLeafLog(OLD_ENTRY, candidate));
    assert(candidate.disposition == LeafLogCandidate::Disposition::Pending);
    assert(candidate.trackPath == OLD_TRACK && candidate.trackSize == strlen(OLD_TRACK_TEXT));
  }

  void checkSerials() {
    char serial[igc_serial::LENGTH + 1];
    igc_serial::fromMac({0x7C, 0xDF, 0xA1, 0x00, 0x00, 0x00}, serial);
    assert(!strcmp(serial, "NB4"));
    igc_serial::fromMac({0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}, serial);
    assert(!strcmp(serial, "XTR"));

    // Every serial is used once before any is repeated.
    std::set<std::string> serials;
    for (uint32_t i = 0; i < 36 * 36 * 36; ++i) {
      const uint32_t end = 0xFFF000 + i;  // Carries into the fourth byte
      igc_serial::fromMac({0x7C, 0xDF, uint8_t(0xA1 + (end >> 24)), uint8_t(end >> 16),
                           uint8_t(end >> 8), uint8_t(end)},
                          serial);
      assert(strspn(serial, "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ") == 3);
      assert(serials.insert(serial).second);
    }
  }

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
    snprintf(sentence, sizeof(sentence), "GNRMC,%s.00,A,4730.0000,N,01112.0000,E,0.00,0.00,%s,,,A",
             time, date);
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
    char localText[11];
    strftime(localText, sizeof(localText), "%F", &local);
    assert(!strcmp(localText, localDate));

    assert(igcFlight.startFlight());
    const String path = igcFlight.trackLogPath();
    igcFlight.end(FlightStats(), false);
    if (path != expectedPath) fprintf(stderr, "%s, not %s\n", path.c_str(), expectedPath);
    assert(path == expectedPath);

    File file = SD_MMC.open((String("/") + path).c_str());
    assert(file);
    const String text = file.readString();
    assert(text.startsWith("AXLVXMOLeaf\r\n"));
    assert(text.indexOf(String("\nHFDTE") + date + "\r\n") > 0);
  }
}  // namespace

int main() {
  checkSerials();

  std::filesystem::remove_all("sim/build-tests/igc-filename");
  writeToCard(OLD_ENTRY, OLD_ENTRY_TEXT);
  writeToCard(OLD_TRACK, OLD_TRACK_TEXT);
  sim::Runtime::Options options;
  options.httpPort = 0;
  options.speed = 0;
  options.acceptWarning = true;
  options.exitOnFatalError = true;
  options.statePath = "sim/build-tests/igc-filename/state";
  options.cardRoot = CARD;
  sim::runtime().configure(options);
  sim::runtime().boot();
  settings.loadDefaults();
  injector.setBus(&bus);

  // A flight can't start until GPS has set the system clock, which takes a second fix.
  sendFix("120000", "010726");
  sendFix("120001", "010726");
  assert(gps.systemTimeSyncedThisBoot());

  // Behind UTC: an evening flight is already on the next UTC day.
  checkFlight(-7 * 60, "235900", "010726", "2026-07-01", "tracks/2026-07-01-XLV-XMO-01.igc");
  checkFlight(-7 * 60, "000100", "020726", "2026-07-01", "tracks/2026-07-02-XLV-XMO-01.igc");
  // Either side of local midnight is the same UTC day, so the flight number goes up.
  checkFlight(-7 * 60, "065900", "020726", "2026-07-01", "tracks/2026-07-02-XLV-XMO-02.igc");
  checkFlight(-7 * 60, "070100", "020726", "2026-07-02", "tracks/2026-07-02-XLV-XMO-03.igc");

  // Ahead of UTC: a morning flight is still on the previous UTC day.
  checkFlight(10 * 60, "135900", "100726", "2026-07-10", "tracks/2026-07-10-XLV-XMO-01.igc");
  checkFlight(10 * 60, "140100", "100726", "2026-07-11", "tracks/2026-07-10-XLV-XMO-02.igc");
  checkFlight(10 * 60, "235900", "100726", "2026-07-11", "tracks/2026-07-10-XLV-XMO-03.igc");
  checkFlight(10 * 60, "000100", "110726", "2026-07-11", "tracks/2026-07-11-XLV-XMO-01.igc");

  // The old file's local date is also a UTC date, but a new flight has the device's own serial.
  checkOldFlightOpens();
  checkFlight(-7 * 60, "140000", "140726", "2026-07-14", "tracks/2026-07-14-XLV-XMO-01.igc");
  checkFlight(-7 * 60, "030000", "150726", "2026-07-14", "tracks/2026-07-15-XLV-XMO-01.igc");
  checkOldFlightOpens();

  // Restoring the default settings doesn't change the serial.
  settings.loadDefaults();
  settings.macAddress.clear();
  checkFlight(-7 * 60, "030100", "150726", "2026-07-14", "tracks/2026-07-15-XLV-XMO-02.igc");

  // Year end, with a part-hour offset.
  checkFlight(5 * 60 + 45, "230000", "311226", "2027-01-01", "tracks/2026-12-31-XLV-XMO-01.igc");

  puts(
      "IGC filenames match the UTC date and serial in the file and never repeat, and older flights "
      "open");
}
