// Unavailable measurements in IGC B records are question marks, so that readers can tell them
// from real zeros.
#include <Arduino.h>
#include <SD_MMC.h>
#include <assert.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <filesystem>
#include <string>
#include <vector>

#include "dispatch/message_bus.h"
#include "dispatch/message_injector.h"
#include "instruments/baro.h"
#include "instruments/gps.h"
#include "logbook/igc.h"
#include "logging/log.h"
#include "runtime.h"
#include "sim/clock.h"
#include "ui/settings/settings.h"
#include "wind_estimate/wind_estimate.h"

extern MessageBus<11> bus;
extern Igc igcFlight;

namespace {
  MessageInjector injector;
  int secondOfDay = 12 * 3600;

  void sendNmea(const char* sentence) {
    uint8_t checksum = 0;
    for (const char* c = sentence; *c; ++c) checksum ^= *c;
    char line[200];
    snprintf(line, sizeof(line), "G%lu,$%s*%02X", (unsigned long)millis(), sentence, checksum);
    assert(injector.handleLine(line, strlen(line)));
  }

  // One second of GPS output.  Without speedAndTrack, the receiver sends a position only.
  void second(const char* speedAndTrack, char status = 'A') {
    sim::clock().advanceUs(1000000);
    ++secondOfDay;
    bus.receive(PressureUpdate(millis(), 90000));
    char time[7];
    snprintf(time, sizeof(time), "%02d%02d%02d", secondOfDay / 3600, secondOfDay / 60 % 60,
             secondOfDay % 60);
    char sentence[160];
    snprintf(sentence, sizeof(sentence),
             "GNGGA,%s.00,4730.0000,N,01112.0000,E,1,12,0.9,1000.0,M,47.0,M,,", time);
    sendNmea(sentence);
    if (speedAndTrack) {
      snprintf(sentence, sizeof(sentence), "GNRMC,%s.00,%c,4730.0000,N,01112.0000,E,%s,010726,,,A",
               time, status, speedAndTrack);
      sendNmea(sentence);
    }
    gps.update();
    assert(gps.hasUsableFix());
  }

  struct Expected {
    const char* what;
    std::string fields;  // GSP, TRT, WDI, WSP and VAR.  A # stands for any digit.
  };
  std::vector<Expected> expected;

  // Log a B record now, and check it once the file is complete.
  void expect(const char* what, const char* speedAndTrack, const char* wind = "??????") {
    igcFlight.log(0);
    expected.push_back({what, std::string(speedAndTrack) + wind + "????"});
  }

  bool matches(const std::string& actual, const std::string& pattern) {
    if (actual.size() != pattern.size()) return false;
    for (size_t i = 0; i < actual.size(); ++i) {
      if (pattern[i] == '#' ? !isdigit(actual[i]) : actual[i] != pattern[i]) return false;
    }
    return true;
  }

  int checkFile(const String& path) {
    File file = SD_MMC.open((String("/") + path).c_str());
    assert(file);
    const std::string text = file.readString().c_str();
    int failures = 0;
    size_t record = 0;
    for (size_t start = 0; (start = text.find("\nB", start)) != std::string::npos; ++start) {
      assert(record < expected.size());
      const std::string line = text.substr(start + 1, text.find('\r', start) - start - 1);
      assert(line.size() == 54);  // The width never changes
      const std::string fields = line.substr(38);
      const Expected& want = expected[record++];
      if (matches(fields, want.fields)) continue;
      fprintf(stderr, "%s: %s, not %s\n", want.what, fields.c_str(), want.fields.c_str());
      ++failures;
    }
    assert(record == expected.size());
    return failures;
  }
}  // namespace

int main() {
  std::filesystem::remove_all("sim/build-tests/igc-unavailable");
  sim::Runtime::Options options;
  options.httpPort = 0;
  options.speed = 0;
  options.acceptWarning = true;
  options.exitOnFatalError = true;
  options.statePath = "sim/build-tests/igc-unavailable/state";
  options.cardRoot = "sim/build-tests/igc-unavailable/card";
  sim::runtime().configure(options);
  sim::runtime().boot();
  settings.loadDefaults();
  settings.log_autoStart = settings.log_autoStop = false;
  settings.log_saveTrack = true;
  injector.setBus(&bus);

  // GPS needs two fixes to set the system clock, and the barometer discards its first readings.
  for (int i = 0; i < 100 && baro.state() != Barometer::State::Ready; ++i) second("20.00,90.00");
  second("20.00,90.00");
  assert(baro.state() == Barometer::State::Ready);
  assert(!baro.climbRate1SecAverageValid());
  flightTimer_start();  // The wind estimate only collects data in flight
  assert(igcFlight.startFlight());

  expect("Moving east", "037090");
  second("0.00,0.00");
  expect("Real zeros", "000000");

  // Receivers leave the track blank when they can't tell the direction of movement.
  second("20.00,90.00");
  second("0.02,");
  expect("Blank track", "000???");
  second("20.00,90.00");
  expect("Track is back", "037090");
  second(",");
  expect("Blank speed and track", "??????");

  // The position keeps coming, but speed and track don't.
  second("20.00,90.00");
  for (int i = 0; i < 2; ++i) second(nullptr);
  expect("2 s old", "037090");
  for (int i = 0; i < 2; ++i) second(nullptr);
  expect("4 s old", "??????");
  second("20.00,90.00");
  expect("Speed and track are back", "037090");
  for (int i = 0; i < 4; ++i) second("99.00,180.00", 'V');
  expect("Receiver says invalid", "??????");

  // There has been no turn to estimate wind from, and no motion data to calculate climb from.
  second("20.00,90.00");
  assert(!windEstimator.getWindEstimate().validEstimate);
  expect("No wind or climb", "037090");

  // Circle until there is a wind estimate.
  for (int i = 0; i < 400 && !windEstimator.getWindEstimate().validEstimate; ++i) {
    char text[24];
    const double angle = i * 15 * DEG_TO_RAD;
    const double east = 20 * sin(angle) + 5, north = 20 * cos(angle);  // Wind from the west
    snprintf(text, sizeof(text), "%.2f,%.2f", hypot(east, north),
             fmod(atan2(east, north) * RAD_TO_DEG + 360, 360));
    second(text);
    for (int step = 0; step < 50; ++step) windEstimator.estimateWind();
  }
  assert(windEstimator.getWindEstimate().validEstimate);
  expect("Wind", "######", "######");

  const String path = igcFlight.trackLogPath();
  flightTimer_stop(false);
  if (checkFile(path)) return 1;
  puts("Unavailable IGC measurements are question marks, and real zeros are digits");
}
