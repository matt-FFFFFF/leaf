// The climb tone starts at climbStart and stops at a lower rate, so a hovering rate can't chatter.
#include <Arduino.h>
#include <cassert>
#include <cstdio>
#include <functional>
#include <vector>

#include "instruments/baro.h"
#include "runtime.h"
#include "sim/board.h"
#include "sim/clock.h"
#include "ui/audio/speaker.h"
#include "ui/settings/settings.h"

namespace {
  // Tone frequency at each step while the given climb rates (cm/s) are played.
  std::vector<uint32_t> play(const std::function<int32_t(int)>& rate, int steps = 200) {
    std::vector<uint32_t> tones;
    for (int i = 0; i < steps; ++i) {
      speaker.updateVarioNote(rate(i));
      sim::clock().advanceUs(50000);
      speaker.update();
      tones.push_back(sim::board().currentTone());
    }
    return tones;
  }
  bool sounds(const std::vector<uint32_t>& tones) {
    for (uint32_t tone : tones)
      if (tone) return true;
    return false;
  }
  bool soundsAt(int32_t rate) {
    return sounds(play([rate](int) { return rate; }));
  }
  bool isSilent() {
    bool silent = true;
    for (int i = 0; i < 100; ++i) {
      sim::clock().advanceUs(50000);
      speaker.update();
      silent &= sim::board().currentTone() == 0;
    }
    return silent;
  }
  void reset() {
    speaker.silenceVario();
    assert(isSilent());
  }
}  // namespace

int main() {
  sim::Runtime::Options options;
  options.httpPort = 0;
  options.speed = 0;
  options.acceptWarning = true;
  options.exitOnFatalError = true;
  options.statePath = "sim/build-tests/climb-tone/state";
  options.cardRoot = "sim/build-tests/climb-tone/card";
  sim::runtime().configure(options);
  sim::runtime().boot();
  settings.loadDefaults();
  settings.vario_quietMode = false;
  settings.vario_sinkAlarm = -2;
  settings.vario_sinkAlarm_units = false;
  speaker.unMute();
  speaker.setVolume(Speaker::SoundChannel::FX, SpeakerVolume::Off);
  speaker.setVolume(Speaker::SoundChannel::Vario, SpeakerVolume::Low);

  // Rising starts at climbStart, falling stops below climbStart - 5 cm/s, and it must then rise
  // to climbStart again.
  for (int start : {5, 10, 20}) {
    settings.vario_climbStart = start;
    reset();
    assert(!soundsAt(start - 1));
    assert(soundsAt(start));
    assert(soundsAt(start - 5));
    assert(!soundsAt(start - 6));
    assert(!soundsAt(start - 1));

    // Hovering between the thresholds sounds exactly like a steady climbStart: no lost beeps.
    reset();
    const auto steady = play([start](int) { return start; });
    reset();
    const auto hovering = play([start](int i) { return i % 2 ? start - 4 : start; });
    assert(sounds(steady) && hovering == steady);
  }

  // With climbStart at 0 the tone still never sounds in sink.
  settings.vario_climbStart = 0;
  reset();
  assert(soundsAt(0));
  assert(!soundsAt(-1));

  // Lost climb data, sleep and mute silence the tone, whatever the start threshold.
  for (int start : {0, 5}) {
    settings.vario_climbStart = start;
    assert(soundsAt(start));
    baro.invalidateClimb();
    assert(isSilent());
    assert(soundsAt(start));
    baro.sleep();
    assert(isSilent());
    assert(soundsAt(start));
    speaker.mute();
    speaker.unMute();
    assert(isSilent());
  }

  // Silencing also ends the hold, so a rate between the thresholds doesn't restart the tone.
  settings.vario_climbStart = 5;
  assert(soundsAt(5));
  speaker.silenceVario();
  assert(!soundsAt(4));

  // Quiet mode ends the hold too.
  assert(soundsAt(5));
  settings.vario_quietMode = true;
  assert(!soundsAt(100));
  settings.vario_quietMode = false;
  assert(!soundsAt(4));

  // The sink alarm keeps its single threshold, including straight after a climb.
  assert(soundsAt(100));
  assert(!soundsAt(-199));
  assert(soundsAt(-200));
  assert(!soundsAt(-199));

  // The settings-page test sweep finishes silent, even while live data is being lost.
  speaker.startVarioTest(100);
  bool sweepSounded = false;
  for (uint32_t t = 0; t < Speaker::varioTestDurationMs() + 100; t += 50) {
    speaker.silenceVario();
    sim::clock().advanceUs(50000);
    speaker.update();
    sweepSounded |= sim::board().currentTone() != 0;
  }
  assert(sweepSounded && isSilent());

  puts("Climb tone thresholds, hovering, silencing, quiet mode, sink alarm and test sweep passed");
}
