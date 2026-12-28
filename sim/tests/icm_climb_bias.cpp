// Climb accuracy of the ICM path in circling flight through rough air, with accelerometer error.
#include <Arduino.h>
#include <cassert>
#include <cmath>
#include <cstdio>

#include "instruments/baro.h"
#include "instruments/imu.h"
#include "runtime.h"
#include "sim/clock.h"
#include "ui/settings/settings.h"

namespace {
  constexpr double G = 9.80665, CLIMB = 1.0, BANK_G = 0.3;  // 0.3 g sideways is a 17 degree bank
  double seconds = 0;

  struct Bump {
    double g, hz;
  };
  constexpr Bump BUMPS[] = {{.10, .23}, {.09, .41}, {.07, .67}};

  // Vertical bumps and the height they cause, so that pressure and acceleration agree.
  void flight(double t, double& height, double& climb, double& accelG) {
    height = 1000 + CLIMB * t;
    climb = CLIMB;
    accelG = 0;
    for (const auto& b : BUMPS) {
      const double w = 2 * M_PI * b.hz;
      accelG += b.g * sin(w * t);
      climb -= b.g * G / w * cos(w * t);
      height -= b.g * G / (w * w) * sin(w * t);
    }
  }

  void send(double ax, double az) {
    double height, climb, accelG;
    flight(seconds, height, climb, accelG);
    baro.on_receive(
        PressureUpdate(millis(), lround(101325 * pow(1 - height / 44331, 1 / .190264))));
    MotionUpdate m(millis());
    m.hasAcceleration = m.hasOrientation = true;
    m.ax = ax;
    m.az = az;
    imu.on_receive(m);
  }

  // Returns the average climb error over the last two minutes of four.
  double circle(double sensorError) {
    imu.wake();
    double error = 0;
    int samples = 0;
    const double begin = seconds;
    while (seconds - begin < 240) {
      sim::clock().advanceUs(50000);
      seconds += .05;
      double height, climb, accelG;
      flight(seconds, height, climb, accelG);
      send(BANK_G * (1 + sensorError), (1 + accelG) * (1 + sensorError));
      if (seconds - begin < 120) continue;
      assert(imu.velocityValid());
      error += imu.kalmanVelocity() - climb;
      ++samples;
    }
    return error / samples;
  }

  // One second of a single repeated sample. Returns whether learning was still allowed.
  bool learnsFrom(double ax, double az) {
    for (int i = 0; i < 20; ++i) {
      sim::clock().advanceUs(50000);
      seconds += .05;
      send(ax, az);
    }
    return imu.biasLearningAllowed();
  }
}  // namespace

int main() {
  sim::Runtime::Options options;
  options.httpPort = 0;
  options.speed = 0;
  options.acceptWarning = true;
  options.exitOnFatalError = true;
  options.statePath = "sim/build-tests/icm-climb-bias/state";
  options.cardRoot = "sim/build-tests/icm-climb-bias/card";
  sim::runtime().configure(options);
  sim::runtime().boot();
  settings.loadDefaults();
  baro.sleep();
  baro.wake();

  bool accurate = true;
  for (double sensorError : {-.05, 0., .05}) {
    const double error = circle(sensorError);
    fprintf(stderr, "ICM circling, sensor error %+.0f%%: climb error %+.3f m/s, learned %+.3f g\n",
            sensorError * 100, error, imu.accelerationBias() / G);
    accurate &= fabs(error) < .05 && fabs(imu.accelerationBias() / G - sensorError) < .01;
  }
  assert(accurate);

  // Rough air keeps learning. Hard shaking pauses it, and it then recovers.
  assert(learnsFrom(0, 1.4));
  assert(learnsFrom(0, .6));
  assert(!learnsFrom(0, 1.6));
  assert(!learnsFrom(0, 1));
  learnsFrom(0, 1);
  assert(learnsFrom(0, 1));
  assert(!learnsFrom(0, .4));

  // At startup, 1 g in total but only 0.8 g vertically means the orientation has not settled.
  imu.wake();
  assert(!learnsFrom(.6, .8));
  for (int i = 0; i < 3; ++i) learnsFrom(0, 1);
  assert(learnsFrom(0, 1));
  puts("ICM climb bias passed");
}
