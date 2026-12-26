// Runs Leaf's real climb filter over simulated sensor samples: replay_climb <in> <out> <gravity 0|1>
//
// Build it with `make -C sim replay-climb`.  Each input sample is ten little-endian floats: specific
// force (g, device axes), orientation quaternion x/y/z, gravity direction (g, device axes) and
// pressure (Pa), at 20 Hz.  Each output sample is four floats: one-second average climb (m/s), the
// value logged as VAR, Kalman climb (m/s), learned gravity (g) or acceleration bias (m/s^2), and
// whether the filter could learn from that sample.
#include <Arduino.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "instruments/baro.h"
#include "instruments/imu.h"
#include "runtime.h"
#include "sim/clock.h"
#include "ui/settings/settings.h"

int main(int argc, char** argv) {
  assert(argc == 4);
  const bool gravityVector = atoi(argv[3]);
  FILE* in = fopen(argv[1], "rb");
  FILE* out = fopen(argv[2], "wb");
  assert(in && out);

  sim::Runtime::Options options;
  options.httpPort = 0;
  options.speed = 0;
  options.acceptWarning = true;
  options.exitOnFatalError = true;
  options.statePath = std::string(argv[2]) + ".state";
  options.cardRoot = std::string(argv[2]) + ".card";
  sim::runtime().configure(options);
  sim::runtime().boot();
  settings.loadDefaults();
  baro.sleep();
  baro.wake();
  imu.wake();

  float s[10];
  uint32_t accepted = imu.gravityUpdateAcceptedCount();
  while (fread(s, sizeof(float), 10, in) == 10) {
    sim::clock().advanceUs(50000);
    baro.on_receive(PressureUpdate(millis(), lround(s[9])));
    MotionUpdate m(millis());
    m.hasAcceleration = true;
    m.ax = s[0];
    m.ay = s[1];
    m.az = s[2];
    m.hasOrientation = !gravityVector;
    m.qx = s[3];
    m.qy = s[4];
    m.qz = s[5];
    m.hasGravity = gravityVector;
    m.gx = s[6];
    m.gy = s[7];
    m.gz = s[8];
    imu.on_receive(m);
    const uint32_t nowAccepted = imu.gravityUpdateAcceptedCount();
    const float result[4] = {
        baro.climbRate1SecAverageValid() ? baro.climbRate1SecAverage() / 100.0f : NAN,
        imu.velocityValid() ? imu.kalmanVelocity() : NAN,
        gravityVector ? imu.accelerationBias() : imu.gravityEstimate(),
        gravityVector ? float(imu.biasLearningAllowed()) : float(nowAccepted != accepted)};
    accepted = nowAccepted;
    fwrite(result, sizeof(float), 4, out);
  }
  fclose(in);
  fclose(out);
}
