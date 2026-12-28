#pragma once

#include <Arduino.h>

#include "dispatch/message_sink.h"
#include "dispatch/message_source.h"
#include "dispatch/message_types.h"
#include "instruments/g_load_tracker.h"
#include "math/flat_acceleration_bias.h"
#include "math/kalman.h"

#define POSITION_MEASURE_STANDARD_DEVIATION 0.1f
#define ACCELERATION_MEASURE_STANDARD_DEVIATION 0.3f

class IMU : public MessageSink<IMU, MotionUpdate>, public IMessageSource {
 public:
  IMU();

  void wake(GLoadTracker::ResetReason reason = GLoadTracker::ResetReason::Unspecified);

  // MessageSink<IMU, MotionUpdate>
  void on_receive(const MotionUpdate& msg);
  void on_receive_unknown(const etl::imessage& msg) {}

  // IMessageSource
  void publishTo(etl::imessage_bus* bus) { bus_ = bus; }
  void stopPublishing() { bus_ = nullptr; }

  bool accelValid();
  float getAccel();

  // Filtered g-load extremes for flight statistics (see GLoadTracker)
  GLoadTracker& gLoad() { return gLoad_; }

  bool velocityValid();
  float getVelocity();

  uint16_t gravityInitSamplesRemaining() const;
  float gravityEstimate() const;
  float verticalAccel() const;
  float kalmanAccelInput() const;
  bool kalmanValid() const;
  float kalmanPosition() const;
  float kalmanVelocity() const;
  float kalmanAcceleration() const;
  float accelerationBias() const { return kalmanvert_.getAccelerationBias(); }
  bool biasLearningAllowed() const { return biasLearningAllowed_; }
  void setAccelerationBiasReference(const FlatAccelerationBias& reference) {
    flatBiasReference_ = reference;
  }
  unsigned long lastMotionTime() const { return lastMotionTime_; }
  float lastWorldVerticalAccel() const;
  bool worldVerticalAccelValid() const;
  uint32_t motionSampleCount() const;
  uint32_t motionSampleBaroNotReadyCount() const;
  uint32_t motionSampleMissingFieldsCount() const;
  uint32_t motionSampleProcessedCount() const;
  uint32_t motionSampleRejectedQuaternionCount() const;
  uint32_t kalmanUpdateSampleCount() const;
  uint16_t startupSamplesCompleted() const;
  uint16_t startupSamplesRequired() const;

 private:
  void processMotion(const MotionUpdate& m);
  void processGravity(const MotionUpdate& m);
  void updateBiasLearning(bool disturbed, uint32_t t);
  bool startupReadinessTimedOut() const;

  etl::imessage_bus* bus_ = nullptr;

  // Kalman filter object for vertical climb rate and position
  KalmanFilterPA kalmanvert_;
  FlatAccelerationBias flatBiasReference_;

  uint16_t kalmanStartupSamplesRemaining_;

  double accelVert_;
  double kalmanAccelVert_ = 0.0;
  bool validAccelVert_ = false;

  double accelTot_;
  bool validAccelTot_ = false;
  GLoadTracker gLoad_;

  // Strength of gravity in g: nominal on the ICM, measured by SFLP on the LSM6DSV
  double gravity_ = 1.0;

  float lastWorldVerticalAccel_ = 0.0;
  unsigned long lastMotionTime_ = 0;
  bool validLastWorldVerticalAccel_ = false;

  uint32_t motionSampleCount_ = 0;
  uint32_t motionSampleBaroNotReadyCount_ = 0;
  uint32_t motionSampleMissingFieldsCount_ = 0;
  uint32_t motionSampleProcessedCount_ = 0;
  uint32_t motionSampleRejectedQuaternionCount_ = 0;
  uint32_t kalmanUpdateSampleCount_ = 0;
  uint16_t startupNonVertSamples_ = 0;
  uint32_t startupReadinessStartMs_ = 0;
  bool gravityVectorMode_ = false;
  bool haveMotionTime_ = false;
  uint32_t lastPressureTime_ = 0;
  uint32_t lastKalmanTime_ = 0;
  double kalmanTime_ = 0;
  bool biasLearningAllowed_ = true, haveBiasDisturbance_ = false;
  uint32_t lastBiasDisturbance_ = 0;
};
extern IMU imu;
