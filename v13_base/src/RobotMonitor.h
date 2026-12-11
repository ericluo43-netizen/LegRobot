#pragma once

#include <stdint.h>

enum class JumpEvent : uint8_t {
  None = 0, Charge = 1, Extend = 2, Retract = 4, Complete = 8, Cancel = 16
};

enum class ServoReleaseStatus : uint8_t {
  Unknown, Waiting, Released, WriteFailed
};

struct ServoMonitorSample {
  int16_t target;
  int16_t position;
  int8_t moving; // -1 when feedback is unavailable
  ServoReleaseStatus release;
};

struct RobotMonitorSample {
  float batteryV;
  float pitchDeg;
  float accelZ;
  float wheelRadPerSec;
  int16_t leftTarget;
  int16_t rightTarget;
  int16_t chargeCount;
  int16_t jumpCount;
  bool controllerReady;
  bool robotEnabled;
  float pitchTargetDeg;
  float pitchRateDegPerSec;
  float motor1TargetV;
  float motor2TargetV;
  bool seated;
  bool standingUp;
  bool attitudeProtection;
  bool fallDetected;
  bool obstacleArmed;
  bool obstacleActive;
  bool superBalance;
  bool actionActive;
  float rollDeg;
  char mode, requested;
  bool driveCentered;
  uint32_t releaseMs;
  float wheelAngle, positionReference;
  float assistOffset, manualBase;
  bool assistRaising, turning;
  ServoMonitorSample leftServo, rightServo;
  float motor1AngleRad, motor2AngleRad;
  float motor1RadPerSec, motor2RadPerSec;
  bool pitchWithinLimit, rateWithinLimit, speedWithinLimit;
  float pitchControl, rateControl, speedControl, positionControl;
  float balanceOutput, yawOutput, desiredWheelSpeed;
};

void startRobotMonitor();
void publishRobotMonitor(const RobotMonitorSample& sample, uint8_t events);

#include "ActionStep.h"

// The web task queues commands, and the main loop owns all actuator state.
void setActionConsoleState(bool enabled, bool busy);
bool takeConsoleStep(ActionStep& step);
bool takeConsoleStop();
