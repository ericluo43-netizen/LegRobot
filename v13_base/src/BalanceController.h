#pragma once
#include <math.h>
#include <stdint.h>

struct BalanceController {
  char mode = 'X';
  char requested = 'X';
  bool hasReference = false;
  bool driveCentered = true;
  float reference = 0;
  float pitchOffset = 0;
  float pitchControl = 0;
  float rateControl = 0;
  float speedControl = 0;
  float positionControl = 0;
  uint32_t releaseMs = 0;
  uint32_t quietSince = 0;
  bool timingQuiet = false;
  bool settled = false;
  bool pitchWithinLimit = true;
  bool rateWithinLimit = true;
  bool speedWithinLimit = true;
  float spinOutput = 0;
  uint32_t driftSince = 0;
  int driftDirection = 0;
  uint32_t spinUpdateMs = 0;

  static float bounded(float value, float limit) {
    return fmaxf(-limit, fminf(value, limit));
  }

  void interrupt() {
    hasReference = false;
    timingQuiet = false;
    settled = false;
    pitchWithinLimit = rateWithinLimit = speedWithinLimit = true;
    pitchOffset = 0;
    pitchControl = rateControl = speedControl = positionControl = 0;
    spinOutput = 0;
    driftDirection = 0;
  }

  float spinAssist(uint32_t now, bool enabled, bool driving, bool turning,
                   float angle, float rate, float speed, float commonOutput) {
    const float seconds = fminf(now - spinUpdateMs, 50U) * 0.001f;
    spinUpdateMs = now;
    const bool eligible = enabled && mode == 'B' && !driving && !turning &&
                          fabsf(angle) < 6 && fabsf(rate) < 10 &&
                          fabsf(speed) >= 0.8f;
    if (eligible) {
      const int direction = speed > 0 ? 1 : -1;
      if (driftDirection != direction) {
        driftDirection = direction;
        driftSince = now;
      }
    } else {
      driftDirection = 0;
    }
    // Preserve the common pitch command. Differential voltage uses only headroom.
    const float headroom = fmaxf(0, 8 - fabsf(commonOutput) * 0.5f);
    const float target = driftDirection && now - driftSince >= 500
                       ? driftDirection * fminf(1.0f, headroom) : 0;
    const float step = 2 * seconds;
    spinOutput += bounded(target - spinOutput, step);
    return bounded(spinOutput, headroom);
  }

  float update(uint32_t now, bool drive, bool turning, float angle, float rate,
               float wheel, float speed, float desiredSpeed, float heightBase,
               float pitchGain, float rateGain, float speedGain, float positionGain) {
    const bool released = !drive && !driveCentered;
    driveCentered = !drive;
    if (released) releaseMs = now;
    speedWithinLimit = fabsf(speed) < 0.5f;
    rateWithinLimit = fabsf(rate) < 10;
    pitchWithinLimit = fabsf(angle) < 6;
    const bool quiet = !drive && !turning && speedWithinLimit &&
                       rateWithinLimit && pitchWithinLimit;
    if (quiet && !timingQuiet) quietSince = now;
    timingQuiet = quiet;
    settled = quiet && now - quietSince >= 200;
    if (settled && requested != mode) {
      mode = requested;
      hasReference = false;
    }

    if (drive || turning || mode == 'A') {
      hasReference = false;
    } else if (mode == 'B' && released) {
      // Constant deceleration of 18 rad/s^2; cap the projected travel at 2 rad.
      reference = wheel + bounded(speed * fabsf(speed) / 36.0f, 2);
      hasReference = true;
    } else if (!hasReference && settled) {
      reference = wheel;
      hasReference = true;
    }

    const float positionTerm = hasReference ? bounded(positionGain * (wheel - reference), 4) : 0;
    positionControl = positionTerm;
    const float speedError = speed - (drive ? desiredSpeed : 0);
    float stopCorrectionScale = 1.0f;
    float stopCorrectionMax = 1.0f;
    switch (mode) {
      case 'Y': stopCorrectionMax = 1.05f; break;
      case 'A': stopCorrectionMax = 1.06f; break;
      case 'B': stopCorrectionMax = 1.07f; break;
      default: break;
    }
    if (!drive && !turning && !speedWithinLimit && stopCorrectionMax > 1.0f) {
      const float speedProgress = fmaxf(0, fminf((fabsf(speed) - 0.5f) / 14.5f, 1));
      stopCorrectionScale = 1.03f + (stopCorrectionMax - 1.03f) * speedProgress;
    }
    const float correctedSpeedError = speedError * stopCorrectionScale;
    pitchOffset = 0;
    float translation = 0;
    if (mode == 'Y' || mode == 'A') {
      // Positive wheel speed with neutral stick calls for a backward lean.
      pitchOffset = bounded(-0.7f * correctedSpeedError - positionTerm, 6);
      if (mode == 'A') {
        const float extension = fmaxf(0, fminf((45 - heightBase) / 40, 1));
        pitchGain *= 1 + 0.15f * extension;
      }
    } else {
      translation = bounded(speedGain * correctedSpeedError, 8) + positionTerm;
    }
    speedControl = bounded(speedGain * correctedSpeedError, 8);
    const float pitchError = angle - pitchOffset;
    float pitchOutput = bounded(pitchGain * pitchError, 8);
    if (!drive && !turning && fabsf(pitchError) >= 12.0f) {
      pitchOutput *= 0.5f;
    }
    pitchControl = pitchOutput;
    rateControl = bounded(rateGain * rate, 8);
    return pitchControl + rateControl + translation;
  }
};
