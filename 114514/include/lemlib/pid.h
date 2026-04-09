#pragma once

#include "lemlib/pose.h"

namespace lemlib {

struct ControllerSettings {
  double kP;
  double kI;
  double kD;
  double antiWindupRange;
  double smallErrorRange;
  int smallErrorTimeout;
  double largeErrorRange;
  int largeErrorTimeout;
  double slew;

  ControllerSettings(
      double p = 0.0,
      double i = 0.0,
      double d = 0.0,
      double antiWindup = 0.0,
      double smallRange = 0.0,
      int smallTimeoutMs = 0,
      double largeRange = 0.0,
      int largeTimeoutMs = 0,
      double slewStep = 0.0);
};

class PID {
 public:
  PID();
  explicit PID(const ControllerSettings& settings);

  void setSettings(const ControllerSettings& settings);
  const ControllerSettings& settings() const;
  void reset();
  double update(double error, double dtSeconds = kLoopDtSeconds);

 private:
  ControllerSettings controllerSettings;
  double integral;
  double previousError;
  double previousOutput;
  bool firstUpdate;
};

class ExitCondition {
 public:
  ExitCondition();
  explicit ExitCondition(const ControllerSettings& settings);

  void setSettings(const ControllerSettings& settings);
  void reset();
  void update(double error, unsigned int nowMs);
  bool isSettled() const;

 private:
  ControllerSettings controllerSettings;
  bool smallWindowActive;
  bool largeWindowActive;
  unsigned int smallWindowStartMs;
  unsigned int largeWindowStartMs;
  bool settled;
};

}  // namespace lemlib
