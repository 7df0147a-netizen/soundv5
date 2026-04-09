#include "lemlib/pid.h"

#include <cmath>

namespace lemlib {

ControllerSettings::ControllerSettings(
    double p,
    double i,
    double d,
    double antiWindup,
    double smallRange,
    int smallTimeoutMs,
    double largeRange,
    int largeTimeoutMs,
    double slewStep)
    : kP(p),
      kI(i),
      kD(d),
      antiWindupRange(antiWindup),
      smallErrorRange(smallRange),
      smallErrorTimeout(smallTimeoutMs),
      largeErrorRange(largeRange),
      largeErrorTimeout(largeTimeoutMs),
      slew(slewStep) {}

PID::PID()
    : controllerSettings(),
      integral(0.0),
      previousError(0.0),
      previousOutput(0.0),
      firstUpdate(true) {}

PID::PID(const ControllerSettings& settings) : PID() {
  controllerSettings = settings;
}

void PID::setSettings(const ControllerSettings& settings) {
  controllerSettings = settings;
  reset();
}

const ControllerSettings& PID::settings() const {
  return controllerSettings;
}

void PID::reset() {
  integral = 0.0;
  previousError = 0.0;
  previousOutput = 0.0;
  firstUpdate = true;
}

double PID::update(double error, double dtSeconds) {
  const bool integralAllowed = controllerSettings.antiWindupRange <= 0.0 || std::fabs(error) <= controllerSettings.antiWindupRange;
  if (integralAllowed && dtSeconds > 0.0) {
    integral += error * dtSeconds;
  } else {
    integral = 0.0;
  }

  const double derivative = firstUpdate || dtSeconds <= 0.0 ? 0.0 : ((error - previousError));
  double output = (controllerSettings.kP * error) + (controllerSettings.kI * integral) + (controllerSettings.kD * derivative);

  if (controllerSettings.slew > 0.0) {
    const double delta = output - previousOutput;
    if (delta > controllerSettings.slew) output = previousOutput + controllerSettings.slew;
    if (delta < -controllerSettings.slew) output = previousOutput - controllerSettings.slew;
  }

  previousError = error;
  previousOutput = output;
  firstUpdate = false;
  return output;
}

ExitCondition::ExitCondition()
    : controllerSettings(),
      smallWindowActive(false),
      largeWindowActive(false),
      smallWindowStartMs(0),
      largeWindowStartMs(0),
      settled(false) {}

ExitCondition::ExitCondition(const ControllerSettings& settings) : ExitCondition() {
  controllerSettings = settings;
}

void ExitCondition::setSettings(const ControllerSettings& settings) {
  controllerSettings = settings;
  reset();
}

void ExitCondition::reset() {
  smallWindowActive = false;
  largeWindowActive = false;
  smallWindowStartMs = 0;
  largeWindowStartMs = 0;
  settled = false;
}

void ExitCondition::update(double error, unsigned int nowMs) {
  const double absoluteError = std::fabs(error);

  if (controllerSettings.smallErrorTimeout > 0 && absoluteError <= controllerSettings.smallErrorRange) {
    if (!smallWindowActive) {
      smallWindowActive = true;
      smallWindowStartMs = nowMs;
    }
  } else {
    smallWindowActive = false;
  }

  if (controllerSettings.largeErrorTimeout > 0 && absoluteError <= controllerSettings.largeErrorRange) {
    if (!largeWindowActive) {
      largeWindowActive = true;
      largeWindowStartMs = nowMs;
    }
  } else {
    largeWindowActive = false;
  }

  const bool smallSettled = smallWindowActive && (nowMs - smallWindowStartMs >= static_cast<unsigned int>(controllerSettings.smallErrorTimeout));
  const bool largeSettled = largeWindowActive && (nowMs - largeWindowStartMs >= static_cast<unsigned int>(controllerSettings.largeErrorTimeout));

  settled = smallSettled || largeSettled;
}

bool ExitCondition::isSettled() const {
  return settled;
}

}  // namespace lemlib
