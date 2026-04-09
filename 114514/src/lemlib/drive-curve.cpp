#include "lemlib/drive-curve.h"

#include <cmath>

namespace lemlib {

DriveCurve::DriveCurve(double deadband, double minimumOutput, double maximumOutput)
    : deadband(deadband), minimumOutput(minimumOutput), maximumOutput(maximumOutput) {}

double DriveCurve::removeDeadband(double input) const {
  if (std::fabs(input) <= deadband) return 0.0;

  const double magnitude = (std::fabs(input) - deadband) / (100.0 - deadband);
  return clamp(magnitude, 0.0, 1.0) * (input > 0.0 ? 1.0 : -1.0);
}

double DriveCurve::applyOutputLimits(double input, double magnitude) const {
  if (std::fabs(input) <= deadband || magnitude <= 0.0) return 0.0;

  const double clampedMagnitude = clamp(magnitude, 0.0, 1.0) * maximumOutput;
  const double withMinimum = clampedMagnitude < minimumOutput ? minimumOutput : clampedMagnitude;
  return input > 0.0 ? withMinimum : -withMinimum;
}

ExpoDriveCurve::ExpoDriveCurve(double gain, double deadband, double minimumOutput, double maximumOutput)
    : DriveCurve(deadband, minimumOutput, maximumOutput), gain(gain) {}

double ExpoDriveCurve::curve(double input) const {
  const double normalized = removeDeadband(input);
  if (std::fabs(normalized) < 1e-6) return 0.0;

  const double magnitude = std::fabs(normalized);
  double shapedMagnitude = magnitude;

  if (gain > 1e-6) {
    const double denominator = std::exp(gain) - 1.0;
    shapedMagnitude = denominator <= 1e-6 ? magnitude : ((std::exp(gain * magnitude) - 1.0) / denominator);
  }

  return applyOutputLimits(normalized, shapedMagnitude);
}

}  // namespace lemlib
