#pragma once

#include <cmath>

namespace lemlib {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLoopDtSeconds = 0.010;
constexpr int kLoopDtMs = 10;

inline double clamp(double value, double minimum, double maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

inline double toRadians(double degrees) {
  return degrees * kPi / 180.0;
}

inline double toDegrees(double radians) {
  return radians * 180.0 / kPi;
}

inline double normalizeAngle(double degrees) {
  while (degrees >= 180.0) degrees -= 360.0;
  while (degrees < -180.0) degrees += 360.0;
  return degrees;
}

inline double wrapAngle360(double degrees) {
  while (degrees >= 360.0) degrees -= 360.0;
  while (degrees < 0.0) degrees += 360.0;
  return degrees;
}

inline double angleError(double target, double current) {
  return normalizeAngle(target - current);
}

inline double magnitude(double x, double y) {
  return std::sqrt((x * x) + (y * y));
}

inline double distance(double x1, double y1, double x2, double y2) {
  return magnitude(x2 - x1, y2 - y1);
}

inline double interpolate(double a, double b, double t) {
  return a + ((b - a) * clamp(t, 0.0, 1.0));
}

inline double interpolateAngle(double start, double end, double t) {
  return normalizeAngle(start + (angleError(end, start) * clamp(t, 0.0, 1.0)));
}

inline double applyMinimumMagnitude(double value, double minimumMagnitude) {
  if (std::fabs(value) < 1e-6 || minimumMagnitude <= 0.0) return value;
  if (std::fabs(value) >= minimumMagnitude) return value;
  return value > 0.0 ? minimumMagnitude : -minimumMagnitude;
}

struct Pose {
  double x;
  double y;
  double theta;

  Pose() : x(0.0), y(0.0), theta(0.0) {}
  Pose(double xIn, double yIn, double thetaIn) : x(xIn), y(yIn), theta(thetaIn) {}
};

inline double distance(const Pose& a, const Pose& b) {
  return distance(a.x, a.y, b.x, b.y);
}

}  // namespace lemlib
