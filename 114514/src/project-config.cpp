#include "project-config.h"

#include "robot-config.h"

namespace project {

namespace {

// Tank-drive LemLib configuration.
// Replace these with your real wheel diameter, track width, and tracker offsets before tuning.
constexpr double kTrackWidth = 11.6875;
constexpr double kDriveWheelDiameter = 3.25;
constexpr double kTrackingWheelDiameter = 2;
constexpr double kVerticalOffset = -1.59375;
constexpr double kHorizontalOffset = 0.65625;
constexpr double kHorizontalDrift = 0.0;
constexpr double kTrackingWheelGearRatio = 1.0;
constexpr bool kVerticalTrackingWheelReversed = true;
constexpr bool kHorizontalTrackingWheelReversed = false;

}  // namespace

// Copy paths/demo_path.txt onto the V5 Brain SD card root as demo_path.txt.
PATH_ASSET(DemoPath, "demo_path.txt");

lemlib::TrackingWheel& verticalTrackingWheel() {
  static lemlib::TrackingWheel wheel(
      &VerticalTrackingRotation,
      kTrackingWheelDiameter,
      kVerticalOffset,
      kTrackingWheelGearRatio,
      kVerticalTrackingWheelReversed);
  return wheel;
}

lemlib::TrackingWheel& horizontalTrackingWheel() {
  static lemlib::TrackingWheel wheel(
      &HorizontalTrackingRotation,
      kTrackingWheelDiameter,
      kHorizontalOffset,
      kTrackingWheelGearRatio,
      kHorizontalTrackingWheelReversed);
  return wheel;
}

lemlib::OdomSensors& odomSensors() {
  // Recommended sensor set: 1 IMU + 1 vertical tracker + 1 horizontal tracker.
  static lemlib::OdomSensors sensors(&verticalTrackingWheel(), nullptr, &horizontalTrackingWheel(), nullptr, &InertialSensor);
  return sensors;
}

lemlib::Drivetrain& drivetrain() {
  static lemlib::Drivetrain drive(&LeftDrive, &RightDrive, kTrackWidth, kDriveWheelDiameter, 600.0, kHorizontalDrift, coast);
  return drive;
}

const lemlib::ControllerSettings& lateralController() {
  static const lemlib::ControllerSettings settings(
      620.0,
      0.0,
      1050.0,
      10.0,
      0.5,
      150,
      1.5,
      220,
      900.0);
  return settings;
}

const lemlib::ControllerSettings& angularController() {
  static const lemlib::ControllerSettings settings(
      58.0,
      0.0,
      165.0,
      12.0,
      0.9,
      120,
      2.5,
      200,
      360.0);
  return settings;
}

const lemlib::ExpoDriveCurve& throttleCurve() {
  static const lemlib::ExpoDriveCurve curve(1.55, 5.0, 10.0, 100.0);
  return curve;
}

const lemlib::ExpoDriveCurve& steerCurve() {
  static const lemlib::ExpoDriveCurve curve(1.35, 5.0, 8.0, 100.0);
  return curve;
}

lemlib::Chassis& chassis() {
  static lemlib::Chassis drivebase(drivetrain(), lateralController(), angularController(), odomSensors());
  static bool configured = false;
  if (!configured) {
    drivebase.setDriveCurves(&throttleCurve(), &steerCurve());
    configured = true;
  }
  return drivebase;
}

}  // namespace project
