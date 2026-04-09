#include "robot-config.h"

namespace {

// Update these ports to match your actual wiring on the V5 Brain.
const int kLeftFrontPort = PORT18;
const int kLeftMiddlePort = PORT20;
const int kLeftBackPort = PORT19;
const int kRightFrontPort = PORT9;
const int kRightMiddlePort = PORT8;
const int kRightBackPort = PORT10;
const int kImuPort = PORT5;
const int kVerticalTrackerPort = PORT4;
const int kHorizontalTrackerPort = PORT6;

// Drivetrain forward direction:
// Left: forward, reverse, reverse
// Right: reverse, forward, forward
constexpr bool kLeftFrontReversed = true;
constexpr bool kLeftMiddleReversed = false;
constexpr bool kLeftBackReversed = true;
constexpr bool kRightFrontReversed = false;
constexpr bool kRightMiddleReversed = true;
constexpr bool kRightBackReversed = false;

// Tracking wheel sensor direction can be flipped here if the readings are backwards.
constexpr bool kVerticalTrackerReversed = true;
constexpr bool kHorizontalTrackerReversed = false;
const brakeType kDriveStoppingMode = coast;

}  // namespace

brain Brain;
controller Controller1(primary);
competition Competition;

motor LeftFrontMotor(kLeftFrontPort, ratio6_1, kLeftFrontReversed);
motor LeftMiddleMotor(kLeftMiddlePort, ratio6_1, kLeftMiddleReversed);
motor LeftBackMotor(kLeftBackPort, ratio6_1, kLeftBackReversed);
motor RightFrontMotor(kRightFrontPort, ratio6_1, kRightFrontReversed);
motor RightMiddleMotor(kRightMiddlePort, ratio6_1, kRightMiddleReversed);
motor RightBackMotor(kRightBackPort, ratio6_1, kRightBackReversed);

motor_group LeftDrive(LeftFrontMotor, LeftMiddleMotor, LeftBackMotor);
motor_group RightDrive(RightFrontMotor, RightMiddleMotor, RightBackMotor);

inertial InertialSensor(kImuPort, turnType::left);
rotation VerticalTrackingRotation(kVerticalTrackerPort, kVerticalTrackerReversed);
rotation HorizontalTrackingRotation(kHorizontalTrackerPort, kHorizontalTrackerReversed);

void vexcodeInit(void) {
  LeftDrive.setStopping(kDriveStoppingMode);
  RightDrive.setStopping(kDriveStoppingMode);
  LeftDrive.resetPosition();
  RightDrive.resetPosition();
  VerticalTrackingRotation.resetPosition();
  HorizontalTrackingRotation.resetPosition();
}
