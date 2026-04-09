/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       Codex                                                     */
/*    Created:      30 March 2026                                             */
/*    Description:  VEXcode competition entrypoint                            */
/*                                                                            */
/*----------------------------------------------------------------------------*/
#include "vex.h"

using namespace vex;

namespace {

constexpr int kTelemetryRefreshMs = 100;
constexpr int kDriverLoopMs = 20;
constexpr double kManualDeadbandPct = 5.0;
constexpr bool kEnableLocalHybridMode = true;

vex::thread* localAutonomousThread = nullptr;
bool localAutonomousActive = false;
const char* currentModeLabel = "INIT";
const char* currentModeHint = "Calibrating";

void setScreenMode(const char* modeLabel, const char* modeHint) {
  currentModeLabel = modeLabel;
  currentModeHint = modeHint;
}

double motorGroupDistanceInches(vex::motor_group& motors) {
  const double revolutions = motors.position(vex::rotationUnits::deg) / 360.0;
  return revolutions * project::drivetrain().wheelDiameter * lemlib::kPi;
}

void runAutonomousRoutine() {
  lemlib::Chassis& drivebase = project::chassis();
  drivebase.setPose(0.0, 0.0, 0.0);

  drivebase.moveToPose(18.0, 18.0, 0.0, 4000, 50.0, true,10.0, 8.0, 1.0);
  //drivebase.moveToPoint(18.0, 0.0, 3000, 40.0, true,  6.0, 1.0);

  //drivebase.moveToPose(24.0, 0.0, 0.0, 1800, 40.0, true, 10.0, 8.0, 1.0);
  //drivebase.turnToPoint(18.0, 18.0, 3000, 40.0, 10.0, 3.0);
  //drivebase.moveToPoint(18.0, 18.0, 3000, 40.0, true, 6.0, 1.0);
  //drivebase.moveToPose(36.0, 18.0, 90.0, 2000, 75.0, true, 9.0, 8.0, 1.25);
  //drivebase.follow(project::DemoPath, 10.0, 5000, true, 12.0);
}

void applyDriverControlStep() {
  project::drivetrain().setBrake(coast);

  const double throttle = Controller1.Axis3.position(percentUnits::pct);
  const double steer = Controller1.Axis1.position(percentUnits::pct);
  const double leftPct = lemlib::clamp(throttle + steer, -100.0, 100.0);
  const double rightPct = lemlib::clamp(throttle - steer, -100.0, 100.0);

  project::drivetrain().tankVoltage(leftPct * 120.0, rightPct * 120.0);

  Brain.Screen.setCursor(10, 1);
  Brain.Screen.print("DRV T:%6.1f S:%6.1f L:%6.1f R:%6.1f   ", throttle, steer, leftPct, rightPct);
}

int localAutonomousEntry() {
  localAutonomousActive = true;
  setScreenMode("LOCAL AUTO", "A=restart  B/joystick=driver");
  runAutonomousRoutine();
  localAutonomousActive = false;
  setScreenMode("LOCAL DRIVER", "A=auto  B=cancel");
  return 0;
}

void stopLocalAutonomous() {
  project::chassis().cancelAllMotions();
  project::drivetrain().stop();

  if (localAutonomousThread != nullptr) {
    localAutonomousThread->interrupt();
    delete localAutonomousThread;
    localAutonomousThread = nullptr;
  }

  localAutonomousActive = false;
}

void startLocalAutonomous() {
  stopLocalAutonomous();
  localAutonomousThread = new vex::thread(localAutonomousEntry);
}

void runLocalHybridControl() {
  bool lastA = false;
  bool lastB = false;

  setScreenMode("LOCAL DRIVER", "A=auto  B=cancel");

  while (!Competition.isCompetitionSwitch() && !Competition.isFieldControl()) {
    const bool aPressed = Controller1.ButtonA.pressing();
    const bool bPressed = Controller1.ButtonB.pressing();
    const double throttle = Controller1.Axis3.position(percentUnits::pct);
    const double steer = Controller1.Axis1.position(percentUnits::pct);
    const bool manualOverride = std::fabs(throttle) > kManualDeadbandPct || std::fabs(steer) > kManualDeadbandPct;

    if (aPressed && !lastA) {
      startLocalAutonomous();
    }

    if (((bPressed && !lastB) || manualOverride) && localAutonomousActive) {
      stopLocalAutonomous();
    }

    if (!localAutonomousActive) {
      setScreenMode("LOCAL DRIVER", "A=auto  B=cancel");
      applyDriverControlStep();
    } else {
      setScreenMode("LOCAL AUTO", "A=restart  B/joystick=driver");
    }

    lastA = aPressed;
    lastB = bPressed;
    vex::this_thread::sleep_for(kDriverLoopMs);
  }

  stopLocalAutonomous();
  setScreenMode("READY", "Waiting for competition mode");
}

int odomTelemetryTask() {
  while (true) {
    lemlib::Chassis& drivebase = project::chassis();
    const lemlib::Pose pose = drivebase.getPose();
    const double imuRotation = InertialSensor.rotation(vex::rotationUnits::deg);
    const double imuHeading = InertialSensor.heading(vex::rotationUnits::deg);
    const double verticalDegrees = VerticalTrackingRotation.position(vex::rotationUnits::deg);
    const double horizontalDegrees = HorizontalTrackingRotation.position(vex::rotationUnits::deg);
    const double verticalInches = project::verticalTrackingWheel().position();
    const double horizontalInches = project::horizontalTrackingWheel().position();
    const double leftDriveDegrees = LeftDrive.position(vex::rotationUnits::deg);
    const double rightDriveDegrees = RightDrive.position(vex::rotationUnits::deg);
    const double leftDriveInches = motorGroupDistanceInches(LeftDrive);
    const double rightDriveInches = motorGroupDistanceInches(RightDrive);

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("POSE X:%6.2f Y:%6.2f", pose.x, pose.y);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("POSE H:%6.2f", pose.theta);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("IMU  R:%7.2f H:%7.2f", imuRotation, imuHeading);
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("VTRK D:%7.2f I:%6.2f", verticalDegrees, verticalInches);
    Brain.Screen.setCursor(5, 1);
    Brain.Screen.print("HTRK D:%7.2f I:%6.2f", horizontalDegrees, horizontalInches);
    Brain.Screen.setCursor(6, 1);
    Brain.Screen.print("LDRV D:%7.2f I:%6.2f", leftDriveDegrees, leftDriveInches);
    Brain.Screen.setCursor(7, 1);
    Brain.Screen.print("RDRV D:%7.2f I:%6.2f", rightDriveDegrees, rightDriveInches);
    Brain.Screen.setCursor(8, 1);
    Brain.Screen.print("ERR  %s", drivebase.lastError()[0] == '\0' ? "none" : drivebase.lastError());
    Brain.Screen.setCursor(9, 1);
    Brain.Screen.print("MODE %s                            ", currentModeLabel);
    Brain.Screen.setCursor(11, 1);
    Brain.Screen.print("%s                            ", currentModeHint);

    printf("\033[2J\033[H");
    printf("=== ODOM DEBUG ===\n");
    printf("Pose      X:%7.2f  Y:%7.2f  H:%7.2f\n", pose.x, pose.y, pose.theta);
    printf("IMU       rot:%7.2f  heading:%7.2f\n", imuRotation, imuHeading);
    printf("VTracker  deg:%7.2f  inch:%7.2f\n", verticalDegrees, verticalInches);
    printf("HTracker  deg:%7.2f  inch:%7.2f\n", horizontalDegrees, horizontalInches);
    printf("LeftDrive deg:%7.2f  inch:%7.2f\n", leftDriveDegrees, leftDriveInches);
    printf("RightDrv  deg:%7.2f  inch:%7.2f\n", rightDriveDegrees, rightDriveInches);
    printf("Motion    %s\n", drivebase.isInMotion() ? "running" : "idle");
    printf("Error     %s\n", drivebase.lastError()[0] == '\0' ? "none" : drivebase.lastError());
    fflush(stdout);

    vex::this_thread::sleep_for(kTelemetryRefreshMs);
  }

  return 0;
}

void pre_auton() {
  setScreenMode("INIT", "Calibrating");
  vexcodeInit();
  project::chassis().calibrate();
  setScreenMode("READY", "A=auto in local mode");
}

void autonomous() {
  stopLocalAutonomous();
  setScreenMode("COMP AUTO", "Competition autonomous");
  runAutonomousRoutine();
}

void drivercontrol() {
  setScreenMode("COMP DRIVER", "Competition driver control");

  while (true) {
    applyDriverControlStep();
    vex::this_thread::sleep_for(kDriverLoopMs);
  }
}

}  // namespace

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(drivercontrol);

  vex::thread telemetryThread(odomTelemetryTask);

  pre_auton();

  while (true) {
    if (kEnableLocalHybridMode && !Competition.isCompetitionSwitch() && !Competition.isFieldControl()) {
      runLocalHybridControl();
    }

    vex::this_thread::sleep_for(100);
  }
}
