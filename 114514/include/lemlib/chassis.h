#pragma once

#include "v5_cpp.h"

#include "lemlib/drive-curve.h"
#include "lemlib/path.h"
#include "lemlib/pid.h"

namespace lemlib {

enum class AngularDirection { AUTO, CW, CCW };
enum class DriveSide { LEFT, RIGHT };

struct TrackingWheel {
  vex::rotation* sensor;
  double wheelDiameter;
  double offset;
  double gearRatio;
  bool reversed;

  TrackingWheel(
      vex::rotation* sensorIn = nullptr,
      double wheelDiameterIn = 2.75,
      double offsetIn = 0.0,
      double gearRatioIn = 1.0,
      bool reversedIn = false);

  double position() const;
  void reset() const;
  bool installed() const;
};

struct OdomSensors {
  TrackingWheel* vertical1;
  TrackingWheel* vertical2;
  TrackingWheel* horizontal1;
  TrackingWheel* horizontal2;
  vex::inertial* imu;

  OdomSensors(
      TrackingWheel* vertical1In = nullptr,
      TrackingWheel* vertical2In = nullptr,
      TrackingWheel* horizontal1In = nullptr,
      TrackingWheel* horizontal2In = nullptr,
      vex::inertial* imuIn = nullptr);
};

struct Drivetrain {
  vex::motor_group* leftMotors;
  vex::motor_group* rightMotors;
  double trackWidth;
  double wheelDiameter;
  double cartridgeRpm;
  double horizontalDrift;
  vex::brakeType brakeMode;

  Drivetrain(
      vex::motor_group* leftIn = nullptr,
      vex::motor_group* rightIn = nullptr,
      double trackWidthIn = 11.5,
      double wheelDiameterIn = 2.75,
      double cartridgeRpmIn = 600.0,
      double horizontalDriftIn = 0.0,
      vex::brakeType brakeModeIn = vex::brakeType::brake);

  void setBrake(vex::brakeType mode) const;
  void tankVoltage(double leftMillivolts, double rightMillivolts) const;
  void stop() const;
};

class Chassis {
 public:
  Chassis(
      Drivetrain& drivetrain,
      const ControllerSettings& lateralSettings,
      const ControllerSettings& angularSettings,
      OdomSensors& sensors);
  ~Chassis();

  void startThreads();
  void stopThreads();
  void calibrate();

  void setPose(const Pose& pose);
  void setPose(double x, double y, double theta);
  Pose getPose() const;

  void setDriveCurves(const DriveCurve* throttleCurve, const DriveCurve* steerCurve);

  void turnToHeading(
      double heading,
      int timeoutMs = 1000,
      double maxSpeedPct = 100.0,
      double minSpeedPct = 0.0,
      double earlyExitRange = 1.0,
      AngularDirection direction = AngularDirection::AUTO);
  void turnToPoint(
      double x,
      double y,
      int timeoutMs = 1000,
      double maxSpeedPct = 100.0,
      double minSpeedPct = 0.0,
      double earlyExitRange = 1.0,
      AngularDirection direction = AngularDirection::AUTO);
  void swingToHeading(
      double heading,
      DriveSide lockedSide,
      int timeoutMs = 1000,
      double maxSpeedPct = 100.0,
      double minSpeedPct = 0.0,
      double earlyExitRange = 1.0,
      AngularDirection direction = AngularDirection::AUTO);
  void swingToPoint(
      double x,
      double y,
      DriveSide lockedSide,
      int timeoutMs = 1000,
      double maxSpeedPct = 100.0,
      double minSpeedPct = 0.0,
      double earlyExitRange = 1.0,
      AngularDirection direction = AngularDirection::AUTO);
  void moveToPoint(
      double x,
      double y,
      int timeoutMs = 2000,
      double maxSpeedPct = 100.0,
      bool forwards = true,
      double minSpeedPct = 0.0,
      double earlyExitRange = 1.0);
  void moveToPose(
      double x,
      double y,
      double theta,
      int timeoutMs = 3000,
      double maxSpeedPct = 100.0,
      bool forwards = true,
      double lead = 10.0,
      double minSpeedPct = 0.0,
      double earlyExitRange = 1.0);
  bool follow(
      const PathAsset& asset,
      double lookahead,
      int timeoutMs,
      bool forwards = true,
      double minSpeedPct = 0.0);

  void cancelMotion();
  void cancelAllMotions();
  bool isInMotion() const;

  void tank(double leftInputPct, double rightInputPct, const DriveCurve* leftCurve = nullptr, const DriveCurve* rightCurve = nullptr);
  void arcade(double throttleInputPct, double steerInputPct, const DriveCurve* throttleCurve = nullptr, const DriveCurve* steerCurve = nullptr);
  void curvature(double throttleInputPct, double steerInputPct, const DriveCurve* throttleCurve = nullptr, const DriveCurve* steerCurve = nullptr);

  const char* lastError() const;

 private:
  enum class MotionType {
    IDLE,
    TURN_HEADING,
    TURN_POINT,
    SWING_HEADING,
    SWING_POINT,
    MOVE_POINT,
    MOVE_POSE,
    FOLLOW_PATH
  };

  struct MotionCommand {
    MotionType type;
    double x;
    double y;
    double theta;
    int timeoutMs;
    double maxSpeedPct;
    double minSpeedPct;
    double earlyExitRange;
    double lead;
    double lookahead;
    bool forwards;
    AngularDirection direction;
    DriveSide lockedSide;
    std::size_t serial;
  };

  static int odomTaskEntry(void* context);
  static int motionTaskEntry(void* context);

  void ensureThreadsRunning();
  int odomTask();
  int motionTask();

  void resetOdometrySensors();
  void updateOdometry();
  void queueBlockingMotion(const MotionCommand& command);
  bool queueFollowMotion(const MotionCommand& command);
  bool stepActiveMotion(unsigned int nowMs);
  void startActiveMotion(const MotionCommand& command, unsigned int nowMs);
  void finishActiveMotion(bool stopMotors);
  void requestCancel();

  void stepTurnLike(unsigned int nowMs, bool usePointTarget, bool swing);
  void stepMovePoint(unsigned int nowMs);
  void stepMovePose(unsigned int nowMs);
  void stepFollowPath(unsigned int nowMs);

  double computeDirectedAngleError(double targetHeading, double currentHeading, AngularDirection direction) const;
  double driveDistanceFromMotors(vex::motor_group* motors) const;
  double averageVerticalPosition() const;
  double averageHorizontalPosition() const;
  double averageVerticalOffset() const;
  double averageHorizontalOffset() const;
  void driveRawMillivolts(double leftMillivolts, double rightMillivolts);
  void driveArcadeMillivolts(double forwardMillivolts, double turnMillivolts, double maxMillivolts, double minimumMillivolts);
  void setError(const char* message);
  void clearError();

  Drivetrain& drivetrainRef;
  OdomSensors& odomSensors;
  ControllerSettings lateralControllerSettings;
  ControllerSettings angularControllerSettings;
  PID lateralPid;
  PID angularPid;
  ExitCondition lateralExitCondition;
  ExitCondition angularExitCondition;

  mutable vex::mutex poseMutex;
  mutable vex::mutex stateMutex;

  Pose currentPose;
  double previousVerticalAverage;
  double previousHorizontalAverage;
  double previousHeadingDegrees;
  double previousLeftDriveDistance;
  double previousRightDriveDistance;
  unsigned int motionStartTimeMs;

  bool stopRequested;
  bool threadsStarted;
  bool cancelRequested;
  bool pendingCommand;
  bool activeCommand;
  std::size_t nextCommandSerial;
  std::size_t completedCommandSerial;
  std::size_t closestPathIndex;

  MotionCommand queuedCommand;
  MotionCommand currentCommand;
  PathData loadedPath;
  char lastErrorMessage[96];

  const DriveCurve* defaultThrottleCurve;
  const DriveCurve* defaultSteerCurve;

  vex::thread* odomThread;
  vex::thread* motionThread;
};

}  // namespace lemlib
