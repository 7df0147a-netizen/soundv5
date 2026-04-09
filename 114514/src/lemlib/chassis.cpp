#include "lemlib/chassis.h"

#include "robot-config.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace lemlib {

namespace {

class LockGuard {
 public:
  explicit LockGuard(vex::mutex& mutex) : mutexRef(mutex) {
    mutexRef.lock();
  }

  ~LockGuard() {
    mutexRef.unlock();
  }

 private:
  vex::mutex& mutexRef;
};

double percentToMillivolts(double percent) {
  return clamp(percent, -100.0, 100.0) * 120.0;
}

void normalizeVoltages(double& leftMillivolts, double& rightMillivolts, double maxMagnitude) {
  const double peak = std::fmax(std::fabs(leftMillivolts), std::fabs(rightMillivolts));
  if (peak <= maxMagnitude || peak <= 1e-6) return;

  const double scale = maxMagnitude / peak;
  leftMillivolts *= scale;
  rightMillivolts *= scale;
}

double choosePointAngle(const Pose& pose, double x, double y) {
  return toDegrees(std::atan2(y - pose.y, x - pose.x));
}

std::size_t closestPointIndex(const PathData& path, const Pose& pose, std::size_t startIndex) {
  std::size_t bestIndex = startIndex;
  double bestDistance = 1e18;

  for (std::size_t index = startIndex; index < path.size; ++index) {
    const double currentDistance = distance(path.points[index].x, path.points[index].y, pose.x, pose.y);
    if (currentDistance < bestDistance) {
      bestDistance = currentDistance;
      bestIndex = index;
    }
  }

  return bestIndex;
}

bool segmentCircleIntersection(
    const PathPoint& start,
    const PathPoint& end,
    const Pose& pose,
    double radius,
    PathPoint& intersectionOut) {
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
  const double fx = start.x - pose.x;
  const double fy = start.y - pose.y;

  const double a = (dx * dx) + (dy * dy);
  const double b = 2.0 * ((fx * dx) + (fy * dy));
  const double c = (fx * fx) + (fy * fy) - (radius * radius);

  const double discriminant = (b * b) - (4.0 * a * c);
  if (a <= 1e-6 || discriminant < 0.0) return false;

  const double root = std::sqrt(discriminant);
  const double t1 = (-b + root) / (2.0 * a);
  const double t2 = (-b - root) / (2.0 * a);

  double selectedT = -1.0;
  if (t1 >= 0.0 && t1 <= 1.0) selectedT = t1;
  if (t2 >= 0.0 && t2 <= 1.0 && t2 > selectedT) selectedT = t2;
  if (selectedT < 0.0) return false;

  intersectionOut.x = start.x + (dx * selectedT);
  intersectionOut.y = start.y + (dy * selectedT);
  intersectionOut.speed = interpolate(start.speed, end.speed, selectedT);
  intersectionOut.heading = end.hasHeading ? interpolateAngle(start.heading, end.heading, selectedT) : 0.0;
  intersectionOut.hasHeading = start.hasHeading && end.hasHeading;
  return true;
}

}  // namespace

TrackingWheel::TrackingWheel(
    vex::rotation* sensorIn,
    double wheelDiameterIn,
    double offsetIn,
    double gearRatioIn,
    bool reversedIn)
    : sensor(sensorIn),
      wheelDiameter(wheelDiameterIn),
      offset(offsetIn),
      gearRatio(gearRatioIn),
      reversed(reversedIn) {}

double TrackingWheel::position() const {
  if (sensor == nullptr) return 0.0;

  const double sign = reversed ? -1.0 : 1.0;
  const double revolutions = sensor->position(vex::rotationUnits::deg) / 360.0;
  return revolutions * wheelDiameter * kPi * gearRatio * sign;
}

void TrackingWheel::reset() const {
  if (sensor == nullptr) return;
  sensor->resetPosition();
  sensor->setPosition(0.0, vex::rotationUnits::deg);
}

bool TrackingWheel::installed() const {
  return sensor != nullptr;
}

OdomSensors::OdomSensors(
    TrackingWheel* vertical1In,
    TrackingWheel* vertical2In,
    TrackingWheel* horizontal1In,
    TrackingWheel* horizontal2In,
    vex::inertial* imuIn)
    : vertical1(vertical1In),
      vertical2(vertical2In),
      horizontal1(horizontal1In),
      horizontal2(horizontal2In),
      imu(imuIn) {}

Drivetrain::Drivetrain(
    vex::motor_group* leftIn,
    vex::motor_group* rightIn,
    double trackWidthIn,
    double wheelDiameterIn,
    double cartridgeRpmIn,
    double horizontalDriftIn,
    vex::brakeType brakeModeIn)
    : leftMotors(leftIn),
      rightMotors(rightIn),
      trackWidth(trackWidthIn),
      wheelDiameter(wheelDiameterIn),
      cartridgeRpm(cartridgeRpmIn),
      horizontalDrift(horizontalDriftIn),
      brakeMode(brakeModeIn) {}

void Drivetrain::setBrake(vex::brakeType mode) const {
  if (leftMotors != nullptr) leftMotors->setStopping(mode);
  if (rightMotors != nullptr) rightMotors->setStopping(mode);
}

void Drivetrain::tankVoltage(double leftMillivolts, double rightMillivolts) const {
  if (leftMotors == nullptr || rightMotors == nullptr) return;

  const double leftCommand = clamp(leftMillivolts, -12000.0, 12000.0);
  const double rightCommand = clamp(rightMillivolts, -12000.0, 12000.0);

  leftMotors->spin(leftCommand >= 0.0 ? vex::directionType::fwd : vex::directionType::rev, std::fabs(leftCommand), vex::voltageUnits::mV);
  rightMotors->spin(rightCommand >= 0.0 ? vex::directionType::fwd : vex::directionType::rev, std::fabs(rightCommand), vex::voltageUnits::mV);
}

void Drivetrain::stop() const {
  if (leftMotors != nullptr) leftMotors->stop(brakeMode);
  if (rightMotors != nullptr) rightMotors->stop(brakeMode);
}

Chassis::Chassis(
    Drivetrain& drivetrain,
    const ControllerSettings& lateralSettings,
    const ControllerSettings& angularSettings,
    OdomSensors& sensors)
    : drivetrainRef(drivetrain),
      odomSensors(sensors),
      lateralControllerSettings(lateralSettings),
      angularControllerSettings(angularSettings),
      lateralPid(lateralSettings),
      angularPid(angularSettings),
      lateralExitCondition(lateralSettings),
      angularExitCondition(angularSettings),
      currentPose(),
      previousVerticalAverage(0.0),
      previousHorizontalAverage(0.0),
      previousHeadingDegrees(0.0),
      previousLeftDriveDistance(0.0),
      previousRightDriveDistance(0.0),
      motionStartTimeMs(0),
      stopRequested(false),
      threadsStarted(false),
      cancelRequested(false),
      pendingCommand(false),
      activeCommand(false),
      nextCommandSerial(0),
      completedCommandSerial(0),
      closestPathIndex(0),
      queuedCommand(),
      currentCommand(),
      loadedPath(),
      lastErrorMessage(),
      defaultThrottleCurve(nullptr),
      defaultSteerCurve(nullptr),
      odomThread(nullptr),
      motionThread(nullptr) {
  queuedCommand.type = MotionType::IDLE;
  currentCommand.type = MotionType::IDLE;
  clearError();
  drivetrainRef.setBrake(drivetrainRef.brakeMode);
}

Chassis::~Chassis() {
  stopThreads();
}

void Chassis::startThreads() {
  if (threadsStarted) return;

  stopRequested = false;
  resetOdometrySensors();
  odomThread = new vex::thread(odomTaskEntry, this);
  motionThread = new vex::thread(motionTaskEntry, this);
  threadsStarted = true;
}

void Chassis::stopThreads() {
  stopRequested = true;
  if (odomThread != nullptr) {
    odomThread->interrupt();
    delete odomThread;
    odomThread = nullptr;
  }
  if (motionThread != nullptr) {
    motionThread->interrupt();
    delete motionThread;
    motionThread = nullptr;
  }
  threadsStarted = false;
}

void Chassis::ensureThreadsRunning() {
  if (!threadsStarted) startThreads();
}

void Chassis::calibrate() {
  ensureThreadsRunning();
  clearError();

  if (odomSensors.imu != nullptr) {
    odomSensors.imu->calibrate();
    while (odomSensors.imu->isCalibrating()) {
      vex::this_thread::sleep_for(20);
    }
  }

  if (odomSensors.vertical1 != nullptr) odomSensors.vertical1->reset();
  if (odomSensors.vertical2 != nullptr) odomSensors.vertical2->reset();
  if (odomSensors.horizontal1 != nullptr) odomSensors.horizontal1->reset();
  if (odomSensors.horizontal2 != nullptr) odomSensors.horizontal2->reset();
  if (drivetrainRef.leftMotors != nullptr) drivetrainRef.leftMotors->resetPosition();
  if (drivetrainRef.rightMotors != nullptr) drivetrainRef.rightMotors->resetPosition();

  setPose(0.0, 0.0, 0.0);
}

void Chassis::setPose(const Pose& pose) {
  ensureThreadsRunning();

  LockGuard poseLock(poseMutex);
  currentPose = Pose(pose.x, pose.y, normalizeAngle(pose.theta));

  if (odomSensors.imu != nullptr) {
    odomSensors.imu->setRotation(currentPose.theta, vex::rotationUnits::deg);
  }

  resetOdometrySensors();
}

void Chassis::setPose(double x, double y, double theta) {
  setPose(Pose(x, y, theta));
}

Pose Chassis::getPose() const {
  LockGuard poseLock(poseMutex);
  return currentPose;
}

void Chassis::setDriveCurves(const DriveCurve* throttleCurve, const DriveCurve* steerCurve) {
  defaultThrottleCurve = throttleCurve;
  defaultSteerCurve = steerCurve;
}

void Chassis::turnToHeading(double heading, int timeoutMs, double maxSpeedPct, double minSpeedPct, double earlyExitRange, AngularDirection direction) {
  MotionCommand command{};
  command.type = MotionType::TURN_HEADING;
  command.theta = heading;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = maxSpeedPct;
  command.minSpeedPct = minSpeedPct;
  command.earlyExitRange = earlyExitRange;
  command.direction = direction;
  queueBlockingMotion(command);
}

void Chassis::turnToPoint(double x, double y, int timeoutMs, double maxSpeedPct, double minSpeedPct, double earlyExitRange, AngularDirection direction) {
  MotionCommand command{};
  command.type = MotionType::TURN_POINT;
  command.x = x;
  command.y = y;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = maxSpeedPct;
  command.minSpeedPct = minSpeedPct;
  command.earlyExitRange = earlyExitRange;
  command.direction = direction;
  queueBlockingMotion(command);
}

void Chassis::swingToHeading(double heading, DriveSide lockedSide, int timeoutMs, double maxSpeedPct, double minSpeedPct, double earlyExitRange, AngularDirection direction) {
  MotionCommand command{};
  command.type = MotionType::SWING_HEADING;
  command.theta = heading;
  command.lockedSide = lockedSide;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = maxSpeedPct;
  command.minSpeedPct = minSpeedPct;
  command.earlyExitRange = earlyExitRange;
  command.direction = direction;
  queueBlockingMotion(command);
}

void Chassis::swingToPoint(double x, double y, DriveSide lockedSide, int timeoutMs, double maxSpeedPct, double minSpeedPct, double earlyExitRange, AngularDirection direction) {
  MotionCommand command{};
  command.type = MotionType::SWING_POINT;
  command.x = x;
  command.y = y;
  command.lockedSide = lockedSide;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = maxSpeedPct;
  command.minSpeedPct = minSpeedPct;
  command.earlyExitRange = earlyExitRange;
  command.direction = direction;
  queueBlockingMotion(command);
}

void Chassis::moveToPoint(double x, double y, int timeoutMs, double maxSpeedPct, bool forwards, double minSpeedPct, double earlyExitRange) {
  MotionCommand command{};
  command.type = MotionType::MOVE_POINT;
  command.x = x;
  command.y = y;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = maxSpeedPct;
  command.forwards = forwards;
  command.minSpeedPct = minSpeedPct;
  command.earlyExitRange = earlyExitRange;
  queueBlockingMotion(command);
}

void Chassis::moveToPose(double x, double y, double theta, int timeoutMs, double maxSpeedPct, bool forwards, double lead, double minSpeedPct, double earlyExitRange) {
  MotionCommand command{};
  command.type = MotionType::MOVE_POSE;
  command.x = x;
  command.y = y;
  command.theta = theta;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = maxSpeedPct;
  command.forwards = forwards;
  command.lead = lead;
  command.minSpeedPct = minSpeedPct;
  command.earlyExitRange = earlyExitRange;
  queueBlockingMotion(command);
}

bool Chassis::follow(const PathAsset& asset, double lookahead, int timeoutMs, bool forwards, double minSpeedPct) {
  ensureThreadsRunning();
  clearError();

  if (!loadPathAsset(asset, loadedPath, Brain)) {
    setError(loadedPath.error);
    return false;
  }

  MotionCommand command{};
  command.type = MotionType::FOLLOW_PATH;
  command.lookahead = lookahead;
  command.timeoutMs = timeoutMs;
  command.maxSpeedPct = 100.0;
  command.forwards = forwards;
  command.minSpeedPct = minSpeedPct;
  return queueFollowMotion(command);
}

void Chassis::cancelMotion() {
  requestCancel();
  while (isInMotion()) {
    vex::this_thread::sleep_for(kLoopDtMs);
  }
}

void Chassis::cancelAllMotions() {
  cancelMotion();
}

bool Chassis::isInMotion() const {
  LockGuard stateLock(stateMutex);
  return activeCommand || pendingCommand;
}

void Chassis::tank(double leftInputPct, double rightInputPct, const DriveCurve* leftCurve, const DriveCurve* rightCurve) {
  const DriveCurve* leftActiveCurve = leftCurve != nullptr ? leftCurve : defaultThrottleCurve;
  const DriveCurve* rightActiveCurve = rightCurve != nullptr ? rightCurve : defaultThrottleCurve;

  const double leftPct = leftActiveCurve != nullptr ? leftActiveCurve->curve(leftInputPct) : clamp(leftInputPct, -100.0, 100.0);
  const double rightPct = rightActiveCurve != nullptr ? rightActiveCurve->curve(rightInputPct) : clamp(rightInputPct, -100.0, 100.0);
  driveRawMillivolts(percentToMillivolts(leftPct), percentToMillivolts(rightPct));
}

void Chassis::arcade(double throttleInputPct, double steerInputPct, const DriveCurve* throttleCurve, const DriveCurve* steerCurve) {
  const DriveCurve* activeThrottleCurve = throttleCurve != nullptr ? throttleCurve : defaultThrottleCurve;
  const DriveCurve* activeSteerCurve = steerCurve != nullptr ? steerCurve : defaultSteerCurve;

  const double throttlePct = activeThrottleCurve != nullptr ? activeThrottleCurve->curve(throttleInputPct) : clamp(throttleInputPct, -100.0, 100.0);
  const double steerPct = activeSteerCurve != nullptr ? activeSteerCurve->curve(steerInputPct) : clamp(steerInputPct, -100.0, 100.0);

  double leftPct = throttlePct + steerPct;
  double rightPct = throttlePct - steerPct;
  normalizeVoltages(leftPct, rightPct, 100.0);
  driveRawMillivolts(percentToMillivolts(leftPct), percentToMillivolts(rightPct));
}

void Chassis::curvature(double throttleInputPct, double steerInputPct, const DriveCurve* throttleCurve, const DriveCurve* steerCurve) {
  const DriveCurve* activeThrottleCurve = throttleCurve != nullptr ? throttleCurve : defaultThrottleCurve;
  const DriveCurve* activeSteerCurve = steerCurve != nullptr ? steerCurve : defaultSteerCurve;

  const double throttlePct = activeThrottleCurve != nullptr ? activeThrottleCurve->curve(throttleInputPct) : clamp(throttleInputPct, -100.0, 100.0);
  const double steerPct = activeSteerCurve != nullptr ? activeSteerCurve->curve(steerInputPct) : clamp(steerInputPct, -100.0, 100.0);

  double leftPct = 0.0;
  double rightPct = 0.0;

  if (std::fabs(throttlePct) < 5.0) {
    leftPct = steerPct;
    rightPct = -steerPct;
  } else {
    leftPct = throttlePct + ((std::fabs(throttlePct) * steerPct) / 100.0);
    rightPct = throttlePct - ((std::fabs(throttlePct) * steerPct) / 100.0);
  }

  normalizeVoltages(leftPct, rightPct, 100.0);
  driveRawMillivolts(percentToMillivolts(leftPct), percentToMillivolts(rightPct));
}

const char* Chassis::lastError() const {
  return lastErrorMessage;
}

int Chassis::odomTaskEntry(void* context) {
  return static_cast<Chassis*>(context)->odomTask();
}

int Chassis::motionTaskEntry(void* context) {
  return static_cast<Chassis*>(context)->motionTask();
}

int Chassis::odomTask() {
  while (!stopRequested) {
    updateOdometry();
    vex::this_thread::sleep_for(kLoopDtMs);
  }
  return 0;
}

int Chassis::motionTask() {
  while (!stopRequested) {
    MotionCommand commandToStart{};
    bool shouldStart = false;
    {
      LockGuard stateLock(stateMutex);
      if (pendingCommand) {
        commandToStart = queuedCommand;
        pendingCommand = false;
        shouldStart = true;
      }
    }

    const unsigned int nowMs = vex::timer::system();

    if (shouldStart) {
      startActiveMotion(commandToStart, nowMs);
    }

    if (activeCommand) {
      const bool finished = stepActiveMotion(nowMs);
      if (finished) {
        finishActiveMotion(true);
      }
    }

    vex::this_thread::sleep_for(kLoopDtMs);
  }

  return 0;
}

void Chassis::resetOdometrySensors() {
  if (odomSensors.vertical1 != nullptr) odomSensors.vertical1->reset();
  if (odomSensors.vertical2 != nullptr) odomSensors.vertical2->reset();
  if (odomSensors.horizontal1 != nullptr) odomSensors.horizontal1->reset();
  if (odomSensors.horizontal2 != nullptr) odomSensors.horizontal2->reset();
  if (drivetrainRef.leftMotors != nullptr) drivetrainRef.leftMotors->resetPosition();
  if (drivetrainRef.rightMotors != nullptr) drivetrainRef.rightMotors->resetPosition();

  previousVerticalAverage = averageVerticalPosition();
  previousHorizontalAverage = averageHorizontalPosition();
  previousLeftDriveDistance = driveDistanceFromMotors(drivetrainRef.leftMotors);
  previousRightDriveDistance = driveDistanceFromMotors(drivetrainRef.rightMotors);
  previousHeadingDegrees = odomSensors.imu != nullptr ? odomSensors.imu->rotation(vex::rotationUnits::deg) : currentPose.theta;
}

void Chassis::updateOdometry() {
  LockGuard poseLock(poseMutex);

  const double currentVertical = averageVerticalPosition();
  const double currentHorizontal = averageHorizontalPosition();
  const double currentLeftDrive = driveDistanceFromMotors(drivetrainRef.leftMotors);
  const double currentRightDrive = driveDistanceFromMotors(drivetrainRef.rightMotors);

  const double deltaLeftDrive = currentLeftDrive - previousLeftDriveDistance;
  const double deltaRightDrive = currentRightDrive - previousRightDriveDistance;

  double deltaHeadingDegrees = 0.0;
  if (odomSensors.imu != nullptr) {
    const double currentHeadingDegrees = odomSensors.imu->rotation(vex::rotationUnits::deg);
    deltaHeadingDegrees = currentHeadingDegrees - previousHeadingDegrees;
    previousHeadingDegrees = currentHeadingDegrees;
  } else if (std::fabs(drivetrainRef.trackWidth) > 1e-6) {
    deltaHeadingDegrees = toDegrees((deltaRightDrive - deltaLeftDrive) / drivetrainRef.trackWidth);
    previousHeadingDegrees = currentPose.theta + deltaHeadingDegrees;
  }

  const double deltaHeadingRadians = toRadians(deltaHeadingDegrees);

  double localForward = currentVertical - previousVerticalAverage;
  double localRight = currentHorizontal - previousHorizontalAverage;

  if (odomSensors.vertical1 == nullptr && odomSensors.vertical2 == nullptr) {
    localForward = (deltaLeftDrive + deltaRightDrive) * 0.5;
  }

  localForward -= averageVerticalOffset() * deltaHeadingRadians;
  localRight -= averageHorizontalOffset() * deltaHeadingRadians;

  const double midHeading = toRadians(currentPose.theta + (deltaHeadingDegrees * 0.5));
  const double deltaX = (localForward * std::cos(midHeading)) + (localRight * std::sin(midHeading));
  const double deltaY = (localForward * std::sin(midHeading)) - (localRight * std::cos(midHeading));

  currentPose.x += deltaX;
  currentPose.y += deltaY;
  currentPose.theta = normalizeAngle(currentPose.theta + deltaHeadingDegrees);

  previousVerticalAverage = currentVertical;
  previousHorizontalAverage = currentHorizontal;
  previousLeftDriveDistance = currentLeftDrive;
  previousRightDriveDistance = currentRightDrive;
}

void Chassis::queueBlockingMotion(const MotionCommand& command) {
  ensureThreadsRunning();
  clearError();

  cancelMotion();

  std::size_t serial = 0;
  {
    LockGuard stateLock(stateMutex);
    queuedCommand = command;
    queuedCommand.serial = ++nextCommandSerial;
    pendingCommand = true;
    serial = queuedCommand.serial;
  }

  while (true) {
    {
      LockGuard stateLock(stateMutex);
      if (completedCommandSerial >= serial) break;
    }
    vex::this_thread::sleep_for(kLoopDtMs);
  }
}

bool Chassis::queueFollowMotion(const MotionCommand& command) {
  queueBlockingMotion(command);
  return lastErrorMessage[0] == '\0';
}

bool Chassis::stepActiveMotion(unsigned int nowMs) {
  if (!activeCommand) return true;

  if (cancelRequested) {
    clearError();
    return true;
  }

  if (currentCommand.timeoutMs > 0 && nowMs - motionStartTimeMs >= static_cast<unsigned int>(currentCommand.timeoutMs)) {
    setError("Motion timed out.");
    return true;
  }

  switch (currentCommand.type) {
    case MotionType::TURN_HEADING:
    case MotionType::TURN_POINT:
    case MotionType::SWING_HEADING:
    case MotionType::SWING_POINT:
      stepTurnLike(nowMs, currentCommand.type == MotionType::TURN_POINT || currentCommand.type == MotionType::SWING_POINT, currentCommand.type == MotionType::SWING_HEADING || currentCommand.type == MotionType::SWING_POINT);
      break;
    case MotionType::MOVE_POINT:
      stepMovePoint(nowMs);
      break;
    case MotionType::MOVE_POSE:
      stepMovePose(nowMs);
      break;
    case MotionType::FOLLOW_PATH:
      stepFollowPath(nowMs);
      break;
    case MotionType::IDLE:
    default:
      return true;
  }

  return false;
}

void Chassis::startActiveMotion(const MotionCommand& command, unsigned int nowMs) {
  currentCommand = command;
  activeCommand = true;
  cancelRequested = false;
  closestPathIndex = 0;

  lateralPid.setSettings(lateralControllerSettings);
  angularPid.setSettings(angularControllerSettings);
  lateralExitCondition.setSettings(lateralControllerSettings);
  angularExitCondition.setSettings(angularControllerSettings);
  lateralPid.reset();
  angularPid.reset();
  lateralExitCondition.reset();
  angularExitCondition.reset();

  motionStartTimeMs = nowMs;
}

void Chassis::finishActiveMotion(bool stopMotors) {
  if (stopMotors) drivetrainRef.stop();

  {
    LockGuard stateLock(stateMutex);
    activeCommand = false;
    completedCommandSerial = currentCommand.serial;
    currentCommand.type = MotionType::IDLE;
  }
}

void Chassis::requestCancel() {
  LockGuard stateLock(stateMutex);
  cancelRequested = true;
  pendingCommand = false;
}

void Chassis::stepTurnLike(unsigned int nowMs, bool usePointTarget, bool swing) {
  const Pose pose = getPose();

  double targetHeading = currentCommand.theta;
  if (usePointTarget) {
    targetHeading = choosePointAngle(pose, currentCommand.x, currentCommand.y);
  }

  const double error = computeDirectedAngleError(targetHeading, pose.theta, currentCommand.direction);
  angularExitCondition.update(error, nowMs);
  if (angularExitCondition.isSettled() || std::fabs(error) <= currentCommand.earlyExitRange) {
    finishActiveMotion(true);
    return;
  }

  const double maxMillivolts = percentToMillivolts(currentCommand.maxSpeedPct);
  const double minMillivolts = percentToMillivolts(currentCommand.minSpeedPct);
  double turnMillivolts = angularPid.update(error);
  turnMillivolts = clamp(turnMillivolts, -maxMillivolts, maxMillivolts);
  turnMillivolts = applyMinimumMagnitude(turnMillivolts, minMillivolts);

  if (!swing) {
    driveArcadeMillivolts(0.0, turnMillivolts, maxMillivolts, minMillivolts);
    return;
  }

  double leftMillivolts = 0.0;
  double rightMillivolts = 0.0;
  if (currentCommand.lockedSide == DriveSide::LEFT) {
    rightMillivolts = turnMillivolts;
  } else {
    leftMillivolts = -turnMillivolts;
  }

  normalizeVoltages(leftMillivolts, rightMillivolts, maxMillivolts);
  driveRawMillivolts(leftMillivolts, rightMillivolts);
}

void Chassis::stepMovePoint(unsigned int nowMs) {
  const Pose pose = getPose();
  const double distanceToTarget = distance(pose.x, pose.y, currentCommand.x, currentCommand.y);
  const double travelHeading = choosePointAngle(pose, currentCommand.x, currentCommand.y);
  const double targetHeading = currentCommand.forwards ? travelHeading : normalizeAngle(travelHeading + 180.0);

  const double dx = currentCommand.x - pose.x;
  const double dy = currentCommand.y - pose.y;
  double forwardError = (dx * std::cos(toRadians(pose.theta))) + (dy * std::sin(toRadians(pose.theta)));
  if (!currentCommand.forwards) forwardError = -forwardError;

  const double turnError = computeDirectedAngleError(targetHeading, pose.theta, AngularDirection::AUTO);

  lateralExitCondition.update(distanceToTarget, nowMs);
  angularExitCondition.update(turnError, nowMs);
  if (distanceToTarget <= currentCommand.earlyExitRange || lateralExitCondition.isSettled()) {
    finishActiveMotion(true);
    return;
  }

  const double maxMillivolts = percentToMillivolts(currentCommand.maxSpeedPct);
  const double minMillivolts = percentToMillivolts(currentCommand.minSpeedPct);
  double forwardMillivolts = clamp(lateralPid.update(forwardError), -maxMillivolts, maxMillivolts);
  double turnMillivolts = clamp(angularPid.update(turnError), -maxMillivolts, maxMillivolts);
  forwardMillivolts = applyMinimumMagnitude(forwardMillivolts, minMillivolts);

  driveArcadeMillivolts(forwardMillivolts, turnMillivolts, maxMillivolts, minMillivolts);
}

void Chassis::stepMovePose(unsigned int nowMs) {
  const Pose pose = getPose();
  const double distanceToGoal = distance(pose.x, pose.y, currentCommand.x, currentCommand.y);
  const double finalHeadingError = computeDirectedAngleError(currentCommand.theta, pose.theta, AngularDirection::AUTO);

  const double adjustedLead = std::fmax(currentCommand.lead + drivetrainRef.horizontalDrift, 1.0);
  const double headingLockDistance = std::fmax(currentCommand.earlyExitRange * 4.0, 3.0);
  const bool nearGoal = distanceToGoal <= headingLockDistance;
  const double headingVectorX = std::cos(toRadians(currentCommand.theta));
  const double headingVectorY = std::sin(toRadians(currentCommand.theta));
  const double carrotSign = currentCommand.forwards ? 1.0 : -1.0;
  const double carrotX = currentCommand.x - (headingVectorX * adjustedLead * carrotSign);
  const double carrotY = currentCommand.y - (headingVectorY * adjustedLead * carrotSign);
  const double carrotHeading = choosePointAngle(pose, carrotX, carrotY);
  const double travelHeading = currentCommand.forwards ? carrotHeading : normalizeAngle(carrotHeading + 180.0);
  const double blend = clamp(1.0 - (distanceToGoal / std::fmax(adjustedLead * 2.0, 1.0)), 0.0, 1.0);
  const double blendedHeading = interpolateAngle(travelHeading, currentCommand.theta, blend);

  const double dx = currentCommand.x - pose.x;
  const double dy = currentCommand.y - pose.y;
  double forwardError = (dx * std::cos(toRadians(pose.theta))) + (dy * std::sin(toRadians(pose.theta)));
  if (!currentCommand.forwards) forwardError = -forwardError;

  const double crossTrack = (-dx * std::sin(toRadians(currentCommand.theta))) + (dy * std::cos(toRadians(currentCommand.theta)));
  double turnError = nearGoal
                         ? finalHeadingError
                         : computeDirectedAngleError(blendedHeading, pose.theta, AngularDirection::AUTO);
  if (!nearGoal) {
    turnError += crossTrack * drivetrainRef.horizontalDrift * 0.025;
  }

  lateralExitCondition.update(distanceToGoal, nowMs);
  angularExitCondition.update(finalHeadingError, nowMs);
  if ((distanceToGoal <= currentCommand.earlyExitRange && std::fabs(finalHeadingError) <= 3.0) ||
      (lateralExitCondition.isSettled() && angularExitCondition.isSettled())) {
    finishActiveMotion(true);
    return;
  }

  const double maxMillivolts = percentToMillivolts(currentCommand.maxSpeedPct);
  const double minMillivolts = percentToMillivolts(currentCommand.minSpeedPct);
  double forwardMillivolts = clamp(lateralPid.update(forwardError), -maxMillivolts, maxMillivolts);
  double turnMillivolts = clamp(angularPid.update(turnError), -maxMillivolts, maxMillivolts);

  if (nearGoal) {
    const double distanceScale = clamp(distanceToGoal / headingLockDistance, 0.0, 1.0);
    forwardMillivolts *= distanceScale;

    // Stop translating when the robot still needs a meaningful heading correction.
    if (std::fabs(finalHeadingError) > 12.0) forwardMillivolts = 0.0;
  } else {
    forwardMillivolts = applyMinimumMagnitude(forwardMillivolts, minMillivolts);
  }

  driveArcadeMillivolts(forwardMillivolts, turnMillivolts, maxMillivolts, minMillivolts);
}

void Chassis::stepFollowPath(unsigned int nowMs) {
  if (!loadedPath.valid || loadedPath.size < 2) {
    setError("Path data is invalid.");
    finishActiveMotion(true);
    return;
  }

  const Pose pose = getPose();
  closestPathIndex = closestPointIndex(loadedPath, pose, closestPathIndex);

  const PathPoint& endPoint = loadedPath.points[loadedPath.size - 1];
  const double endDistance = distance(pose.x, pose.y, endPoint.x, endPoint.y);
  if (closestPathIndex >= loadedPath.size - 2 && endDistance <= 2.0) {
    finishActiveMotion(true);
    return;
  }

  PathPoint lookaheadPoint = loadedPath.points[closestPathIndex];
  bool foundLookahead = false;
  for (std::size_t index = closestPathIndex; index + 1 < loadedPath.size; ++index) {
    PathPoint candidate;
    if (segmentCircleIntersection(loadedPath.points[index], loadedPath.points[index + 1], pose, currentCommand.lookahead, candidate)) {
      lookaheadPoint = candidate;
      foundLookahead = true;
    }
  }
  if (!foundLookahead && closestPathIndex + 1 < loadedPath.size) {
    lookaheadPoint = loadedPath.points[closestPathIndex + 1];
  }

  const double dx = lookaheadPoint.x - pose.x;
  const double dy = lookaheadPoint.y - pose.y;
  const double headingRadians = toRadians(pose.theta);
  double localForward = (dx * std::cos(headingRadians)) + (dy * std::sin(headingRadians));
  double localRight = (dx * std::sin(headingRadians)) - (dy * std::cos(headingRadians));
  if (!currentCommand.forwards) {
    localForward = -localForward;
    localRight = -localRight;
  }

  const double lookaheadDistanceSquared = std::fmax((dx * dx) + (dy * dy), 1e-6);
  const double curvature = (-2.0 * localRight) / lookaheadDistanceSquared;
  const double minMillivolts = percentToMillivolts(currentCommand.minSpeedPct);
  double linearMillivolts = lookaheadPoint.speed * 12000.0;
  if (std::fabs(linearMillivolts) < minMillivolts) linearMillivolts = minMillivolts;
  linearMillivolts *= currentCommand.forwards ? 1.0 : -1.0;

  if ((currentCommand.forwards && localForward < 0.0) || (!currentCommand.forwards && localForward > 0.0)) {
    linearMillivolts *= 0.5;
  }

  double leftMillivolts = linearMillivolts * (2.0 - (curvature * drivetrainRef.trackWidth)) * 0.5;
  double rightMillivolts = linearMillivolts * (2.0 + (curvature * drivetrainRef.trackWidth)) * 0.5;
  normalizeVoltages(leftMillivolts, rightMillivolts, 12000.0);
  driveRawMillivolts(leftMillivolts, rightMillivolts);

  if (currentCommand.timeoutMs > 0 && nowMs - motionStartTimeMs >= static_cast<unsigned int>(currentCommand.timeoutMs)) {
    finishActiveMotion(true);
  }
}

double Chassis::computeDirectedAngleError(double targetHeading, double currentHeading, AngularDirection direction) const {
  const double rawError = angleError(targetHeading, currentHeading);
  if (direction == AngularDirection::AUTO) return rawError;

  if (direction == AngularDirection::CW) {
    return rawError <= 0.0 ? rawError : rawError - 360.0;
  }

  return rawError >= 0.0 ? rawError : rawError + 360.0;
}

double Chassis::driveDistanceFromMotors(vex::motor_group* motors) const {
  if (motors == nullptr) return 0.0;
  const double revolutions = motors->position(vex::rotationUnits::deg) / 360.0;
  return revolutions * drivetrainRef.wheelDiameter * kPi;
}

double Chassis::averageVerticalPosition() const {
  double total = 0.0;
  int count = 0;
  if (odomSensors.vertical1 != nullptr && odomSensors.vertical1->installed()) {
    total += odomSensors.vertical1->position();
    ++count;
  }
  if (odomSensors.vertical2 != nullptr && odomSensors.vertical2->installed()) {
    total += odomSensors.vertical2->position();
    ++count;
  }
  return count == 0 ? 0.0 : total / count;
}

double Chassis::averageHorizontalPosition() const {
  double total = 0.0;
  int count = 0;
  if (odomSensors.horizontal1 != nullptr && odomSensors.horizontal1->installed()) {
    total += odomSensors.horizontal1->position();
    ++count;
  }
  if (odomSensors.horizontal2 != nullptr && odomSensors.horizontal2->installed()) {
    total += odomSensors.horizontal2->position();
    ++count;
  }
  return count == 0 ? 0.0 : total / count;
}

double Chassis::averageVerticalOffset() const {
  double total = 0.0;
  int count = 0;
  if (odomSensors.vertical1 != nullptr && odomSensors.vertical1->installed()) {
    total += odomSensors.vertical1->offset;
    ++count;
  }
  if (odomSensors.vertical2 != nullptr && odomSensors.vertical2->installed()) {
    total += odomSensors.vertical2->offset;
    ++count;
  }
  return count == 0 ? 0.0 : total / count;
}

double Chassis::averageHorizontalOffset() const {
  double total = 0.0;
  int count = 0;
  if (odomSensors.horizontal1 != nullptr && odomSensors.horizontal1->installed()) {
    total += odomSensors.horizontal1->offset;
    ++count;
  }
  if (odomSensors.horizontal2 != nullptr && odomSensors.horizontal2->installed()) {
    total += odomSensors.horizontal2->offset;
    ++count;
  }
  return count == 0 ? 0.0 : total / count;
}

void Chassis::driveRawMillivolts(double leftMillivolts, double rightMillivolts) {
  drivetrainRef.tankVoltage(leftMillivolts, rightMillivolts);
}

void Chassis::driveArcadeMillivolts(double forwardMillivolts, double turnMillivolts, double maxMillivolts, double minimumMillivolts) {
  double leftMillivolts = forwardMillivolts - turnMillivolts;
  double rightMillivolts = forwardMillivolts + turnMillivolts;

  if (std::fabs(leftMillivolts) > 1e-6) leftMillivolts = applyMinimumMagnitude(leftMillivolts, minimumMillivolts);
  if (std::fabs(rightMillivolts) > 1e-6) rightMillivolts = applyMinimumMagnitude(rightMillivolts, minimumMillivolts);

  normalizeVoltages(leftMillivolts, rightMillivolts, maxMillivolts);
  driveRawMillivolts(leftMillivolts, rightMillivolts);
}

void Chassis::setError(const char* message) {
  ::snprintf(lastErrorMessage, sizeof(lastErrorMessage), "%s", message);
}

void Chassis::clearError() {
  lastErrorMessage[0] = '\0';
}

}  // namespace lemlib
