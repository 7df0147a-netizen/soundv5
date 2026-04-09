#pragma once

#include "v5_cpp.h"
#include "vex_competition.h"
#include "vex_controller.h"
#include "vex_imu.h"
#include "vex_motor.h"
#include "vex_motorgroup.h"
#include "vex_rotation.h"
#include "vex_thread.h"
#include "vex_timer.h"

using namespace vex;

extern brain Brain;
extern controller Controller1;
extern competition Competition;

extern motor LeftFrontMotor;
extern motor LeftMiddleMotor;
extern motor LeftBackMotor;
extern motor RightFrontMotor;
extern motor RightMiddleMotor;
extern motor RightBackMotor;

extern motor_group LeftDrive;
extern motor_group RightDrive;

extern inertial InertialSensor;
extern rotation VerticalTrackingRotation;
extern rotation HorizontalTrackingRotation;

void vexcodeInit(void);
