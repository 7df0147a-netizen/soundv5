#pragma once

#include "lemlib/api.h"

namespace project {

extern const lemlib::PathAsset DemoPath;

lemlib::TrackingWheel& verticalTrackingWheel();
lemlib::TrackingWheel& horizontalTrackingWheel();
lemlib::OdomSensors& odomSensors();
lemlib::Drivetrain& drivetrain();
const lemlib::ControllerSettings& lateralController();
const lemlib::ControllerSettings& angularController();
const lemlib::ExpoDriveCurve& throttleCurve();
const lemlib::ExpoDriveCurve& steerCurve();
lemlib::Chassis& chassis();

}  // namespace project
