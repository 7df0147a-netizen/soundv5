#pragma once

#include "lemlib/pose.h"

namespace lemlib {

class DriveCurve {
 public:
  DriveCurve(double deadband = 0.0, double minimumOutput = 0.0, double maximumOutput = 100.0);
  virtual ~DriveCurve() {}

  virtual double curve(double input) const = 0;

 protected:
  double removeDeadband(double input) const;
  double applyOutputLimits(double input, double magnitude) const;

  double deadband;
  double minimumOutput;
  double maximumOutput;
};

class ExpoDriveCurve : public DriveCurve {
 public:
  ExpoDriveCurve(double gain = 1.35, double deadband = 5.0, double minimumOutput = 0.0, double maximumOutput = 100.0);
  double curve(double input) const override;

 private:
  double gain;
};

}  // namespace lemlib
