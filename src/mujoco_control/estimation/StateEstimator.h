#pragma once
#include "databus/DataBus.h"

namespace pi12 {

// MuJoCo exposes noise-free floating-base truth. This filter preserves the same
// estimator boundary that an IMU/encoder EKF will implement on hardware.
class StateEstimator {
 public:
  explicit StateEstimator(double alpha) : alpha_(alpha) {}
  void update(DataBus& bus);
 private:
  double alpha_{0.2};
  bool initialized_{false};
  Eigen::Vector3d filtered_velocity_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d filtered_omega_{Eigen::Vector3d::Zero()};
};

}  // namespace pi12

