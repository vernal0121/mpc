#pragma once
#include "Config.h"
#include "databus/DataBus.h"

namespace pi12 {

class FootPlacement {
 public:
  explicit FootPlacement(const ControlConfig& config);
  void update(DataBus& bus);
 private:
  double swing_time_, step_height_, kp_vx_, kp_vy_, kp_wz_;
  double nominal_half_stance_{0.0};
  int active_foot_{-1};
  Eigen::Vector3d start_{Eigen::Vector3d::Zero()}, goal_{Eigen::Vector3d::Zero()};
};

}  // namespace pi12
