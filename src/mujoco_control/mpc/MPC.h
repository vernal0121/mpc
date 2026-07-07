#pragma once
#include "Config.h"
#include "databus/DataBus.h"
#include <array>
#include <vector>

namespace pi12 {

class MPC {
 public:
  explicit MPC(const ControlConfig& config);
  bool solve(DataBus& bus, const std::vector<std::array<bool,2>>& contact_plan);
 private:
  ControlConfig config_;
  Eigen::VectorXd last_solution_;
  static Eigen::Matrix3d skew(const Eigen::Vector3d& value);
  void projectWrench(Eigen::Matrix<double,6,1>& wrench, const Eigen::Matrix3d& rotation, bool contact) const;
};

}  // namespace pi12

