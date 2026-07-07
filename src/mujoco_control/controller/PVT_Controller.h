#pragma once
#include "databus/DataBus.h"
#include <string>

namespace pi12 {

class PVTController {
 public:
  explicit PVTController(const std::string& config_path);
  void compute(DataBus& bus);
 private:
  JointVector kp_{JointVector::Zero()}, kd_{JointVector::Zero()}, limit_{JointVector::Constant(21.0)}, rate_limit_{JointVector::Constant(120.0)};
  JointVector filtered_{JointVector::Zero()};
  bool initialized_{false};
};

}  // namespace pi12
