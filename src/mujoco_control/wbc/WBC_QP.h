#pragma once
#include "Config.h"
#include "databus/DataBus.h"

namespace pi12 {
class MJInterface;

class WBCQP {
 public:
  WBCQP(const ControlConfig& config, MJInterface& interface);
  bool solve(DataBus& bus);
 private:
  ControlConfig config_;
  MJInterface& interface_;
  double nominal_stance_width_{0.0};
};

}  // namespace pi12
