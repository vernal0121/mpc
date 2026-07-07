#pragma once
#include "Config.h"
#include "databus/DataBus.h"
#include <array>
#include <vector>

namespace pi12 {

class GaitScheduler {
 public:
  explicit GaitScheduler(const ControlConfig& config);
  void update(DataBus& bus);
  std::vector<std::array<bool,2>> contactPlan(int horizon, double dt) const;
  int swingFoot() const;
 private:
  double swing_time_, double_support_time_, force_threshold_, touchdown_min_phase_, touchdown_debounce_;
  GaitPhase phase_{GaitPhase::DoubleSupportRight};
  double elapsed_{0.0};
  int completed_steps_{0};
  bool walking_{false};
  std::array<bool,2> measured_contacts_{true,true};
  bool swing_was_airborne_{false};
  double touchdown_elapsed_{0.0};
  double duration(GaitPhase phase) const;
  static GaitPhase next(GaitPhase phase);
  static std::array<bool,2> contactsFor(GaitPhase phase);
};

}  // namespace pi12
