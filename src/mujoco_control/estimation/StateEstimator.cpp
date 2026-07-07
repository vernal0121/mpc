#include "estimation/StateEstimator.h"
#include <algorithm>

namespace pi12 {

void StateEstimator::update(DataBus& bus) {
  const double a = std::clamp(alpha_, 0.0, 1.0);
  if (!initialized_) { filtered_velocity_ = bus.base_velocity; filtered_omega_ = bus.base_omega; initialized_ = true; }
  filtered_velocity_ = (1.0 - a) * filtered_velocity_ + a * bus.base_velocity;
  filtered_omega_ = (1.0 - a) * filtered_omega_ + a * bus.base_omega;
  bus.base_velocity = filtered_velocity_;
  bus.base_omega = filtered_omega_;
}

}  // namespace pi12

