#include "mpc/GaitScheduler.h"
#include <algorithm>
#include <cmath>

namespace pi12 {

GaitScheduler::GaitScheduler(const ControlConfig& c)
    : swing_time_(c.swing_time), double_support_time_(c.double_support_time), force_threshold_(c.contact_threshold),
      touchdown_min_phase_(c.touchdown_min_phase), touchdown_debounce_(c.touchdown_debounce) {}

double GaitScheduler::duration(GaitPhase phase) const {
  return (phase == GaitPhase::RightSwing || phase == GaitPhase::LeftSwing) ? swing_time_ : double_support_time_;
}
GaitPhase GaitScheduler::next(GaitPhase phase) {
  switch (phase) {
    case GaitPhase::DoubleSupportRight: return GaitPhase::RightSwing;
    case GaitPhase::RightSwing: return GaitPhase::DoubleSupportLeft;
    case GaitPhase::DoubleSupportLeft: return GaitPhase::LeftSwing;
    case GaitPhase::LeftSwing: return GaitPhase::DoubleSupportRight;
  }
  return GaitPhase::DoubleSupportRight;
}
std::array<bool,2> GaitScheduler::contactsFor(GaitPhase phase) {
  if (phase == GaitPhase::RightSwing) return {false,true};
  if (phase == GaitPhase::LeftSwing) return {true,false};
  return {true,true};
}
int GaitScheduler::swingFoot() const {
  if (phase_ == GaitPhase::RightSwing) return 0;
  if (phase_ == GaitPhase::LeftSwing) return 1;
  return -1;
}

void GaitScheduler::update(DataBus& bus) {
  for(int foot=0;foot<2;++foot) {
    const double threshold=measured_contacts_[foot]?0.55*force_threshold_:force_threshold_;
    measured_contacts_[foot]=bus.normal_force[foot]>threshold;
  }
  bus.contacts = measured_contacts_;
  const bool starting=bus.walk && !walking_;
  walking_ = bus.walk;
  // For sideways motion, move the leading/outside foot first.  Starting with
  // the trailing foot makes it step across the stance before the CoM has
  // shifted and is the main cause of Q/E tip-over.
  if(starting && std::abs(bus.vy_des)>std::abs(bus.vx_des)) {
    phase_=bus.vy_des>0.0?GaitPhase::DoubleSupportLeft:GaitPhase::DoubleSupportRight;
    elapsed_=0.0; touchdown_elapsed_=0.0; swing_was_airborne_=false;
  }
  if (!walking_ && phase_ != GaitPhase::RightSwing && phase_ != GaitPhase::LeftSwing) {
    phase_ = GaitPhase::DoubleSupportRight; elapsed_ = 0.0;
  } else {
    elapsed_ += bus.control_dt;
    const int swing = swingFoot();
    if(swing>=0 && !measured_contacts_[swing]) swing_was_airborne_=true;
    const bool touchdown_candidate=swing>=0 && swing_was_airborne_ && elapsed_>touchdown_min_phase_*swing_time_ && measured_contacts_[swing];
    touchdown_elapsed_=touchdown_candidate?touchdown_elapsed_+bus.control_dt:0.0;
    const bool touchdown=touchdown_elapsed_>=touchdown_debounce_;
    if (elapsed_ >= duration(phase_) || touchdown) {
      if(phase_==GaitPhase::RightSwing||phase_==GaitPhase::LeftSwing) ++completed_steps_;
      elapsed_ = 0.0; touchdown_elapsed_=0.0; swing_was_airborne_=false; phase_ = next(phase_);
    }
  }
  bus.gait_phase = phase_; bus.gait_phase_ratio = std::clamp(elapsed_ / duration(phase_), 0.0, 1.0);
  bus.planned_contacts = contactsFor(phase_); bus.completed_steps=completed_steps_;
}

std::vector<std::array<bool,2>> GaitScheduler::contactPlan(int horizon, double dt) const {
  std::vector<std::array<bool,2>> result; result.reserve(horizon);
  GaitPhase phase = phase_; double elapsed = elapsed_;
  for (int k = 0; k < horizon; ++k) {
    double remaining = dt;
    while (remaining > 1e-12) {
      const double chunk = std::min(remaining, duration(phase) - elapsed);
      elapsed += chunk; remaining -= chunk;
      if (elapsed >= duration(phase) - 1e-12) { elapsed = 0.0; phase = next(phase); }
    }
    result.push_back(contactsFor(phase));
  }
  return result;
}

}  // namespace pi12
