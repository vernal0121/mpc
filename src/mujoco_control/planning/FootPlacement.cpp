#include "planning/FootPlacement.h"
#include <algorithm>
#include <cmath>

namespace pi12 {

FootPlacement::FootPlacement(const ControlConfig& c)
    : swing_time_(c.swing_time), step_height_(c.step_height), kp_vx_(c.kp_vx), kp_vy_(c.kp_vy), kp_wz_(c.kp_wz) {}

void FootPlacement::update(DataBus& bus) {
  if(nominal_half_stance_<=0.0) {
    nominal_half_stance_=0.5*std::abs(bus.foot_position[1].y()-bus.foot_position[0].y());
    nominal_half_stance_=std::clamp(nominal_half_stance_,0.06,0.10);
  }
  const int swing = bus.gait_phase == GaitPhase::RightSwing ? 0 : (bus.gait_phase == GaitPhase::LeftSwing ? 1 : -1);
  for (auto& target : bus.swing_targets) target.active = false;
  if (swing < 0) { active_foot_ = -1; return; }
  if (swing != active_foot_) {
    active_foot_ = swing; start_ = bus.foot_position[swing];
    const double yaw = bus.base_rpy.z();
    Eigen::Matrix2d rotation; rotation << std::cos(yaw),-std::sin(yaw),std::sin(yaw),std::cos(yaw);
    const Eigen::Vector2d desired_world = rotation * Eigen::Vector2d(bus.vx_des,bus.vy_des);
    // Raibert feed-forward includes the next half stance interval; using
    // 1.5*T compensates for the short double-support cadence of this model.
    Eigen::Vector2d placement = 1.5 * swing_time_ * desired_world;
    placement.x() += kp_vx_ * (desired_world.x() - bus.base_velocity.x());
    placement.y() += kp_vy_ * (desired_world.y() - bus.base_velocity.y());
    placement.y() += (swing == 0 ? -1.0 : 1.0) * kp_wz_ * bus.wz_des;
    placement = placement.cwiseMax(Eigen::Vector2d(-0.09,-0.07)).cwiseMin(Eigen::Vector2d(0.09,0.07));
    goal_ = start_; goal_.x() += placement.x(); goal_.z() = 0.0;
    // Lateral placement is absolute around the trunk, not accumulated from
    // the previous foothold.  Accumulating small velocity corrections makes
    // every forward step eat away at the stance width until the knees touch.
    double lateral_adjust=placement.y();
    if(std::abs(bus.vy_des)<0.003) lateral_adjust=std::clamp(lateral_adjust,-0.015,0.015);
    const double side=swing==0?-1.0:1.0;
    goal_.y()=bus.base_position.y()+side*nominal_half_stance_*std::cos(yaw)+lateral_adjust;
    // Never allow a lateral command to cross the feet.
    constexpr double kMinHalfStance = 0.035;
    if(swing==0) goal_.y()=std::min(goal_.y(),bus.base_position.y()-kMinHalfStance);
    else goal_.y()=std::max(goal_.y(),bus.base_position.y()+kMinHalfStance);
  }
  const double s = std::clamp(bus.gait_phase_ratio, 0.0, 1.0), T = swing_time_;
  const bool low_lift=std::abs(bus.vy_des)>std::abs(bus.vx_des) || bus.vx_des<0.0;
  const double lift = low_lift ? 0.5*step_height_ : step_height_;
  const double h = 10*std::pow(s,3)-15*std::pow(s,4)+6*std::pow(s,5);
  const double hd = (30*std::pow(s,2)-60*std::pow(s,3)+30*std::pow(s,4))/T;
  const double hdd = (60*s-180*std::pow(s,2)+120*std::pow(s,3))/(T*T);
  const Eigen::Vector3d delta = goal_ - start_;
  auto& target = bus.swing_targets[swing]; target.active = true;
  target.position = start_ + h * delta; target.velocity = hd * delta; target.acceleration = hdd * delta;
  target.position.z() += 4*lift*s*(1-s);
  target.velocity.z() += 4*lift*(1-2*s)/T;
  target.acceleration.z() -= 8*lift/(T*T);
}

}  // namespace pi12
