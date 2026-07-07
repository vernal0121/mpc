#pragma once

#include "databus/DataBus.h"
#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

namespace pi12 {

template <int N>
Eigen::Matrix<double, N, 1> yamlVector(const YAML::Node& node) {
  if (!node || static_cast<int>(node.size()) != N) throw std::runtime_error("invalid YAML vector length");
  Eigen::Matrix<double, N, 1> result;
  for (int i = 0; i < N; ++i) result[i] = node[i].as<double>();
  return result;
}

struct ControlConfig {
  double physics_dt{0.001}, control_dt{0.004}, mpc_dt{0.02}, duration{0.0}, spawn_height{0.305}, max_position_lead{0.04}, command_filter_time{0.15};
  double mass{6.93973513};
  Eigen::Vector3d inertia_diag{0.17988, 0.15310, 0.04121};
  JointVector nominal_q{JointVector::Zero()}, torque_limit{JointVector::Constant(21.0)};
  double swing_time{0.38}, double_support_time{0.12}, contact_threshold{8.0}, touchdown_min_phase{0.75}, touchdown_debounce{0.02};
  double step_height{0.04}, kp_vx{0.12}, kp_vy{0.10}, kp_wz{0.08};
  int horizon{10};
  double friction{0.65}, fz_max{100.0}, foot_half_length{0.08475}, foot_half_width{0.036};
  Eigen::Matrix<double, 12, 1> state_weight{Eigen::Matrix<double, 12, 1>::Ones()};
  double input_weight{0.0002};
  double contact_weight{1e4}, base_weight{1e3}, swing_weight{200}, posture_weight{10}, regularization{1e-6};
  Eigen::Matrix<double, 6, 1> base_kp{Eigen::Matrix<double, 6, 1>::Constant(80)};
  Eigen::Matrix<double, 6, 1> base_kd{Eigen::Matrix<double, 6, 1>::Constant(14)};
  double swing_kp{180}, swing_kd{24}, posture_kp{35}, posture_kd{3};
  double estimator_alpha{0.2};

  static ControlConfig load(const std::string& path) {
    const YAML::Node root = YAML::LoadFile(path);
    ControlConfig c;
    const auto sim = root["simulation"], robot = root["robot"], gait = root["gait"];
    const auto mpc = root["mpc"], wbc = root["wbc"];
    c.physics_dt=sim["physics_dt"].as<double>(); c.control_dt=sim["control_dt"].as<double>();
    c.mpc_dt=sim["mpc_dt"].as<double>(); c.duration=sim["duration"].as<double>(); c.spawn_height=sim["spawn_height"].as<double>(); c.max_position_lead=sim["max_position_lead"].as<double>(); c.command_filter_time=sim["command_filter_time"].as<double>();
    c.mass=robot["mass"].as<double>(); c.inertia_diag=yamlVector<3>(robot["inertia_diag"]);
    c.nominal_q=yamlVector<12>(robot["nominal_q"]); c.torque_limit=yamlVector<12>(robot["torque_limit"]);
    c.swing_time=gait["swing_time"].as<double>(); c.double_support_time=gait["double_support_time"].as<double>();
    c.contact_threshold=gait["contact_force_threshold"].as<double>(); c.touchdown_min_phase=gait["touchdown_min_phase"].as<double>(); c.touchdown_debounce=gait["touchdown_debounce"].as<double>(); c.step_height=gait["step_height"].as<double>();
    c.kp_vx=gait["kp_vx"].as<double>(); c.kp_vy=gait["kp_vy"].as<double>(); c.kp_wz=gait["kp_wz"].as<double>();
    c.horizon=mpc["horizon"].as<int>(); c.friction=mpc["friction"].as<double>(); c.fz_max=mpc["fz_max"].as<double>();
    c.foot_half_length=mpc["foot_half_length"].as<double>(); c.foot_half_width=mpc["foot_half_width"].as<double>();
    c.state_weight=yamlVector<12>(mpc["state_weight"]); c.input_weight=mpc["input_weight"].as<double>();
    c.contact_weight=wbc["contact_weight"].as<double>(); c.base_weight=wbc["base_weight"].as<double>();
    c.swing_weight=wbc["swing_weight"].as<double>(); c.posture_weight=wbc["posture_weight"].as<double>();
    c.regularization=wbc["regularization"].as<double>(); c.base_kp=yamlVector<6>(wbc["base_kp"]); c.base_kd=yamlVector<6>(wbc["base_kd"]);
    c.swing_kp=wbc["swing_kp"].as<double>(); c.swing_kd=wbc["swing_kd"].as<double>();
    c.posture_kp=wbc["posture_kp"].as<double>(); c.posture_kd=wbc["posture_kd"].as<double>();
    c.estimator_alpha=root["estimator"]["velocity_filter_alpha"].as<double>();
    return c;
  }
};

}  // namespace pi12
