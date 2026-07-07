#pragma once

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

namespace pi12 {

constexpr int kJointCount = 12;
constexpr int kFootCount = 2;
using JointVector = Eigen::Matrix<double, kJointCount, 1>;
using WrenchMatrix = Eigen::Matrix<double, kFootCount, 6>;

enum class GaitPhase { DoubleSupportRight, RightSwing, DoubleSupportLeft, LeftSwing };

struct SwingTarget {
  bool active{false};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
};

class DataBus {
 public:
  static const std::array<std::string, kJointCount> joint_names;

  double time{0.0};
  double control_dt{0.004};
  Eigen::Vector3d base_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d base_velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d base_rpy{Eigen::Vector3d::Zero()};
  Eigen::Vector3d base_omega{Eigen::Vector3d::Zero()};
  Eigen::Vector3d com_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d com_velocity{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond base_quaternion{Eigen::Quaterniond::Identity()};
  JointVector q{JointVector::Zero()};
  JointVector dq{JointVector::Zero()};

  std::array<Eigen::Vector3d, kFootCount> foot_position{};
  std::array<Eigen::Vector3d, kFootCount> foot_velocity{};
  std::array<Eigen::Matrix3d, kFootCount> foot_rotation{Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
  std::array<bool, kFootCount> contacts{true, true};
  std::array<bool, kFootCount> planned_contacts{true, true};
  Eigen::Vector2d normal_force{Eigen::Vector2d::Zero()};
  WrenchMatrix measured_wrenches{WrenchMatrix::Zero()};

  double vx_des{0.0};
  double vy_des{0.0};
  double wz_des{0.0};
  double vx_target{0.0};
  double vy_target{0.0};
  double wz_target{0.0};
  bool walk{false};
  bool safety_stop{false};
  Eigen::Vector3d base_position_des{Eigen::Vector3d::Zero()};
  Eigen::Vector3d com_position_des{Eigen::Vector3d::Zero()};
  Eigen::Vector3d base_rpy_des{Eigen::Vector3d::Zero()};

  GaitPhase gait_phase{GaitPhase::DoubleSupportRight};
  double gait_phase_ratio{0.0};
  std::array<SwingTarget, kFootCount> swing_targets{};
  WrenchMatrix mpc_wrenches{WrenchMatrix::Zero()};
  WrenchMatrix wbc_wrenches{WrenchMatrix::Zero()};
  Eigen::Vector3d mpc_com_acc{Eigen::Vector3d::Zero()};
  Eigen::Vector3d mpc_angular_acc{Eigen::Vector3d::Zero()};
  bool mpc_ok{false};
  double mpc_ms{0.0};

  JointVector q_des{JointVector::Zero()};
  JointVector dq_des{JointVector::Zero()};
  JointVector qdd_des{JointVector::Zero()};
  JointVector tau_feedforward{JointVector::Zero()};
  JointVector tau_command{JointVector::Zero()};
  bool wbc_ok{false};
  double wbc_ms{0.0};
  int completed_steps{0};
};

}  // namespace pi12
