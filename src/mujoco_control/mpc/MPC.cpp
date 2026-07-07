#include "mpc/MPC.h"
#include <algorithm>
#include <cmath>

namespace pi12 {

MPC::MPC(const ControlConfig& config) : config_(config), last_solution_(Eigen::VectorXd::Zero(12 * config.horizon)) {}

Eigen::Matrix3d MPC::skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d result; result << 0,-v.z(),v.y(), v.z(),0,-v.x(), -v.y(),v.x(),0; return result;
}

void MPC::projectWrench(Eigen::Matrix<double,6,1>& world, const Eigen::Matrix3d& rotation, bool contact) const {
  if (!contact) { world.setZero(); return; }
  Eigen::Vector3d force = rotation.transpose() * world.head<3>();
  Eigen::Vector3d moment = rotation.transpose() * world.tail<3>();
  force.z() = std::clamp(force.z(), 2.0, config_.fz_max);
  force.x() = std::clamp(force.x(), -config_.friction*force.z(), config_.friction*force.z());
  force.y() = std::clamp(force.y(), -config_.friction*force.z(), config_.friction*force.z());
  moment.x() = std::clamp(moment.x(), -config_.foot_half_width*force.z(), config_.foot_half_width*force.z());
  moment.y() = std::clamp(moment.y(), -config_.foot_half_length*force.z(), config_.foot_half_length*force.z());
  moment.z() = std::clamp(moment.z(), -0.025*force.z(), 0.025*force.z());
  world.head<3>() = rotation * force; world.tail<3>() = rotation * moment;
}

bool MPC::solve(DataBus& bus, const std::vector<std::array<bool,2>>& contact_plan) {
  const int N = config_.horizon, nx = 12, nu = 12;
  if (static_cast<int>(contact_plan.size()) != N) return false;
  const double dt = config_.mpc_dt;
  Eigen::MatrixXd A = Eigen::MatrixXd::Identity(nx,nx), B = Eigen::MatrixXd::Zero(nx,nu);
  A.block<3,3>(0,6) = dt * Eigen::Matrix3d::Identity(); A.block<3,3>(3,9) = dt * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d inertia_inv = config_.inertia_diag.cwiseInverse().asDiagonal();
  for (int foot = 0; foot < 2; ++foot) {
    const int col = 6*foot; Eigen::Matrix<double,3,6> moment;
    moment << skew(bus.foot_position[foot]-bus.com_position), Eigen::Matrix3d::Identity();
    B.block<3,3>(0,col) = 0.5*dt*dt/config_.mass*Eigen::Matrix3d::Identity();
    B.block<3,3>(6,col) = dt/config_.mass*Eigen::Matrix3d::Identity();
    B.block(3,col,3,6) = 0.5*dt*dt*inertia_inv*moment;
    B.block(9,col,3,6) = dt*inertia_inv*moment;
  }
  Eigen::VectorXd affine = Eigen::VectorXd::Zero(nx); affine[2] = -0.5*dt*dt*9.81; affine[8] = -dt*9.81;
  Eigen::VectorXd x0(nx); x0 << bus.com_position,bus.base_rpy,bus.com_velocity,bus.base_omega;
  Eigen::MatrixXd G = Eigen::MatrixXd::Zero(nx*N,nu*N), influence = Eigen::MatrixXd::Zero(nx,nu*N);
  Eigen::VectorXd offset(nx*N), current = x0;
  for (int k=0;k<N;++k) { influence=A*influence; influence.block(0,nu*k,nx,nu)+=B; current=A*current+affine; G.block(nx*k,0,nx,nu*N)=influence; offset.segment(nx*k,nx)=current; }
  Eigen::VectorXd reference(nx*N); const double yaw=bus.base_rpy.z();
  Eigen::Matrix2d yaw_rotation; yaw_rotation << std::cos(yaw),-std::sin(yaw),std::sin(yaw),std::cos(yaw);
  const Eigen::Vector2d velocity_world=yaw_rotation*Eigen::Vector2d(bus.vx_des,bus.vy_des);
  for (int k=0;k<N;++k) {
    Eigen::VectorXd target(nx); target.setZero();
    target.segment<3>(0)=bus.com_position_des; target[0]+=velocity_world.x()*(k+1)*dt; target[1]+=velocity_world.y()*(k+1)*dt;
    target.segment<3>(3)=bus.base_rpy_des; target[5]+=bus.wz_des*(k+1)*dt;
    target[6]=velocity_world.x(); target[7]=velocity_world.y(); target[11]=bus.wz_des;
    reference.segment(nx*k,nx)=target;
  }
  Eigen::VectorXd qdiag(nx*N); for(int k=0;k<N;++k) qdiag.segment<12>(nx*k)=config_.state_weight;
  const Eigen::MatrixXd weightedG=qdiag.asDiagonal()*G;
  Eigen::MatrixXd H=G.transpose()*weightedG+config_.input_weight*Eigen::MatrixXd::Identity(nu*N,nu*N);
  Eigen::VectorXd rhs=-G.transpose()*(qdiag.asDiagonal()*(offset-reference));
  Eigen::LDLT<Eigen::MatrixXd> factor(H); Eigen::VectorXd solution=factor.solve(rhs);
  const bool valid=factor.info()==Eigen::Success && solution.allFinite();
  if (!valid) solution.setZero(nu*N);
  for(int k=0;k<N;++k) for(int foot=0;foot<2;++foot) {
    Eigen::Matrix<double,6,1> wrench=solution.segment<6>(nu*k+6*foot);
    if (!valid && contact_plan[k][foot]) wrench[2]=config_.mass*9.81/(contact_plan[k][0]+contact_plan[k][1]);
    projectWrench(wrench,bus.foot_rotation[foot],contact_plan[k][foot]); solution.segment<6>(nu*k+6*foot)=wrench;
  }
  last_solution_=solution;
  for(int foot=0;foot<2;++foot) bus.mpc_wrenches.row(foot)=solution.segment<6>(6*foot).transpose();
  const Eigen::Vector3d force=bus.mpc_wrenches.leftCols<3>().colwise().sum().transpose();
  Eigen::Vector3d moment=Eigen::Vector3d::Zero();
  for(int foot=0;foot<2;++foot) moment+=(bus.foot_position[foot]-bus.com_position).cross(bus.mpc_wrenches.row(foot).head<3>().transpose())+bus.mpc_wrenches.row(foot).tail<3>().transpose();
  bus.mpc_com_acc=force/config_.mass+Eigen::Vector3d(0,0,-9.81); bus.mpc_angular_acc=inertia_inv*moment; bus.mpc_ok=valid;
  return valid;
}

}  // namespace pi12
