#include "wbc/WBC_QP.h"
#include "interface/MJ_Interface.h"
#include "wbc/PriorityTasks.h"
#include <mujoco/mujoco.h>
#include <algorithm>
#include <vector>

namespace pi12 {

WBCQP::WBCQP(const ControlConfig& config, MJInterface& interface) : config_(config), interface_(interface) {}

bool WBCQP::solve(DataBus& bus) {
  mjModel* model=interface_.model(); mjData* data=interface_.data(); const int nv=model->nv;
  Eigen::MatrixXd H=config_.regularization*Eigen::MatrixXd::Identity(nv,nv); Eigen::VectorXd g=Eigen::VectorXd::Zero(nv);
  Eigen::Map<const Eigen::VectorXd> velocity(data->qvel,nv);

  Eigen::MatrixXd base=Eigen::MatrixXd::Zero(6,nv); base.leftCols(6)=Eigen::Matrix<double,6,6>::Identity();
  Eigen::VectorXd base_target(6);
  Eigen::Matrix<double,6,1> pose_error, velocity_error;
  pose_error << bus.base_position_des-bus.base_position,bus.base_rpy_des-bus.base_rpy;
  pose_error[5]=std::remainder(pose_error[5],2*M_PI);
  Eigen::Vector2d desired_xy;
  const double yaw=bus.base_rpy.z(); desired_xy << std::cos(yaw)*bus.vx_des-std::sin(yaw)*bus.vy_des,std::sin(yaw)*bus.vx_des+std::cos(yaw)*bus.vy_des;
  velocity_error << Eigen::Vector3d(desired_xy.x(),desired_xy.y(),0)-bus.base_velocity,Eigen::Vector3d(0,0,bus.wz_des)-bus.base_omega;
  base_target=config_.base_kp.cwiseProduct(pose_error)+config_.base_kd.cwiseProduct(velocity_error);
  base_target.head<3>()+=bus.mpc_com_acc;
  // The SRBD angular model is intentionally low-order. Bound its feed-forward
  // so contact/model mismatch cannot excite the high-gain attitude loop.
  addWeightedTask(H,g,base,base_target,config_.base_weight);

  for(int foot=0;foot<2;++foot) {
    Eigen::MatrixXd jac; interface_.siteJacobian(foot,jac);
    const bool support=bus.planned_contacts[foot];
    if(support) addWeightedTask(H,g,jac,-25.0*jac*velocity,config_.contact_weight);
    if(bus.swing_targets[foot].active) {
      const auto& target=bus.swing_targets[foot];
      Eigen::Vector3d desired=target.acceleration+config_.swing_kp*(target.position-bus.foot_position[foot])+config_.swing_kd*(target.velocity-bus.foot_velocity[foot]);
      addWeightedTask(H,g,jac.topRows(3),desired,config_.swing_weight);
    }
  }
  // Keep the feet from converging over many steps.  The planner supplies an
  // absolute lateral target, while this WBC task enforces the actual planar
  // distance using both site Jacobians.  Contact tasks pin stance feet, so in
  // single support the correction naturally goes to the swing leg.
  const Eigen::Vector2d separation=bus.foot_position[1].head<2>()-bus.foot_position[0].head<2>();
  if(nominal_stance_width_<=0.0) nominal_stance_width_=std::clamp(separation.norm(),0.12,0.20);
  const double safe_width=nominal_stance_width_;
  if(separation.norm()>1e-6) {
    const Eigen::Vector2d direction=separation.normalized();
    Eigen::MatrixXd right_jac,left_jac; interface_.siteJacobian(0,right_jac); interface_.siteJacobian(1,left_jac);
    Eigen::MatrixXd width_jacobian=direction.x()*(left_jac.row(0)-right_jac.row(0))+
                                   direction.y()*(left_jac.row(1)-right_jac.row(1));
    const double relative_speed=direction.dot(bus.foot_velocity[1].head<2>()-bus.foot_velocity[0].head<2>());
    Eigen::VectorXd width_target(1);
    width_target[0]=80.0*(safe_width-separation.norm())-12.0*relative_speed;
    // Backward walking has less ankle authority on this model; use a softer
    // width task there so stance-width protection cannot overpower pitch
    // recovery.  Forward/lateral motion can enforce it more strongly.
    const double width_weight=bus.vx_des<-0.003?2000.0:5000.0;
    addWeightedTask(H,g,width_jacobian,width_target,width_weight);
  }
  Eigen::MatrixXd posture=Eigen::MatrixXd::Zero(kJointCount,nv);
  for(int joint=0;joint<kJointCount;++joint) posture(joint,interface_.dofIndices()[joint])=1.0;
  const JointVector posture_target=config_.posture_kp*(config_.nominal_q-bus.q)-config_.posture_kd*bus.dq;
  addWeightedTask(H,g,posture,posture_target,config_.posture_weight);

  Eigen::LDLT<Eigen::MatrixXd> factor(H); Eigen::VectorXd qdd=factor.solve(g);
  if(factor.info()!=Eigen::Success || !qdd.allFinite()) { bus.wbc_ok=false; bus.tau_feedforward=-1.5*bus.dq; return false; }

  using RowMajorMatrix=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
  RowMajorMatrix mass(nv,nv); mj_fullM(model,mass.data(),data->qM);
  Eigen::VectorXd generalized=mass*qdd+Eigen::Map<const Eigen::VectorXd>(data->qfrc_bias,nv);
  std::vector<int> active_feet; for(int foot=0;foot<2;++foot) if(bus.planned_contacts[foot]) active_feet.push_back(foot);
  Eigen::MatrixXd base_wrench_map=Eigen::MatrixXd::Zero(6,6*active_feet.size());
  Eigen::VectorXd desired_wrenches(6*active_feet.size()); std::vector<Eigen::MatrixXd> contact_jacobians(2);
  for(int index=0;index<static_cast<int>(active_feet.size());++index) {
    const int foot=active_feet[index]; interface_.siteJacobian(foot,contact_jacobians[foot]);
    base_wrench_map.block(0,6*index,6,6)=contact_jacobians[foot].transpose().topRows(6);
    desired_wrenches.segment<6>(6*index)=bus.mpc_wrenches.row(foot).transpose();
  }
  if(!active_feet.empty()) {
    const Eigen::VectorXd residual=generalized.head(6)-base_wrench_map*desired_wrenches;
    const Eigen::MatrixXd inverse=(base_wrench_map*base_wrench_map.transpose()+1e-5*Eigen::MatrixXd::Identity(6,6)).inverse();
    desired_wrenches+=base_wrench_map.transpose()*inverse*residual;
  }
  bus.wbc_wrenches.setZero();
  for(int index=0;index<static_cast<int>(active_feet.size());++index) {
    const int foot=active_feet[index]; Eigen::Matrix<double,6,1> wrench=desired_wrenches.segment<6>(6*index);
    Eigen::Vector3d local_force=bus.foot_rotation[foot].transpose()*wrench.head<3>();
    Eigen::Vector3d local_moment=bus.foot_rotation[foot].transpose()*wrench.tail<3>();
    local_force.z()=std::clamp(local_force.z(),2.0,config_.fz_max);
    local_force.x()=std::clamp(local_force.x(),-config_.friction*local_force.z(),config_.friction*local_force.z());
    local_force.y()=std::clamp(local_force.y(),-config_.friction*local_force.z(),config_.friction*local_force.z());
    local_moment.x()=std::clamp(local_moment.x(),-config_.foot_half_width*local_force.z(),config_.foot_half_width*local_force.z());
    local_moment.y()=std::clamp(local_moment.y(),-config_.foot_half_length*local_force.z(),config_.foot_half_length*local_force.z());
    local_moment.z()=std::clamp(local_moment.z(),-0.025*local_force.z(),0.025*local_force.z());
    wrench.head<3>()=bus.foot_rotation[foot]*local_force; wrench.tail<3>()=bus.foot_rotation[foot]*local_moment;
    bus.wbc_wrenches.row(foot)=wrench.transpose();
    generalized.noalias()-=contact_jacobians[foot].transpose()*wrench;
  }
  for(int joint=0;joint<kJointCount;++joint) {
    bus.qdd_des[joint]=qdd[interface_.dofIndices()[joint]];
    bus.tau_feedforward[joint]=generalized[interface_.dofIndices()[joint]];
  }
  // Integrate only the active swing leg. Stance references return to the
  // bounded nominal pose, preventing the whole-body acceleration drift that
  // otherwise accumulates in a low-damping actuator model.
  for(int foot=0;foot<2;++foot) {
    Eigen::Matrix<double,6,1> sagittal_delta=Eigen::Matrix<double,6,1>::Zero();
    Eigen::Matrix<double,6,1> lateral_delta=Eigen::Matrix<double,6,1>::Zero();
    if(bus.swing_targets[foot].active) {
      Eigen::MatrixXd jac; interface_.siteJacobian(foot,jac); Eigen::Matrix<double,2,6> sagittal_jacobian;
      for(int column=0;column<6;++column) {
        const int dof=interface_.dofIndices()[6*foot+column]; sagittal_jacobian(0,column)=jac(0,dof); sagittal_jacobian(1,column)=jac(2,dof);
      }
      const Eigen::Vector2d error(bus.swing_targets[foot].position.x()-bus.foot_position[foot].x(),bus.swing_targets[foot].position.z()-bus.foot_position[foot].z());
      sagittal_delta=sagittal_jacobian.transpose()*(sagittal_jacobian*sagittal_jacobian.transpose()+5e-4*Eigen::Matrix2d::Identity()).inverse()*error;

      // The lateral command must also reach the low-level position loop.  Use
      // only hip/ankle roll for Y tracking: a full 3-D inverse couples the
      // weak yaw joint into the sagittal solution and can cross the feet.
      Eigen::Matrix<double,1,2> lateral_jacobian;
      lateral_jacobian << jac(1,interface_.dofIndices()[6*foot+1]),
                          jac(1,interface_.dofIndices()[6*foot+5]);
      const double lateral_error=std::clamp(bus.swing_targets[foot].position.y()-bus.foot_position[foot].y(),-0.025,0.025);
      const Eigen::Vector2d roll_delta=lateral_jacobian.transpose()*
          (lateral_error/(lateral_jacobian.squaredNorm()+1e-3));
      lateral_delta[1]=roll_delta[0]; lateral_delta[5]=roll_delta[1];
    }
    for(int local=0;local<6;++local) {
      const int joint=6*foot+local;
      if(bus.swing_targets[foot].active) {
        const double target=std::clamp(bus.q[joint]+0.45*sagittal_delta[local]+0.22*lateral_delta[local],
                                       config_.nominal_q[joint]-0.30,config_.nominal_q[joint]+0.30);
        const double blend=std::min(1.0,bus.control_dt/0.06); bus.q_des[joint]+=blend*(target-bus.q_des[joint]);
        bus.dq_des[joint]=std::clamp((target-bus.q[joint])/0.06,-1.5,1.5);
      } else {
        const double blend=std::min(1.0,bus.control_dt/0.12); bus.q_des[joint]+=blend*(config_.nominal_q[joint]-bus.q_des[joint]); bus.dq_des[joint]*=(1.0-blend);
      }
    }
  }
  bus.wbc_ok=bus.tau_feedforward.allFinite() && qdd.allFinite();
  return bus.wbc_ok;
}

}  // namespace pi12
