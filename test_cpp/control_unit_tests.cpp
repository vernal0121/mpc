#include "Config.h"
#include "databus/DataBus.h"
#include "mpc/GaitScheduler.h"
#include "mpc/MPC.h"
#include "planning/FootPlacement.h"
#include "controller/PVT_Controller.h"
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  const auto config=pi12::ControlConfig::load("config/mpc_config.yaml");
  pi12::DataBus bus; bus.control_dt=config.control_dt; bus.walk=true; bus.vx_des=0.04;
  bus.base_position=Eigen::Vector3d(0,0,0.30);bus.base_position_des=bus.base_position;
  bus.foot_position[0]=Eigen::Vector3d(0,-0.08,0);bus.foot_position[1]=Eigen::Vector3d(0,0.08,0);
  bus.normal_force=Eigen::Vector2d(34,34);
  pi12::GaitScheduler gait(config);
  for(int i=0;i<400;++i) {
    gait.update(bus); const auto plan=gait.contactPlan(config.horizon,config.mpc_dt);
    for(const auto& contacts:plan) assert(contacts[0]||contacts[1]);
  }
  assert(bus.completed_steps>=2 && bus.completed_steps<=4);
  pi12::FootPlacement placement(config); placement.update(bus);
  for(const auto& target:bus.swing_targets) if(target.active) assert(target.position.allFinite());
  pi12::MPC mpc(config); const auto plan=std::vector<std::array<bool,2>>(config.horizon,{true,true});
  assert(mpc.solve(bus,plan)); assert(bus.mpc_wrenches.allFinite());
  const double vertical=bus.mpc_wrenches(0,2)+bus.mpc_wrenches(1,2);
  assert(vertical>0.5*config.mass*9.81 && vertical<1.5*config.mass*9.81);
  pi12::PVTController pvt("config/joint_ctrl_config.json");
  bus.q.setZero();bus.q_des.setZero();bus.dq.setZero();bus.dq_des.setZero();bus.tau_feedforward.setConstant(21.0);bus.wbc_ok=true;
  pvt.compute(bus); assert(bus.tau_command.cwiseAbs().maxCoeff()<=120.0*bus.control_dt+1e-9);
  std::cout<<"control unit tests passed\n";
  return 0;
}
