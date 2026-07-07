#include "controller/PVT_Controller.h"
#include <yaml-cpp/yaml.h>
#include <algorithm>

namespace pi12 {

PVTController::PVTController(const std::string& path) {
  const YAML::Node root=YAML::LoadFile(path), defaults=root["default"];
  for(int i=0;i<kJointCount;++i) {
    const YAML::Node node=root[DataBus::joint_names[i]];
    kp_[i]=(node&&node["kp"]?node:defaults)["kp"].as<double>();
    kd_[i]=(node&&node["kd"]?node:defaults)["kd"].as<double>();
    limit_[i]=(node&&node["maxTorque"]?node:defaults)["maxTorque"].as<double>();
    rate_limit_[i]=(node&&node["maxTorqueRate"]?node:defaults)["maxTorqueRate"].as<double>();
  }
}

void PVTController::compute(DataBus& bus) {
  JointVector raw=bus.tau_feedforward+kp_.cwiseProduct(bus.q_des-bus.q)+kd_.cwiseProduct(bus.dq_des-bus.dq);
  if(!bus.wbc_ok || bus.safety_stop) raw=-2.0*bus.dq+5.0*(bus.q_des-bus.q);
  for(int i=0;i<kJointCount;++i) raw[i]=std::clamp(raw[i],-limit_[i],limit_[i]);
  if(!initialized_) { filtered_.setZero(); initialized_=true; }
  const JointVector desired=0.75*filtered_+0.25*raw;
  for(int i=0;i<kJointCount;++i) {
    const double maximum_step=rate_limit_[i]*bus.control_dt;
    filtered_[i]+=std::clamp(desired[i]-filtered_[i],-maximum_step,maximum_step);
  }
  bus.tau_command=filtered_;
}

}  // namespace pi12
