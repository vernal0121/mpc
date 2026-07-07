#include "logging/CsvLogger.h"
#include <filesystem>
#include <iomanip>

namespace pi12 {

CsvLogger::CsvLogger(const std::string& directory, const ControlConfig& config) : config_(config) {
  std::filesystem::create_directories(directory);
  joints_.open(directory+"/joint_states.csv"); torques_.open(directory+"/wbc_torques.csv");
  diagnostics_.open(directory+"/diagnostics.csv"); targets_.open(directory+"/mpc_targets.csv");
  joints_<<"time"; for(const auto& name:DataBus::joint_names) joints_<<",q_"<<name; for(const auto& name:DataBus::joint_names) joints_<<",dq_"<<name; joints_<<'\n';
  torques_<<"time"; for(const auto& name:DataBus::joint_names) torques_<<','<<name; torques_<<'\n';
  diagnostics_<<"time,zmp_x,zmp_y,mpc_zmp_x,mpc_zmp_y,xmin,xmax,ymin,ymax,com_x,com_y,com_z,target_x,target_y,target_z";
  for(const char* foot:{"r","l"}) for(const char* axis:{"x","y","z","mx","my","mz"}) diagnostics_<<",f"<<foot<<'_'<<axis;
  diagnostics_<<",contact_r,contact_l,planned_contact_r,planned_contact_l,mpc_ok,wbc_ok,mpc_ms,wbc_ms,steps,base_roll,base_pitch,base_yaw,omega_x,omega_y,omega_z,vel_x,vel_y,vel_z,safety_stop,r_foot_x,r_foot_y,r_foot_z,l_foot_x,l_foot_y,l_foot_z\n";
  targets_<<"time,x,y,z,roll,pitch,yaw,vx,vy,vz,wx,wy,wz\n";
  for(auto* stream:{&joints_,&torques_,&diagnostics_,&targets_}) *stream<<std::setprecision(10);
}

void CsvLogger::write(const DataBus& bus) {
  joints_<<bus.time; for(double v:bus.q) joints_<<','<<v; for(double v:bus.dq) joints_<<','<<v; joints_<<'\n';
  torques_<<bus.time; for(double v:bus.tau_command) torques_<<','<<v; torques_<<'\n';
  Eigen::Vector3d force=bus.measured_wrenches.leftCols<3>().colwise().sum().transpose(), origin=Eigen::Vector3d::Zero();
  for(int foot=0;foot<2;++foot) origin+=bus.foot_position[foot].cross(bus.measured_wrenches.row(foot).head<3>().transpose())+bus.measured_wrenches.row(foot).tail<3>().transpose();
  const double zmp_x=force.z()>1e-6?-origin.y()/force.z():0, zmp_y=force.z()>1e-6?origin.x()/force.z():0;
  double xmin=1e9,xmax=-1e9,ymin=1e9,ymax=-1e9;
  for(int foot=0;foot<2;++foot) if(bus.contacts[foot]||bus.planned_contacts[foot]) {
    for(double x:{-config_.foot_half_length,config_.foot_half_length}) for(double y:{-config_.foot_half_width,config_.foot_half_width}) {
      Eigen::Vector3d p=bus.foot_position[foot]+bus.foot_rotation[foot]*Eigen::Vector3d(x,y,0); xmin=std::min(xmin,p.x());xmax=std::max(xmax,p.x());ymin=std::min(ymin,p.y());ymax=std::max(ymax,p.y());
    }
  }
  diagnostics_<<bus.time<<','<<zmp_x<<','<<zmp_y<<','<<zmp_x<<','<<zmp_y<<','<<xmin<<','<<xmax<<','<<ymin<<','<<ymax<<','<<bus.com_position.x()<<','<<bus.com_position.y()<<','<<bus.com_position.z()<<','<<bus.com_position_des.x()<<','<<bus.com_position_des.y()<<','<<bus.com_position_des.z();
  for(int foot=0;foot<2;++foot) for(int axis=0;axis<6;++axis) diagnostics_<<','<<bus.measured_wrenches(foot,axis);
  diagnostics_<<','<<bus.contacts[0]<<','<<bus.contacts[1]<<','<<bus.planned_contacts[0]<<','<<bus.planned_contacts[1]<<','<<bus.mpc_ok<<','<<bus.wbc_ok<<','<<bus.mpc_ms<<','<<bus.wbc_ms<<','<<bus.completed_steps<<','<<bus.base_rpy.x()<<','<<bus.base_rpy.y()<<','<<bus.base_rpy.z()<<','<<bus.base_omega.x()<<','<<bus.base_omega.y()<<','<<bus.base_omega.z()<<','<<bus.base_velocity.x()<<','<<bus.base_velocity.y()<<','<<bus.base_velocity.z()<<','<<bus.safety_stop<<','<<bus.foot_position[0].x()<<','<<bus.foot_position[0].y()<<','<<bus.foot_position[0].z()<<','<<bus.foot_position[1].x()<<','<<bus.foot_position[1].y()<<','<<bus.foot_position[1].z()<<'\n';
  targets_<<bus.time<<','<<bus.base_position_des.x()<<','<<bus.base_position_des.y()<<','<<bus.base_position_des.z()<<','<<bus.base_rpy_des.x()<<','<<bus.base_rpy_des.y()<<','<<bus.base_rpy_des.z()<<','<<bus.vx_des<<','<<bus.vy_des<<",0,0,0,"<<bus.wz_des<<'\n';
}

}  // namespace pi12
