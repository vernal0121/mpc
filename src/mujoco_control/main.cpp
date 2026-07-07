#include "Config.h"
#include "controller/PVT_Controller.h"
#include "databus/DataBus.h"
#include "estimation/StateEstimator.h"
#include "interface/MJ_Interface.h"
#include "interface/OfficialViewer.h"
#include "logging/CsvLogger.h"
#include "mpc/GaitScheduler.h"
#include "mpc/MPC.h"
#include "planning/FootPlacement.h"
#include "wbc/WBC_QP.h"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <thread>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
struct Options {
  std::string model="src/pi_12dof_release_v1/mjcf/pi_12dof_release_v1.xml";
  std::string config="config/mpc_config.yaml";
  std::string joint_config="config/joint_ctrl_config.json";
  std::string output="results/mujoco";
  bool headless=false;
  double duration=-1.0, vx=0.0, vy=0.0, yaw_rate=0.0, reset_at=-1.0;
};

Options parse(int argc,char** argv) {
  Options o;
  for(int i=1;i<argc;++i) {
    const std::string arg=argv[i];
    auto value=[&](){if(++i>=argc) throw std::runtime_error("missing value after "+arg);return std::string(argv[i]);};
    if(arg=="--model")o.model=value(); else if(arg=="--config")o.config=value(); else if(arg=="--joint-config")o.joint_config=value();
    else if(arg=="--output")o.output=value(); else if(arg=="--duration")o.duration=std::stod(value());
    else if(arg=="--vx")o.vx=std::stod(value()); else if(arg=="--vy")o.vy=std::stod(value()); else if(arg=="--yaw-rate")o.yaw_rate=std::stod(value());
    else if(arg=="--reset-at")o.reset_at=std::stod(value());
    else if(arg=="--headless")o.headless=true;
    else if(arg=="--help") { std::cout<<"walk_mpc_wbc [--headless] [--duration SEC] [--vx MPS] [--vy MPS] [--yaw-rate RADPS]\n"
                                             "             [--reset-at SEC] [--model PATH] [--config PATH] [--joint-config PATH] [--output DIR]\n"; std::exit(0); }
    else throw std::runtime_error("unknown argument: "+arg);
  }
  return o;
}
}

int main(int argc,char** argv) {
  try {
    const Options options=parse(argc,argv); const pi12::ControlConfig config=pi12::ControlConfig::load(options.config);
    pi12::DataBus bus;
    // The official Simulate application owns the GUI.  MJInterface remains
    // headless so two GLFW contexts never compete for the same model/data.
    pi12::MJInterface simulation(options.model,config,true);
    std::unique_ptr<pi12::StateEstimator> estimator;
    std::unique_ptr<pi12::GaitScheduler> gait;
    std::unique_ptr<pi12::FootPlacement> feet;
    std::unique_ptr<pi12::MPC> mpc;
    std::unique_ptr<pi12::WBCQP> wbc;
    std::unique_ptr<pi12::PVTController> pvt;
    pi12::CsvLogger logger(options.output,config);
    const auto model_path=std::filesystem::absolute(options.model).lexically_normal();
    const auto config_path=std::filesystem::absolute(options.config).lexically_normal();
    const auto output_path=std::filesystem::absolute(options.output).lexically_normal();
    std::cout<<"MuJoCo model : "<<model_path<<'\n'
             <<"Control config: "<<config_path<<'\n'
             <<"Output folder : "<<output_path<<'\n'
             <<"Model size    : nq="<<simulation.model()->nq<<" nv="<<simulation.model()->nv<<" nu="<<simulation.model()->nu<<'\n'
             <<"Rates         : physics="<<1.0/config.physics_dt<<" Hz, control="<<1.0/config.control_dt<<" Hz, MPC="<<1.0/config.mpc_dt<<" Hz\n";
    if(!options.headless) std::cout<<"Viewer        : official MuJoCo Simulate UI (full menus)\n"
                                    <<"Keys          : W/S forward/back, A/D turn, Q/E lateral, Space stop, P pause, R reset, Esc exit\n";
    {
      std::ofstream info(output_path/"run_info.txt");
      info<<"model="<<model_path<<"\nconfig="<<config_path<<"\noutput="<<output_path
          <<"\nphysics_hz="<<1.0/config.physics_dt<<"\ncontrol_hz="<<1.0/config.control_dt
          <<"\nmpc_hz="<<1.0/config.mpc_dt<<"\nnq="<<simulation.model()->nq
          <<"\nnv="<<simulation.model()->nv<<"\nnu="<<simulation.model()->nu<<'\n';
    }
    const int control_stride=std::max(1,static_cast<int>(std::lround(config.control_dt/config.physics_dt)));
    const int mpc_stride=std::max(1,static_cast<int>(std::lround(config.mpc_dt/config.control_dt)));
    const double duration=options.duration>=0?options.duration:(options.headless?(config.duration>0?config.duration:10.0):0.0);
    int physics_tick=0,control_tick=0,last_print=-1;
    int reset_count=0;
    auto initialize_controller=[&]() {
      bus=pi12::DataBus{}; bus.control_dt=config.control_dt; bus.q_des=config.nominal_q;
      // Headless command-line runs retain their requested command.  An
      // interactive reset intentionally comes back stopped.
      if(options.headless) { bus.vx_target=options.vx;bus.vy_target=options.vy;bus.wz_target=options.yaw_rate; }
      estimator=std::make_unique<pi12::StateEstimator>(config.estimator_alpha);
      gait=std::make_unique<pi12::GaitScheduler>(config);
      feet=std::make_unique<pi12::FootPlacement>(config);
      mpc=std::make_unique<pi12::MPC>(config);
      wbc=std::make_unique<pi12::WBCQP>(config,simulation);
      pvt=std::make_unique<pi12::PVTController>(options.joint_config);
      simulation.read(bus); estimator->update(bus);
      bus.base_position_des=bus.base_position;bus.com_position_des=bus.com_position;bus.base_rpy_des=bus.base_rpy;
      physics_tick=0;control_tick=0;last_print=-1;
    };
    initialize_controller();

    auto control_loop=[&](pi12::OfficialViewer* viewer) {
      if(viewer) viewer->load(simulation.model(),simulation.data(),model_path.string());
      auto next_step=std::chrono::steady_clock::now();
      while((!viewer || viewer->running()) && (duration<=0.0 || simulation.data()->time<duration)) {
        if(options.reset_at>=0.0 && reset_count==0 && simulation.data()->time>=options.reset_at) {
          simulation.reset(); initialize_controller(); ++reset_count;
          if(viewer) viewer->sync();
          std::cout<<"Scheduled reset complete\n";
          next_step=std::chrono::steady_clock::now();
          continue;
        }
        if(viewer) {
          if(viewer->consumePauseToggle()) viewer->togglePause();
          if(viewer->consumeKeyboardReset()) {
            simulation.reset(); initialize_controller(); ++reset_count; viewer->sync();
            std::cout<<"Reset complete: robot returned to nominal standing pose\n";
            next_step=std::chrono::steady_clock::now();
            continue;
          }
          if(viewer->paused()) {
            const double before=simulation.data()->time; viewer->sync();
            if(simulation.data()->time+1e-9<before) { simulation.reset(); initialize_controller(); ++reset_count; viewer->sync(); }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            next_step=std::chrono::steady_clock::now();
            continue;
          }
        }
      simulation.step(); ++physics_tick;
      if(physics_tick%control_stride==0) {
        simulation.read(bus); estimator->update(bus);
        if(std::abs(bus.base_rpy.x())>0.60 || std::abs(bus.base_rpy.y())>0.45 || bus.base_position.z()<0.20) bus.safety_stop=true;
        if(viewer) viewer->updateKeyboard(bus);
        if(bus.safety_stop) bus.vx_target=bus.vy_target=bus.wz_target=0.0;
        const double command_alpha=config.control_dt/(config.command_filter_time+config.control_dt);
        bus.vx_des+=command_alpha*(bus.vx_target-bus.vx_des); bus.vy_des+=command_alpha*(bus.vy_target-bus.vy_des); bus.wz_des+=command_alpha*(bus.wz_target-bus.wz_des);
        bus.walk=!bus.safety_stop && std::abs(bus.vx_des)+std::abs(bus.vy_des)+std::abs(bus.wz_des)>0.003;
        const double yaw=bus.base_rpy.z();
        if(bus.walk) {
          bus.base_position_des.x()+=config.control_dt*(std::cos(yaw)*bus.vx_des-std::sin(yaw)*bus.vy_des);
          bus.base_position_des.y()+=config.control_dt*(std::sin(yaw)*bus.vx_des+std::cos(yaw)*bus.vy_des);
          bus.com_position_des.x()+=config.control_dt*(std::cos(yaw)*bus.vx_des-std::sin(yaw)*bus.vy_des);
          bus.com_position_des.y()+=config.control_dt*(std::sin(yaw)*bus.vx_des+std::cos(yaw)*bus.vy_des);
          bus.base_position_des.x()=std::clamp(bus.base_position_des.x(),bus.base_position.x()-config.max_position_lead,bus.base_position.x()+config.max_position_lead);
          bus.base_position_des.y()=std::clamp(bus.base_position_des.y(),bus.base_position.y()-config.max_position_lead,bus.base_position.y()+config.max_position_lead);
          bus.com_position_des.x()=std::clamp(bus.com_position_des.x(),bus.com_position.x()-config.max_position_lead,bus.com_position.x()+config.max_position_lead);
          bus.com_position_des.y()=std::clamp(bus.com_position_des.y(),bus.com_position.y()-config.max_position_lead,bus.com_position.y()+config.max_position_lead);
          bus.base_rpy_des.z()+=config.control_dt*bus.wz_des;
        } else {
          // Do not fight millimetre-scale contact settling forever. Re-anchor
          // the horizontal hold point slowly while keeping height/attitude fixed.
          const double anchor_blend=config.control_dt/(0.5+config.control_dt);
          bus.base_position_des.x()+=anchor_blend*(bus.base_position.x()-bus.base_position_des.x());
          bus.base_position_des.y()+=anchor_blend*(bus.base_position.y()-bus.base_position_des.y());
          bus.com_position_des.x()+=anchor_blend*(bus.com_position.x()-bus.com_position_des.x());
          bus.com_position_des.y()+=anchor_blend*(bus.com_position.y()-bus.com_position_des.y());
        }
        gait->update(bus); feet->update(bus);
        if(control_tick%mpc_stride==0) {
          const auto begin=std::chrono::steady_clock::now(); mpc->solve(bus,gait->contactPlan(config.horizon,config.mpc_dt));
          bus.mpc_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        }
        const auto begin=std::chrono::steady_clock::now(); wbc->solve(bus);
        bus.wbc_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        pvt->compute(bus); simulation.writeTorque(bus.tau_command); logger.write(bus); ++control_tick;
        const int second=static_cast<int>(bus.time);
        if(second!=last_print) { last_print=second; std::cout<<"t="<<bus.time<<" pos="<<bus.base_position.transpose()<<" rpy="<<bus.base_rpy.transpose()<<" omega="<<bus.base_omega.transpose()<<" mpc_ang="<<bus.mpc_angular_acc.transpose()<<" cmd="<<bus.vx_des<<","<<bus.vy_des<<","<<bus.wz_des<<" mpc="<<bus.mpc_ok<<" wbc="<<bus.wbc_ok<<'\n'; }
      }
        if(viewer && physics_tick%16==0) {
          const double before=simulation.data()->time;
          viewer->sync();
          // The official Simulation -> Reset menu resets mjData.  Rebuild all
          // stateful control modules as well, otherwise stale gait/PVT state
          // would kick the freshly reset robot.
          if(simulation.data()->time+1e-9<before) {
            simulation.reset(); initialize_controller(); ++reset_count; viewer->sync();
            std::cout<<"Reset complete: robot and controller state cleared\n";
          }
        }
        if(viewer) {
          next_step+=std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(config.physics_dt));
          std::this_thread::sleep_until(next_step);
          if(std::chrono::steady_clock::now()-next_step>std::chrono::milliseconds(100)) next_step=std::chrono::steady_clock::now();
        }
      }
      simulation.writeTorque(pi12::JointVector::Zero());
      if(viewer) viewer->requestExit();
    };

    if(options.headless) {
      control_loop(nullptr);
    } else {
      pi12::OfficialViewer viewer;
      std::exception_ptr worker_error;
      std::thread worker([&](){try { control_loop(&viewer); } catch(...) { worker_error=std::current_exception(); viewer.requestExit(); }});
      viewer.renderLoop();
      viewer.requestExit(); worker.join();
      if(worker_error) std::rethrow_exception(worker_error);
    }
    simulation.writeTorque(pi12::JointVector::Zero());
    {
      std::ofstream summary(output_path/"run_summary.json");
      summary<<"{\n  \"duration_s\": "<<bus.time<<",\n  \"completed_steps\": "<<bus.completed_steps
             <<",\n  \"final_base_position\": ["<<bus.base_position.x()<<", "<<bus.base_position.y()<<", "<<bus.base_position.z()<<"]"
             <<",\n  \"final_rpy\": ["<<bus.base_rpy.x()<<", "<<bus.base_rpy.y()<<", "<<bus.base_rpy.z()<<"]"
             <<",\n  \"safety_stop\": "<<(bus.safety_stop?"true":"false")
             <<",\n  \"reset_count\": "<<reset_count<<"\n}\n";
    }
    std::cout<<"Results written to "<<output_path<<"\n"
             <<"  joint_states.csv, wbc_torques.csv, mpc_targets.csv, diagnostics.csv\n"
             <<"  run_info.txt, run_summary.json\n";
    return 0;
  } catch(const std::exception& error) { std::cerr<<"fatal: "<<error.what()<<'\n'; return 1; }
}
