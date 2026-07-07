#pragma once

#include "Config.h"
#include "databus/DataBus.h"
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace pi12 {

class MJInterface {
 public:
  MJInterface(const std::string& model_path, const ControlConfig& config, bool headless);
  ~MJInterface();
  MJInterface(const MJInterface&) = delete;
  MJInterface& operator=(const MJInterface&) = delete;

  void read(DataBus& bus);
  void writeTorque(const JointVector& torque);
  void step();
  void reset();
  void render();
  void updateKeyboard(DataBus& bus);
  bool running() const;
  bool paused() const { return paused_; }

  mjModel* model() const { return model_; }
  mjData* data() const { return data_; }
  const std::array<int, kJointCount>& dofIndices() const { return dof_indices_; }
  void siteJacobian(int foot, Eigen::MatrixXd& jacobian) const;

 private:
  mjModel* model_{nullptr};
  mjData* data_{nullptr};
  bool headless_{true};
  GLFWwindow* window_{nullptr};
  mjvCamera camera_{};
  mjvOption option_{};
  mjvScene scene_{};
  mjrContext context_{};
  int base_body_id_{-1}, ground_geom_id_{-1};
  std::array<int, kJointCount> joint_ids_{}, qpos_indices_{}, dof_indices_{}, actuator_ids_{};
  std::array<int, kFootCount> foot_site_ids_{}, foot_geom_ids_{};
  std::vector<mjtNum> reset_qpos_;
  bool paused_{false};
  bool left_button_{false}, middle_button_{false}, right_button_{false};
  double last_mouse_x_{0.0}, last_mouse_y_{0.0};

  static void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods);
  static void mouseButtonCallback(GLFWwindow* window, int button, int action, int mods);
  static void cursorCallback(GLFWwindow* window, double xpos, double ypos);
  static void scrollCallback(GLFWwindow* window, double xoffset, double yoffset);
};

}  // namespace pi12
