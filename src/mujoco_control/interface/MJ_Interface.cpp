#include "interface/MJ_Interface.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace pi12 {
namespace {

Eigen::Vector3d rotationToRpy(const Eigen::Matrix3d& rotation) {
  return Eigen::Vector3d(std::atan2(rotation(2,1), rotation(2,2)),
                         std::atan2(-rotation(2,0), std::hypot(rotation(2,1), rotation(2,2))),
                         std::atan2(rotation(1,0), rotation(0,0)));
}

int namedId(const mjModel* model, mjtObj type, const std::string& name) {
  const int id = mj_name2id(model, type, name.c_str());
  if (id < 0) throw std::runtime_error("MuJoCo object not found: " + name);
  return id;
}

}  // namespace

MJInterface::MJInterface(const std::string& model_path, const ControlConfig& config, bool headless)
    : headless_(headless) {
  char error[1024]{};
  model_ = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
  if (!model_) throw std::runtime_error(std::string("mj_loadXML failed: ") + error);
  data_ = mj_makeData(model_);
  if (!data_) throw std::runtime_error("mj_makeData failed");
  model_->opt.timestep = config.physics_dt;
  base_body_id_ = namedId(model_, mjOBJ_BODY, "base_link");
  ground_geom_id_ = namedId(model_, mjOBJ_GEOM, "ground");
  foot_site_ids_ = {namedId(model_, mjOBJ_SITE, "r_sole"), namedId(model_, mjOBJ_SITE, "l_sole")};
  foot_geom_ids_ = {namedId(model_, mjOBJ_GEOM, "r_foot_collision"), namedId(model_, mjOBJ_GEOM, "l_foot_collision")};
  for (int i = 0; i < kJointCount; ++i) {
    joint_ids_[i] = namedId(model_, mjOBJ_JOINT, DataBus::joint_names[i]);
    actuator_ids_[i] = namedId(model_, mjOBJ_ACTUATOR, DataBus::joint_names[i]);
    qpos_indices_[i] = model_->jnt_qposadr[joint_ids_[i]];
    dof_indices_[i] = model_->jnt_dofadr[joint_ids_[i]];
    data_->qpos[qpos_indices_[i]] = config.nominal_q[i];
  }
  // The MJCF root uses three slide joints followed by a ball joint.
  data_->qpos[2] = config.spawn_height - model_->body_pos[3 * base_body_id_ + 2];
  reset_qpos_.assign(data_->qpos,data_->qpos+model_->nq);
  mj_forward(model_, data_);

  if (!headless_) {
    if (!glfwInit()) throw std::runtime_error("GLFW initialization failed");
    window_ = glfwCreateWindow(1280, 800, "PI12 MPC + WBC", nullptr, nullptr);
    if (!window_) throw std::runtime_error("GLFW window creation failed");
    glfwMakeContextCurrent(window_); glfwSwapInterval(1);
    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, keyCallback);
    glfwSetMouseButtonCallback(window_, mouseButtonCallback);
    glfwSetCursorPosCallback(window_, cursorCallback);
    glfwSetScrollCallback(window_, scrollCallback);
    mjv_defaultCamera(&camera_); mjv_defaultOption(&option_); mjv_defaultScene(&scene_); mjr_defaultContext(&context_);
    mjv_makeScene(model_, &scene_, 2000); mjr_makeContext(model_, &context_, mjFONTSCALE_150);
    camera_.type = mjCAMERA_FREE; camera_.lookat[2] = 0.25; camera_.distance = 1.4; camera_.azimuth = 135; camera_.elevation = -18;
  }
}

MJInterface::~MJInterface() {
  if (window_) { mjr_freeContext(&context_); mjv_freeScene(&scene_); glfwDestroyWindow(window_); glfwTerminate(); }
  if (data_) mj_deleteData(data_);
  if (model_) mj_deleteModel(model_);
}

void MJInterface::siteJacobian(int foot, Eigen::MatrixXd& jacobian) const {
  jacobian.setZero(6, model_->nv);
  std::vector<mjtNum> jacp(3 * model_->nv), jacr(3 * model_->nv);
  mj_jacSite(model_, data_, jacp.data(), jacr.data(), foot_site_ids_.at(foot));
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < model_->nv; ++col) {
      jacobian(row, col) = jacp[row * model_->nv + col];
      jacobian(row + 3, col) = jacr[row * model_->nv + col];
    }
}

void MJInterface::read(DataBus& bus) {
  bus.time = data_->time;
  bus.base_position = Eigen::Map<const Eigen::Vector3d>(&data_->xpos[3 * base_body_id_]);
  const mjtNum* quat = &data_->xquat[4 * base_body_id_];
  bus.base_quaternion = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
  bus.base_rpy = rotationToRpy(bus.base_quaternion.toRotationMatrix());
  mjtNum velocity[6]{};
  mj_objectVelocity(model_, data_, mjOBJ_BODY, base_body_id_, velocity, 0);
  bus.base_omega = Eigen::Vector3d(velocity[0], velocity[1], velocity[2]);
  bus.base_velocity = Eigen::Vector3d(velocity[3], velocity[4], velocity[5]);
  mj_subtreeVel(model_,data_);
  bus.com_position=Eigen::Map<const Eigen::Vector3d>(&data_->subtree_com[3*base_body_id_]);
  bus.com_velocity=Eigen::Map<const Eigen::Vector3d>(&data_->subtree_linvel[3*base_body_id_]);
  for (int i = 0; i < kJointCount; ++i) {
    bus.q[i] = data_->qpos[qpos_indices_[i]];
    bus.dq[i] = data_->qvel[dof_indices_[i]];
  }
  for (int foot = 0; foot < kFootCount; ++foot) {
    bus.foot_position[foot] = Eigen::Map<const Eigen::Vector3d>(&data_->site_xpos[3 * foot_site_ids_[foot]]);
    using RowMajor3 = Eigen::Matrix<double,3,3,Eigen::RowMajor>;
    bus.foot_rotation[foot] = Eigen::Map<const RowMajor3>(&data_->site_xmat[9 * foot_site_ids_[foot]]);
    Eigen::MatrixXd jacobian; siteJacobian(foot, jacobian);
    bus.foot_velocity[foot] = jacobian.topRows(3) * Eigen::Map<const Eigen::VectorXd>(data_->qvel, model_->nv);
  }
  bus.normal_force.setZero(); bus.measured_wrenches.setZero();
  for (int index = 0; index < data_->ncon; ++index) {
    const mjContact& contact = data_->contact[index];
    for (int foot = 0; foot < kFootCount; ++foot) {
      const bool pair = (contact.geom[0] == foot_geom_ids_[foot] && contact.geom[1] == ground_geom_id_) ||
                        (contact.geom[1] == foot_geom_ids_[foot] && contact.geom[0] == ground_geom_id_);
      if (pair) {
        mjtNum local_values[6]{}; mj_contactForce(model_, data_, index, local_values);
        using RowMajor3 = Eigen::Matrix<double,3,3,Eigen::RowMajor>;
        const Eigen::Map<const RowMajor3> frame(contact.frame);
        Eigen::Vector3d force=frame.transpose()*Eigen::Vector3d(local_values[0],local_values[1],local_values[2]);
        Eigen::Vector3d torque=frame.transpose()*Eigen::Vector3d(local_values[3],local_values[4],local_values[5]);
        if(force.z()<0) { force=-force; torque=-torque; }
        const Eigen::Vector3d point(contact.pos[0],contact.pos[1],contact.pos[2]);
        bus.measured_wrenches.row(foot).head<3>()+=force.transpose();
        bus.measured_wrenches.row(foot).tail<3>()+=(torque+(point-bus.foot_position[foot]).cross(force)).transpose();
        bus.normal_force[foot]+=std::max(0.0,force.z());
      }
    }
  }
}

void MJInterface::writeTorque(const JointVector& torque) {
  for (int i = 0; i < kJointCount; ++i) data_->ctrl[actuator_ids_[i]] = torque[i];
}

void MJInterface::step() { if (!paused_) mj_step(model_, data_); }

void MJInterface::reset() {
  mj_resetData(model_,data_);
  std::copy(reset_qpos_.begin(),reset_qpos_.end(),data_->qpos);
  mj_forward(model_,data_);
}

bool MJInterface::running() const { return headless_ || (window_ && !glfwWindowShouldClose(window_)); }

void MJInterface::updateKeyboard(DataBus& bus) {
  if (!window_) return;
  const bool forward = glfwGetKey(window_, GLFW_KEY_W) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_UP) == GLFW_PRESS;
  const bool backward = glfwGetKey(window_, GLFW_KEY_S) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_DOWN) == GLFW_PRESS;
  const bool left = glfwGetKey(window_, GLFW_KEY_A) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_LEFT) == GLFW_PRESS;
  const bool right = glfwGetKey(window_, GLFW_KEY_D) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_RIGHT) == GLFW_PRESS;
  const bool lateral_left = glfwGetKey(window_, GLFW_KEY_Q) == GLFW_PRESS;
  const bool lateral_right = glfwGetKey(window_, GLFW_KEY_E) == GLFW_PRESS;
  bus.vx_target = forward ? 0.04 : (backward ? -0.03 : 0.0);
  bus.vy_target = lateral_left ? 0.010 : (lateral_right ? -0.010 : 0.0);
  bus.wz_target = left ? 0.12 : (right ? -0.12 : 0.0);
  if (glfwGetKey(window_, GLFW_KEY_SPACE) == GLFW_PRESS) bus.vx_target = bus.vy_target = bus.wz_target = 0.0;
  if (glfwGetKey(window_, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(window_, GLFW_TRUE);
}

void MJInterface::render() {
  if (!window_) return;
  mjrRect viewport{0, 0, 0, 0}; glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
  mjv_updateScene(model_, data_, &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
  mjr_render(viewport, &scene_, &context_);
  char status[128];
  std::snprintf(status, sizeof(status), "time %.2f s  %s", data_->time, paused_ ? "PAUSED" : "RUNNING");
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
              "PI12 MPC + WBC\nW/S: forward/back   A/D: turn   Q/E: lateral\nSpace: stop   P: pause   F: recenter   Esc: exit\nMouse: rotate/pan   Wheel: zoom",
              status, &context_);
  glfwSwapBuffers(window_); glfwPollEvents();
}

void MJInterface::keyCallback(GLFWwindow* window, int key, int, int action, int) {
  auto* self = static_cast<MJInterface*>(glfwGetWindowUserPointer(window));
  if (!self || action != GLFW_PRESS) return;
  if (key == GLFW_KEY_P) self->paused_ = !self->paused_;
  if (key == GLFW_KEY_F) {
    self->camera_.lookat[0] = self->data_->xpos[3 * self->base_body_id_];
    self->camera_.lookat[1] = self->data_->xpos[3 * self->base_body_id_ + 1];
    self->camera_.lookat[2] = self->data_->xpos[3 * self->base_body_id_ + 2];
  }
  if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(window, GLFW_TRUE);
}

void MJInterface::mouseButtonCallback(GLFWwindow* window, int, int, int) {
  auto* self = static_cast<MJInterface*>(glfwGetWindowUserPointer(window));
  if (!self) return;
  self->left_button_ = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  self->middle_button_ = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
  self->right_button_ = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
  glfwGetCursorPos(window, &self->last_mouse_x_, &self->last_mouse_y_);
}

void MJInterface::cursorCallback(GLFWwindow* window, double xpos, double ypos) {
  auto* self = static_cast<MJInterface*>(glfwGetWindowUserPointer(window));
  if (!self || (!self->left_button_ && !self->middle_button_ && !self->right_button_)) return;
  int width = 1, height = 1;
  glfwGetWindowSize(window, &width, &height);
  const double dx = (xpos - self->last_mouse_x_) / std::max(1, height);
  const double dy = (ypos - self->last_mouse_y_) / std::max(1, height);
  self->last_mouse_x_ = xpos; self->last_mouse_y_ = ypos;
  const bool shift = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                     glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
  mjtMouse action = mjMOUSE_ZOOM;
  if (self->right_button_) action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  else if (self->left_button_) action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  mjv_moveCamera(self->model_, action, dx, dy, &self->scene_, &self->camera_);
}

void MJInterface::scrollCallback(GLFWwindow* window, double, double yoffset) {
  auto* self = static_cast<MJInterface*>(glfwGetWindowUserPointer(window));
  if (self) mjv_moveCamera(self->model_, mjMOUSE_ZOOM, 0.0, -0.05 * yoffset,
                           &self->scene_, &self->camera_);
}

}  // namespace pi12
