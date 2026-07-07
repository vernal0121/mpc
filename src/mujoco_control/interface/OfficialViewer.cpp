#include "interface/OfficialViewer.h"

#include <GLFW/glfw3.h>
#include <array>
#include <atomic>
#include <memory>
#include <mujoco/mujoco.h>
#include "glfw_adapter.h"
#include "simulate.h"

namespace pi12 {
namespace {

class ControlGlfwAdapter final : public mujoco::GlfwAdapter {
 public:
  bool pressed(int key) const {
    return key >= 0 && key < static_cast<int>(keys_.size()) && keys_[key].load();
  }
  bool consumeReset() { return reset_requested_.exchange(false); }
  bool consumePause() { return pause_requested_.exchange(false); }

 protected:
  void OnKey(int key, int scancode, int action) override {
    if (key >= 0 && key < static_cast<int>(keys_.size())) {
      keys_[key].store(action != GLFW_RELEASE);
    }
    const bool control_key = key == GLFW_KEY_W || key == GLFW_KEY_A || key == GLFW_KEY_S ||
                             key == GLFW_KEY_D || key == GLFW_KEY_Q || key == GLFW_KEY_E ||
                             key == GLFW_KEY_UP || key == GLFW_KEY_DOWN ||
                             key == GLFW_KEY_LEFT || key == GLFW_KEY_RIGHT ||
                             key == GLFW_KEY_SPACE || key == GLFW_KEY_R || key == GLFW_KEY_P;
    if (key == GLFW_KEY_R && action == GLFW_PRESS) reset_requested_.store(true);
    if (key == GLFW_KEY_P && action == GLFW_PRESS) pause_requested_.store(true);
    if (!control_key) mujoco::GlfwAdapter::OnKey(key, scancode, action);
  }

 private:
  std::array<std::atomic_bool, GLFW_KEY_LAST + 1> keys_{};
  std::atomic_bool reset_requested_{false};
  std::atomic_bool pause_requested_{false};
};

}  // namespace

struct OfficialViewer::Impl {
  mjvCamera camera{};
  mjvOption option{};
  mjvPerturb perturb{};
  ControlGlfwAdapter* keyboard{nullptr};
  std::unique_ptr<mujoco::Simulate> simulate;

  Impl() {
    mjv_defaultCamera(&camera); mjv_defaultOption(&option); mjv_defaultPerturb(&perturb);
    auto adapter=std::make_unique<ControlGlfwAdapter>();
    keyboard=adapter.get();
    simulate=std::make_unique<mujoco::Simulate>(std::move(adapter),&camera,&option,&perturb,true);
  }
};

OfficialViewer::OfficialViewer() : impl_(std::make_unique<Impl>()) {}
OfficialViewer::~OfficialViewer() = default;

void OfficialViewer::load(mjModel* model,mjData* data,const std::string& filename) {
  impl_->simulate->Load(model,data,filename.c_str());
}
void OfficialViewer::renderLoop() { impl_->simulate->RenderLoop(); }
void OfficialViewer::sync() { impl_->simulate->Sync(); }
bool OfficialViewer::running() const { return !impl_->simulate->exitrequest.load(); }
bool OfficialViewer::paused() const {
  mujoco::MutexLock lock(impl_->simulate->mtx);
  return impl_->simulate->run == 0;
}
void OfficialViewer::requestExit() { impl_->simulate->exitrequest.store(1); }
bool OfficialViewer::consumeKeyboardReset() { return impl_->keyboard->consumeReset(); }
bool OfficialViewer::consumePauseToggle() { return impl_->keyboard->consumePause(); }
void OfficialViewer::togglePause() {
  mujoco::MutexLock lock(impl_->simulate->mtx);
  impl_->simulate->run = !impl_->simulate->run;
}

void OfficialViewer::updateKeyboard(DataBus& bus) {
  auto down=[this](int key){return impl_->keyboard->pressed(key);};
  const bool forward=down(GLFW_KEY_W)||down(GLFW_KEY_UP), backward=down(GLFW_KEY_S)||down(GLFW_KEY_DOWN);
  const bool left=down(GLFW_KEY_A)||down(GLFW_KEY_LEFT), right=down(GLFW_KEY_D)||down(GLFW_KEY_RIGHT);
  bus.vx_target=forward?0.04:(backward?-0.03:0.0);
  bus.vy_target=down(GLFW_KEY_Q)?0.010:(down(GLFW_KEY_E)?-0.010:0.0);
  bus.wz_target=left?0.12:(right?-0.12:0.0);
  if(down(GLFW_KEY_SPACE)) bus.vx_target=bus.vy_target=bus.wz_target=0.0;
}

}  // namespace pi12
