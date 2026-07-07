#pragma once

#include "databus/DataBus.h"
#include <memory>
#include <string>

struct mjModel_;
struct mjData_;
using mjModel = mjModel_;
using mjData = mjData_;

namespace pi12 {

// Embeds MuJoCo's official Simulate application in passive mode.  Physics and
// control remain owned by this project while the stock menus inspect and edit
// the synchronized model/data copy.
class OfficialViewer {
 public:
  OfficialViewer();
  ~OfficialViewer();
  OfficialViewer(const OfficialViewer&) = delete;
  OfficialViewer& operator=(const OfficialViewer&) = delete;

  void load(mjModel* model, mjData* data, const std::string& displayed_filename);
  void renderLoop();
  void sync();
  void updateKeyboard(DataBus& bus);
  bool running() const;
  bool paused() const;
  void requestExit();
  bool consumeKeyboardReset();
  bool consumePauseToggle();
  void togglePause();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace pi12
