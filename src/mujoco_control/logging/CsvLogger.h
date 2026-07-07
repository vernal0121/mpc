#pragma once
#include "Config.h"
#include "databus/DataBus.h"
#include <fstream>
#include <string>

namespace pi12 {

class CsvLogger {
 public:
  CsvLogger(const std::string& directory, const ControlConfig& config);
  void write(const DataBus& bus);
 private:
  ControlConfig config_;
  std::ofstream joints_, torques_, diagnostics_, targets_;
};

}  // namespace pi12

