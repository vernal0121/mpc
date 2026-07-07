cmake_minimum_required(VERSION 3.16)
project(pi12_mpc_wbc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(PNG REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLFW3 REQUIRED glfw3)

set(MUJOCO_ROOT "$ENV{MUJOCO_ROOT}" CACHE PATH "MuJoCo installation root")
if(NOT MUJOCO_ROOT)
  set(MUJOCO_ROOT "$ENV{HOME}/.mujoco/mujoco-3.3.6")
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.3.3.6 HINTS "${MUJOCO_ROOT}/lib" REQUIRED)
set(MUJOCO_SIMULATE_DIR "${MUJOCO_ROOT}/simulate")
if(NOT EXISTS "${MUJOCO_SIMULATE_DIR}/simulate.cc")
  message(FATAL_ERROR "MuJoCo official Simulate sources not found: ${MUJOCO_SIMULATE_DIR}")
endif()

add_library(mujoco_simulate_ui
  "${MUJOCO_SIMULATE_DIR}/simulate.cc"
  "${MUJOCO_SIMULATE_DIR}/platform_ui_adapter.cc"
  "${MUJOCO_SIMULATE_DIR}/glfw_adapter.cc"
  "${MUJOCO_SIMULATE_DIR}/glfw_dispatch.cc"
  src/mujoco_control/third_party/lodepng.cpp
)
target_include_directories(mujoco_simulate_ui SYSTEM PUBLIC
  "${MUJOCO_SIMULATE_DIR}"
  "${MUJOCO_INCLUDE_DIR}"
  src/mujoco_control/third_party
  ${GLFW3_INCLUDE_DIRS}
)
target_link_libraries(mujoco_simulate_ui PUBLIC
  "${MUJOCO_LIBRARY}" ${GLFW3_LIBRARIES} PNG::PNG dl pthread
)

set(CONTROL_SOURCES
  src/mujoco_control/databus/DataBus.cpp
  src/mujoco_control/interface/MJ_Interface.cpp
  src/mujoco_control/interface/OfficialViewer.cpp
  src/mujoco_control/estimation/StateEstimator.cpp
  src/mujoco_control/mpc/GaitScheduler.cpp
  src/mujoco_control/mpc/MPC.cpp
  src/mujoco_control/planning/FootPlacement.cpp
  src/mujoco_control/wbc/WBC_QP.cpp
  src/mujoco_control/controller/PVT_Controller.cpp
  src/mujoco_control/logging/CsvLogger.cpp
)

add_library(pi12_control_core ${CONTROL_SOURCES})
target_include_directories(pi12_control_core PUBLIC
  src/mujoco_control
  "${MUJOCO_INCLUDE_DIR}"
  ${GLFW3_INCLUDE_DIRS}
)
target_link_libraries(pi12_control_core PUBLIC
  Eigen3::Eigen yaml-cpp "${MUJOCO_LIBRARY}" ${GLFW3_LIBRARIES} mujoco_simulate_ui dl pthread
)
target_compile_options(pi12_control_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(walk_mpc_wbc src/mujoco_control/main.cpp)
target_link_libraries(walk_mpc_wbc PRIVATE pi12_control_core)

include(CTest)
if(BUILD_TESTING)
  add_executable(control_unit_tests test_cpp/control_unit_tests.cpp)
  target_link_libraries(control_unit_tests PRIVATE pi12_control_core)
  add_test(NAME control_unit_tests COMMAND control_unit_tests)
  set_tests_properties(control_unit_tests PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
endif()
