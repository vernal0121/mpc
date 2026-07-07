# PI12 MPC + WBC：MuJoCo / ROS 2 Humble

这是面向 PI12 12 自由度双足机器人的 MPC + WBC 控制工程。主控制程序采用 C++17 和 MuJoCo，结构参考 OpenLoong-Dyn-Control 的 DataBus、步态规划、MPC、WBC、PVT 和仿真接口分层，但所有关节映射、模型参数和控制维度均针对本仓库中的 PI12 模型重新实现。

工程保留 ROS 2 Humble/Gazebo 包用于模型展示和交叉验证。

## 当前验证状态

本机环境：Ubuntu 22.04、g++ 11.4、MuJoCo 3.3.6。

| 场景 | 时长 | 结果 |
|---|---:|---|
| MuJoCo 零速站立 | 10 s | PASS |
| MuJoCo `vx=0.04 m/s` 前进行走 | 10 s | PASS |
| MuJoCo `vy=±0.01 m/s` 左右平移 | 各 20 s | PASS |
| 倒地/运行中 Reset 状态重建 | PASS |
| C++ 单元测试 | 1 组 | PASS |
| Python/ROS 数值测试 | 6 项 | PASS |

前进行走测试的典型指标：10 秒前进约 0.26 m，ZMP 支撑区比例约 99.5%，CoM RMS 误差约 4.0 cm，最大 pitch 约 0.28 rad，MPC/WBC 求解成功率 100%。当前步态仍偏保守，适合作为继续调参和算法迭代的基线，不代表已经达到实机部署要求。

## 控制架构

```text
MuJoCo sensors/contact
        ↓
MJInterface → DataBus
        ↓
StateEstimator（仿真真值速度低通；保留硬件 EKF 边界）
        ↓
GaitScheduler → FootPlacement
        ↓
SRBD MPC @ 50 Hz
        ↓  双脚期望 wrench / 躯干加速度
Weighted WBC QP @ 250 Hz
        ↓  qdd / 关节前馈力矩
PVT Controller
        ↓
MuJoCo motor torque @ 1 kHz physics
```

模块间只通过 `DataBus` 交换状态和目标，遵循 OpenLoong 的 read-compute-write 思路。参考项目为 [OpenLoong-Dyn-Control](https://github.com/loongOpen/OpenLoong-Dyn-Control)，其公开说明也采用 MPC、WBC、DataBus 和 MuJoCo 的模块化控制框架。

## 目录结构

```text
.
├── CMakeLists.txt
├── config/
│   ├── mpc_config.yaml
│   └── joint_ctrl_config.json
├── scripts/
│   └── urdf2mujoco.py
├── src/
│   ├── mujoco_control/
│   │   ├── main.cpp
│   │   ├── Config.h
│   │   ├── databus/
│   │   ├── interface/
│   │   ├── estimation/
│   │   ├── mpc/
│   │   ├── planning/
│   │   ├── wbc/
│   │   ├── controller/
│   │   └── logging/
│   ├── pi_12dof_release_v1/     # URDF、MJCF、STL、Gazebo描述包
│   └── pi12_biped_control/      # ROS 2/Gazebo Python交叉验证包
└── test_cpp/
```

## 环境依赖

系统建议：Ubuntu 22.04、ROS 2 Humble、g++ 11 或更高版本。

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config libeigen3-dev \
  libyaml-cpp-dev libglfw3-dev libgl1-mesa-dev libpng-dev
```

安装 MuJoCo 3.3.x，并设置路径：

```bash
export MUJOCO_ROOT=$HOME/.mujoco/mujoco-3.3.6
export LD_LIBRARY_PATH=$MUJOCO_ROOT/lib:$LD_LIBRARY_PATH
```

若 MuJoCo 位于该默认目录，CMake 会自动发现它。

Python 环境只用于 ROS/Gazebo、模型工具和结果绘图：

```bash
source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## 编译

```bash
cmake -S . -B build_mujoco -DCMAKE_BUILD_TYPE=Release
cmake --build build_mujoco -j$(nproc)
```

运行 C++ 测试：

```bash
ctest --test-dir build_mujoco --output-on-failure
```

运行完整 Python 测试：

```bash
source .venv/bin/activate
python -m pytest -q
```

## MuJoCo 键盘控制

从仓库根目录运行：

```bash
./build_mujoco/walk_mpc_wbc
```

键盘映射：

| 按键 | 动作 |
|---|---|
| `W` / `↑` | 前进 |
| `S` / `↓` | 后退 |
| `A` / `←` | 左转 |
| `D` / `→` | 右转 |
| `Q` | 向左平移 |
| `E` | 向右平移 |
| `Space` | 停止 |
| `P` | 暂停/继续仿真 |
| `R` | 重置机器人和整个控制器状态 |
| `Esc` | 退出 |

窗口直接嵌入 MuJoCo 3.3.6 官方 `Simulate` 应用源代码，不再是简化 GLFW 查看器。左右菜单完整保留 Simulation、Physics、Rendering、Visualization、Watch、Joint、Control、Profiler 和 Sensor 等功能。菜单中的 `Simulation -> Reset` 与 `R` 等价：恢复名义站姿，同时重建步态调度器、MPC、WBC、状态估计器和 PVT 的历史状态。鼠标相机、物体选择、外力扰动、全屏、截图等遵循官方 Simulate 操作。

按键采用“按住生效、松开后平滑回零”的安全方式，速度命令经过 0.15 s 一阶滤波。默认前进速度为 `0.04 m/s`、后退速度为 `0.03 m/s`、横移速度为 `0.01 m/s`、转向速度为 `0.12 rad/s`。横移会先迈运动方向的外侧脚，足端 Y 参考进入髋/踝滚转 IK，并强制保留最小步宽；横移步高自动降为普通步高的一半。

## 无窗口回归测试

零速站立：

```bash
./build_mujoco/walk_mpc_wbc \
  --headless --duration 10 \
  --output results/mujoco_stand
```

低速前进：

```bash
./build_mujoco/walk_mpc_wbc \
  --headless --duration 10 --vx 0.04 \
  --output results/mujoco_walk
```

还支持：

```text
--vy MPS
--yaw-rate RADPS
--reset-at SEC
--model PATH
--config PATH
--joint-config PATH
```

## 结果验证

默认输出目录为仓库根目录下的 `results/mujoco/`。也可用 `--output DIR` 指定；程序启动和退出时会打印其绝对路径。每次运行生成：

- `joint_states.csv`：12 个关节的实际位置和速度；
- `wbc_torques.csv`：最终发送给 MuJoCo 的 12 路关节力矩；
- `mpc_targets.csv`：基座位姿、速度和角速度参考；
- `diagnostics.csv`：CoM、ZMP、接触力、足端位置、姿态、求解耗时和安全状态；
- `run_info.txt`：本次模型、配置、输出绝对路径和各循环频率；
- `run_summary.json`：时长、步数、末端位姿、安全停机状态和 Reset 次数。

验证命令：

```bash
MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python \
  src/pi12_biped_control/scripts/validate_results.py \
  --input results/mujoco_walk \
  --urdf src/pi_12dof_release_v1/urdf/pi_12dof_release_v1.urdf
```

检查内容包括：

- MuJoCo 实际接触 wrench 计算的 ZMP；
- CoM/基座参考 RMS 误差；
- URDF 力矩上限；
- 摩擦金字塔；
- MPC/WBC 成功率；
- MPC/WBC P95 求解时间。

## 核心算法说明

### GaitScheduler

采用双支撑、右摆、双支撑、左摆四相状态机。接触判定包含迟滞，摆动脚必须先离地，并在摆动相达到 75% 后连续接触 20 ms，才能提前结束摆动，从而抑制接触噪声造成的快速相位抖动。关键参数：

```yaml
swing_time: 0.38
double_support_time: 0.12
contact_force_threshold: 8.0
touchdown_min_phase: 0.75
touchdown_debounce: 0.02
```

### FootPlacement

使用 Raibert 型速度反馈生成落脚点，并以五次多项式和高度曲线生成摆脚位置、速度和加速度。横向落脚点以躯干和初始名义步宽为绝对参考，不再逐步累加横向误差。WBC 另设足间距任务：前进和横移使用强约束，后退使用较软权重并降低步高，以保留踝关节俯仰恢复能力。结果验证要求两足中心的平面距离始终不小于 9 cm。当前默认前进步高为 2.5 cm。

### SRBD MPC

状态为：

```text
[base position, RPY, linear velocity, angular velocity]
```

控制量为左右脚 6D wrench，预测长度 10、步长 20 ms。实现先构造凝聚有限时域二次代价，再将解投影到每只脚局部坐标系中的摩擦、法向力和 CoP 约束。它是轻量实时近似，不是通用稀疏 QP 求解器。

### WBC QP

WBC 使用 MuJoCo 的质量矩阵、偏置项和脚底 Jacobian，构造关于广义加速度的加权二次目标：

1. 支撑脚无滑动；
2. 躯干位置、速度和姿态；
3. 摆脚轨迹；
4. 名义关节姿态。

MPC wrench 会先投影到满足浮基 6 维动力学等式的最近可行解，避免广义加速度与接触力互相矛盾导致基座点头。随后通过：

```text
tau = M(q) qdd + h(q,dq) - J_contactᵀ wrench_MPC
```

得到关节前馈力矩。当前是加权单层 QP 的闭式求解，不是严格零空间逐级 HQP。若 roll/pitch 或基座高度越过安全阈值，程序会停止速度命令并切换到阻尼保护。

### PVT

```text
tau_cmd = tau_ff + Kp(q_des-q) + Kd(dq_des-dq)
```

关节增益、最大力矩和最大力矩变化率来自 `config/joint_ctrl_config.json`。输出经过低通、`±21 Nm` 限幅和默认 `120 Nm/s` 斜率限制；WBC 失败时自动切换为阻尼回退。摆动腿参考在落地后以 0.12 s 时间尺度回到名义姿态，不再瞬间跳变。

### StateEstimator

MuJoCo 中使用仿真真值姿态，并对基座线速度和角速度低通。类接口特意与控制器解耦，未来接实机时应替换为 IMU、编码器和足端接触融合 EKF。当前代码没有把仿真真值滤波包装成“已经完成的实机 EKF”。

## 参数调整顺序

1. 保持 `vx=0`，先通过 10 秒站立验证；
2. 从 `vx=0.02` 开始，观察实际接触和摆脚；
3. 先调整 `step_height`、`swing_time` 和 Raibert 增益；
4. 再调整 MPC 的位置/速度权重；
5. 最后调整 WBC 和 PVT，避免多个层级同时大幅改动；
6. 每次修改后重新执行 CSV 验证。

`max_position_lead` 是参考轨迹限幅器，防止机器人速度跟踪不足时位置目标无限积累。

## URDF 转换

仓库中的 MJCF 已手工校准并作为测试基准。URDF 改动后可生成新的基础模型：

```bash
python -m pip install mujoco
python scripts/urdf2mujoco.py \
  --urdf src/pi_12dof_release_v1/urdf/pi_12dof_release_v1.urdf \
  --output /tmp/pi12_generated.xml
```

转换脚本会解析 package mesh、添加 12 个 motor、IMU 和脚底 site。生成结果仍应与已校准 MJCF 对比后再替换，不能无检查覆盖。

## ROS 2 / Gazebo

ROS 2 包仍可独立构建：

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
python -m colcon build --symlink-install
source install/setup.bash
ros2 launch pi_12dof_release_v1 gazebo.launch.py gui:=true
```

Gazebo Python 控制链用于交叉验证，不参与 C++ MuJoCo 可执行程序的构建。

## 已知限制

- 只有 12 个腿部自由度，没有手臂，因此不存在 OpenLoong 中的 HandTrack 和冗余上肢任务；
- 当前状态估计器不是实机 EKF；
- MPC 的接触约束采用投影近似；
- WBC 是加权 QP，不是严格 lexicographic HQP；
- 低速行走稳定但速度跟踪偏保守，侧向和转向仍需专项调参；
- 斜坡场景、外力恢复和 CI 尚未完成；
- 实机还需要硬实时线程、通信 watchdog、急停、温度/电流保护和传感器标定。

## License

本工程使用 BSD 3-Clause，见 `LICENSE`。OpenLoong-Dyn-Control 仅作为公开架构参考，其代码库采用 Apache-2.0；本工程未复制其机器人专用源文件或第三方二进制目录。
