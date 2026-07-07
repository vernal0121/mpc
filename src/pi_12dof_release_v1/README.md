# pi_12dof_release_v1 ROS 2 描述包

此目录保留上游机器人包结构，并已适配 Ubuntu 22.04 / ROS 2 Humble。

- 控制与仿真使用非 RL 模型：`urdf/pi_12dof_release_v1.urdf`；
- `launch/display.launch.py` 用于 RViz2 检查；
- `launch/gazebo.launch.py` 转发到 `pi12_biped_control` 的 Gazebo/ros2_control 启动入口；
- `worlds/flat.world` 使用 1 ms Gazebo 物理步长；
- effort ros2_control 标签由启动器按 URDF 关节/限位动态生成，原 URDF 不写入仿真器专用绝对路径。

完整安装、MuJoCo/Gazebo 控制与验证步骤见工作区根目录 `README.md`。
