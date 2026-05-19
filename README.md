# tjark_agv

基于真实 AGV 设计的 URDF 描述包，包含差速驱动 AGV 的 3D 模型、传感器配置和 ROS2 + Gazebo 仿真启动文件。

## 环境要求

- ROS2 Humble 或更新版本
- Gazebo Classic 11

```bash
sudo apt install ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-joint-state-publisher-gui ros-humble-gazebo-ros \
  ros-humble-tf2-ros ros-humble-xacro
```

## 编译

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <仓库地址> tjark_agv
cd ~/ros2_ws
colcon build --packages-select tjark_agv
source install/setup.bash
```

## 启动文件

| 启动文件 | 用途 |
|---|---|
| `display.launch.py` | 在 RViz2 中可视化机器人模型，带关节角度滑条 |
| `gazebo.launch.py` | 在 Gazebo 空世界中生成机器人 |
| `tjark_agv.launch.py` | 完整仿真：Gazebo 带 cafe 世界 + 机器人 + 传感器 |

```bash
ros2 launch tjark_agv display.launch.py
ros2 launch tjark_agv tjark_agv.launch.py
ros2 topic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.3}, angular: {z: 0.1}}"
```

## 机器人结构

- **驱动方式**：差速驱动，左右两个驱动轮
- **支撑轮**：4 个被动万向轮（RF、RB、LF、LB）
- **尺寸参数**：轮距 0.34 m，轮径 0.12 m

```
base_link
├── base_body      （车身 + 电子器件舱体）
├── laser          （2D 激光雷达）
├── camera_link    （深度相机）
├── left_wheel     （左驱动轮，连续旋转关节）
├── right_wheel    （右驱动轮，连续旋转关节）
├── RF_link        （右前万向轮）
├── RB_link        （右后万向轮）
├── LF_link        （左前万向轮）
└── LB_link        （左后万向轮）
```

## 传感器规格

| 传感器 | 类型 | Topic | 参数 |
|---|---|---|---|
| 激光雷达 | Ray (360 采样点) | `/scan` | 20 m 量程，10 Hz，270° 视野 |
| 深度相机 | RGB-D | `/my_camera/color/image_raw`、`/my_camera/depth/image_raw` | 640×480，20 Hz，深度 0.5–3.0 m |

## 文件结构

```
tjark_agv/
├── CMakeLists.txt                  # ament_cmake 构建
├── package.xml                     # ROS2 包清单
├── config/
│   └── joint_names_tjark_agv.yaml  # 关节名称配置
├── launch/
│   ├── display.launch.py           # RViz 可视化
│   ├── gazebo.launch.py            # Gazebo 空世界
│   └── tjark_agv.launch.py         # 完整仿真
├── meshes/                         # 所有连杆的 STL 网格文件
├── urdf/
│   ├── tjark_agv.xacro             # 主 xacro 文件
│   ├── tjark_agv.urdf              # 扁平 URDF
│   ├── tjark_agv.color.xacro       # Gazebo 材质颜色
│   ├── tjark_agv.controller.xacro  # 差速驱动插件
│   ├── tjark_agv.controller.yaml   # ros2_control PID 参数参考
│   ├── tjark_agv.motor.xacro       # 传动系统
│   ├── tjark_agv.sensor.xacro      # 激光雷达 + 深度相机插件
│   └── tjark_agv.csv               # 连杆数据表
```

## 许可证

BSD
