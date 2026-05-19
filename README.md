# tjark_agv

---

## 一、任务介绍

### 1.1 项目概述

本项目是一个基于 ROS2 + Gazebo 的差速驱动 AGV 仿真包，包含机器人 URDF 模型描述和行人跟随系统。

核心功能：AGV 在动态环境中自主跟随指定行人，过程中需处理**行人交叉遮挡**和**静态障碍避让**两大挑战。

### 1.2 机器人平台

| 项目 | 参数 |
|---|---|
| 驱动方式 | 差速驱动（左右独立驱动轮） |
| 支撑轮 | 4 个被动万向轮 |
| 轮距 / 轮径 | 0.34 m / 0.12 m |

**传感器配置：**

| 传感器 | 类型 | 话题 | 参数 |
|---|---|---|---|
| 激光雷达 | 2D Ray | `/scan` | 360 采样点，20 m 量程，10 Hz，270° FOV |
| 深度相机 | RGB-D | `/my_camera/color/image_raw`、`/my_camera/depth/image_raw` | 640×480，20 Hz，深度 0.5–3.0 m |

**连杆结构：**

```
base_link → base_body（车身）
         → laser（激光雷达）
         → camera_link（深度相机）
         → left_wheel / right_wheel（驱动轮）
         → RF_link / RB_link / LF_link / LB_link（万向轮）
```

### 1.3 行人跟随系统架构

系统由 4 个节点串联构成流水线：

```
pedestrian_simulator ──→ person_detector ──→ multi_object_tracker ──→ follow_controller ──→ /cmd_vel
       ↓                      ↓                      ↓                      ↓
  /pedestrians/          /pedestrians/          /pedestrians/          FSM + PID
  ground_truth           detected               tracked                + Follow-the-Gap
```

各节点间通过 `std_msgs/String` + JSON 格式通信。

### 1.4 遮挡场景设计

系统预设两种行人交叉遮挡场景：

**场景 1：正面交叉（2 行人）**

| 行人 | 轨迹 | 速度 | 颜色 |
|---|---|---|---|
| Ped 0 | (-3, 3) → (3, 3) 从左向右 | 0.5 m/s | 蓝 |
| Ped 1 | (3, 3) → (-3, 3) 从右向左 | 0.5 m/s | 绿 |

约 8s 后在 (0, 3) 处正面交叉，二者在相机视野中重叠，较远者被遮挡。

**场景 2：纵深交叉（3 行人）**

| 行人 | 轨迹 | 速度 | 延迟 | 颜色 |
|---|---|---|---|---|
| Ped 0 | (0, 1.5) → (0, 4.5) 由近向远 | 0.25 m/s | 0s | 蓝 |
| Ped 1 | (-1.5, 3) → (2, 3) 横穿 | 0.4 m/s | 2s | 绿 |
| Ped 2 | (2.5, 2) → (-1, 2) 横穿干扰 | 0.35 m/s | 8s | 红 |

约 t=5.75s 时 Ped 1（近）遮挡 Ped 0（远）。Ped 2 作为后期干扰项。

### 1.5 跟踪与避障策略

**多目标跟踪器：**
- 恒定速度卡尔曼滤波（状态：`[px, py, vx, vy]`）
- 贪心最近邻数据关联 + 马氏距离阈值
- 遮挡期间进入纯预测模式
- 遮挡结束后通过马氏距离重识别轨道

**跟随控制器 FSM：**

```
SEARCH ──→ TRACK ──→ AVOID ──→ REACQUIRE ──→ SEARCH
```

| 状态 | 行为 |
|---|---|
| SEARCH | 原地旋转搜索目标 |
| TRACK | PID 控制距离（目标 1.2 m）和角度，跟随目标 |
| AVOID | Follow-the-Gap 算法，利用激光雷达数据找到可通行间隙 |
| REACQUIRE | 目标丢失后向卡尔曼预测位置移动，3s 超时回到 SEARCH |

**静态障碍物：** 环境中有 3 个障碍物（墙段、方体、柱子），机器人通过 Follow-the-Gap 算法避让。

---

## 二、依赖下载

### 2.1 安装 ROS2 Humble

如果尚未安装 ROS2 Humble，请参照官方文档：

```bash
# 设置 sources.list
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装 ROS2 Humble
sudo apt update
sudo apt install ros-humble-desktop
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2.2 安装 Gazebo Classic 11

```bash
sudo apt install gazebo11 ros-humble-gazebo-ros-pkgs
```

### 2.3 安装本项目依赖

```bash
sudo apt install ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-joint-state-publisher-gui ros-humble-gazebo-ros \
  ros-humble-tf2-ros ros-humble-xacro python3-numpy
```

### 2.4 验证依赖

```bash
# 检查 ROS2 环境
ros2 --version

# 检查 Gazebo
gazebo --version

# 检查 Python 依赖
python3 -c "import numpy; print('numpy:', numpy.__version__)"
```

---

## 三、代码运行流程

### 3.1 编译

```bash
# 创建 ROS2 工作区
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 将本项目放到 src/ 下，最终路径为：~/ros2_ws/src/tjark_agv/
# 确认目录结构：
#   tjark_agv/
#   ├── setup.py
#   ├── package.xml
#   ├── tjark_agv/            ← Python 源码
#   ├── launch/               ← 启动文件
#   ├── config/               ← 配置文件
#   ├── urdf/                 ← 机器人模型
#   ├── meshes/               ← 3D 网格
#   ├── worlds/               ← 仿真世界
#   └── models/               ← 行人模型

# 编译
cd ~/ros2_ws
colcon build --packages-select tjark_agv
source install/setup.bash
```

### 3.2 启动行人跟随仿真

```bash
ros2 launch tjark_agv follow.launch.py
```

启动后系统自动执行：
1. 打开 Gazebo 窗口，加载 `follow_world.world`（含地面和 3 个静态障碍物）
2. 生成 AGV 机器人，位于 (0, 0, 0.4)
3. 通过 `/spawn_entity` 服务生成 3 个行人（蓝色、绿色、红色圆柱体）
4. 启动 4 个 Python 节点，形成检测 → 跟踪 → 控制流水线

### 3.3 观察遮挡与跟踪

**新建终端，每次执行一条命令观察：**

```bash
source ~/ros2_ws/install/setup.bash

# 1) 查看行人真值位置（始终有 3 个行人）
ros2 topic echo /pedestrians/ground_truth

# 2) 查看检测结果（遮挡时少一个行人）
ros2 topic echo /pedestrians/detected

# 3) 查看跟踪结果（卡尔曼滤波保持 3 个轨道）
ros2 topic echo /pedestrians/tracked

# 4) 查看机器人速度指令
ros2 topic echo /cmd_vel

# 5) 查看机器人里程计位姿
ros2 topic echo /odom
```

**预期现象：**

| 时间 | 事件 | 现象 |
|---|---|---|
| 0–8s | 蓝绿行人相向行走 | detected 有 2 个目标，机器人等待 |
| ~8s | 蓝绿行人在 (0,3) 交叉 | detected 减少为 1 个（较远者被丢弃） |
| ~8s | 遮挡期间 | tracked 仍保持 2 个轨道（卡尔曼预测） |
| 9–10s | 行人分离 | tracked 的预测轨道重新关联到检测，ID 不丢失 |
| ~10s | 红色行人出现 | detected 和 tracked 增加到 3 个 |
| 全程 | 机器人遇到障碍物 | cmd_vel 减速转向，绕行后继续跟随最近目标 |

### 3.4 RViz 可视化

```bash
# 新开终端
source ~/ros2_ws/install/setup.bash
ros2 run rviz2 rviz2
```

在 RViz 面板中点击 **Add** 添加：
1. **RobotModel** → 显示 AGV 机器人模型
2. **TF** → 显示坐标系变换树
3. **LaserScan** → Topic 选择 `/scan`，查看激光雷达扫描数据

### 3.5 其他启动方式

```bash
# 仅显示机器人模型（不带 Gazebo）
ros2 launch tjark_agv display.launch.py

# 仅启动 Gazebo 空世界 + 机器人
ros2 launch tjark_agv gazebo.launch.py

# 启动 Gazebo 完整仿真（cafe 世界，无行人）
ros2 launch tjark_agv tjark_agv.launch.py
```

### 3.6 单节点调试

单独启动各节点排查问题（每次运行一个，不要同时运行 launch）：

```bash
source ~/ros2_ws/install/setup.bash

ros2 run tjark_agv pedestrian_simulator     # 生成行人
ros2 run tjark_agv person_detector           # 模拟检测 + 遮挡
ros2 run tjark_agv multi_object_tracker      # 卡尔曼跟踪
ros2 run tjark_agv follow_controller         # 跟随控制
```

### 3.7 参数调节

编辑 `config/follow_params.yaml`，修改后重启 launch 生效：

```yaml
# 调整跟随行为
controller:
  desired_distance: 1.5          # 跟人距离（默认 1.2）
  max_linear_vel: 0.8            # 最大速度（默认 0.5）
  pid_distance: {kp: 1.0, ki: 0.05, kd: 0.3}

# 调整行人路径
ped_sim:
  persons:
    - id: 0
      start_pos: [-5.0, 4.0]    # 改变行走范围
      end_pos: [5.0, 4.0]
      speed: 0.8                 # 改变行走速度

# 调整跟踪器
tracker:
  process_noise_pos: 0.2         # 增大：跟踪器更信任测量
  measurement_noise: 0.05        # 减小：检测更精确
  track_lost_max: 50             # 增大：更长时间等待重识别
```

---

## 附录

### 文件结构

```
tjark_agv/
├── setup.py / setup.cfg          # ament_python 构建
├── package.xml                   # 包清单
├── config/follow_params.yaml     # 跟随系统参数
├── launch/follow.launch.py       # 行人跟随启动文件
├── worlds/follow_world.world     # 含障碍物的 Gazebo 世界
├── models/pedestrian/            # 行人 SDF 模型
├── urdf/                         # 机器人 URDF 模型文件
├── meshes/                       # 3D 网格文件
└── tjark_agv/                    # Python 节点源码
    ├── pedestrian_simulator.py   # 行人生成 + 轨迹运动
    ├── person_detector.py        # 噪声 + 遮挡模拟
    ├── multi_object_tracker.py   # 卡尔曼滤波跟踪
    ├── follow_controller.py      # FSM + PID + 避障
    ├── detection.py              # 数据模型 + JSON 序列化
    └── geometry_utils.py         # 数学工具函数
```

### 完整 Topic 列表

| 话题 | 类型 | 发布者 | 说明 |
|---|---|---|---|
| `/pedestrians/ground_truth` | `std_msgs/String` | pedestrian_simulator | 行人真值位置（JSON） |
| `/pedestrians/detected` | `std_msgs/String` | person_detector | 带噪声的检测结果（JSON） |
| `/pedestrians/tracked` | `std_msgs/String` | multi_object_tracker | 卡尔曼滤波跟踪结果（JSON） |
| `/cmd_vel` | `geometry_msgs/Twist` | follow_controller | 速度控制指令 |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo | 激光雷达数据 |
| `/odom` | `nav_msgs/Odometry` | Gazebo | 里程计 |

### 许可证

BSD
