# TurtleBot3 ROS 1 综合仿真项目：T 形轨迹控制与激光雷达自主避障

## 1. 项目概述

本项目在同一个 ROS 1 catkin 工作空间 `~/ros1_ws` 中完成两个 TurtleBot3 仿真功能，分别放在两个独立的 ROS 功能包中：

1. **`turtlebot3_traj_control`：T 形轨迹控制**  
   通过定时发布 `/cmd_vel` 速度指令，让 TurtleBot3 按预设动作序列完成直行、转向、掉头和返回等动作，走出 T 形轨迹。
2. **`turtlebot3_avoidance`：激光雷达自主避障**  
   订阅激光雷达 `/scan` 数据，实时判断前方及左右两侧的障碍物距离，控制小车前进、减速、停车和转向，实现连续自主避障。

两个项目都使用官方 TurtleBot3 仿真环境中的小车模型、URDF、传感器仿真、底层驱动和 Gazebo 地图，不需要从零搭建机器人模型。

## 2. 运行环境

- Ubuntu 20.04（推荐）
- ROS 1 Noetic
- Gazebo
- RViz
- TurtleBot3 仿真包（`turtlebot3_gazebo` 等）
- Python 3

> 本项目基于 ROS 1 Noetic，使用 RViz；RViz2 是 ROS 2 的可视化工具。

## 3. 目录结构

```text
~/ros1_ws/
├── README.md                         # 本文件
├── build/                            # 编译中间文件（自动生成）
├── devel/                            # 编译产物和环境脚本（自动生成）
└── src/
    ├── turtlebot3_msgs/              # 官方消息包
    ├── turtlebot3_traj_control/      # 项目一：T 形轨迹控制
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   └── scripts/
    │       └── t_traj.py
    └── turtlebot3_avoidance/         # 项目二：激光雷达自主避障
        ├── CMakeLists.txt
        ├── package.xml
        └── scripts/
            └── lidar_avoidance.py
```

两个功能包都通过 `catkin_install_python` 安装 Python 节点脚本。

## 4. 编译

进入工作空间并编译：

```bash
chmod +x ~/ros1_ws/src/turtlebot3_traj_control/scripts/t_traj.py
chmod +x ~/ros1_ws/src/turtlebot3_avoidance/scripts/lidar_avoidance.py

cd ~/ros1_ws
catkin_make
source ~/ros1_ws/devel/setup.bash
```

两个包的 `CMakeLists.txt` 中应分别包含对应的安装规则：

```cmake
# turtlebot3_traj_control/CMakeLists.txt
catkin_install_python(PROGRAMS
  scripts/t_traj.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
```

```cmake
# turtlebot3_avoidance/CMakeLists.txt
catkin_install_python(PROGRAMS
  scripts/lidar_avoidance.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
```

确认 ROS 能找到两个包：

```bash
rospack find turtlebot3_traj_control
rospack find turtlebot3_avoidance
```

## 5. 项目一：T 形轨迹控制

### 5.1 实现原理

节点 `t_traj.py` 初始化 ROS 节点 `t_shape`，创建 `/cmd_vel` 发布者，并以 10 Hz 的频率循环发布 `geometry_msgs/Twist` 速度指令。程序采用按时间开环控制的方式完成预设动作序列。

动作流程如下：

| 阶段 | 动作 | 线速度 `linear.x` | 角速度 `angular.z` | 持续时间 | 理论运动量 |
| --- | --- | --- | --- | --- | --- |
| 1 | 向前直行 | `0.2 m/s` | `0 rad/s` | 约 5 s | 约 1.0 m |
| 2 | 左转 | `0 m/s` | `0.5 rad/s` | 约 3 s | 约 1.5 rad（约 86°） |
| 3 | 沿左转后的方向前进 | `0.2 m/s` | `0 rad/s` | 约 4 s | 约 0.8 m |
| 4 | 掉头 | `0 m/s` | `0.5 rad/s` | 约 6 s | 约 3.0 rad（约 172°） |
| 5 | 沿掉头后的方向前进 | `0.2 m/s` | `0 rad/s` | 约 4 s | 约 0.8 m |

每个阶段结束后都会发布零速度使小车停下，并等待约 0.5 秒，再开始下一阶段。整个序列完成后，节点输出 `T 轨迹完成` 并自动退出。

### 5.2 运行步骤

**终端 1：启动 Gazebo 空地图**

```bash
export TURTLEBOT3_MODEL=burger
roslaunch turtlebot3_gazebo turtlebot3_empty_world.launch
```

**终端 2：运行 T 形轨迹节点**

```bash
source ~/ros1_ws/devel/setup.bash
rosrun turtlebot3_traj_control t_traj.py
```

本项目只需要 Gazebo，不需要 RViz。

### 5.3 注意事项

- 该节点是开环时间控制，实际距离和转角会受到启动加速、打滑、控制器响应等因素影响，因此“90°”和“180°”是理论目标值。
- 需要在其他终端查看终端输出，确认出现 `T 轨迹完成`。
- 如需重复演示，建议重启 Gazebo 或重置小车位置，否则下一次轨迹会从当前位置和朝向开始。

## 6. 项目二：激光雷达自主避障

### 6.1 实现原理

程序订阅激光雷达话题 `/scan`，根据前方和左右两侧的障碍物距离控制小车运动，并通过 `/cmd_vel` 发布速度指令：

```text
/scan（LaserScan） → lidar_avoidance.py → /cmd_vel（Twist） → TurtleBot3
```

项目不依赖固定的地图坐标，障碍物位置发生变化后，程序仍会根据最新的雷达数据重新判断并避障。

### 6.2 作业要求对照

| 作业要求 | 实现方式 |
| --- | --- |
| 启动带激光雷达的机器人和障碍物环境 | 使用 `turtlebot3_world.launch` 启动 Gazebo 和 TurtleBot3，地图自带障碍物 |
| 在 RViz 中显示激光雷达数据 | 添加 `LaserScan` 显示，订阅 `/scan` |
| 实时接收并处理雷达数据，控制小车运动 | 节点订阅 `/scan`，按 10 Hz 计算并发布 `/cmd_vel` |
| 前方畅通时行驶，有障碍时停车、转向并继续行驶 | 使用 `FORWARD`、`TURN` 两个状态及迟滞阈值 |
| 改变障碍物位置后仍能正常运行 | 不硬编码障碍物位置，始终根据当前扫描数据判断 |
| 加分项：根据距离动态调整速度 | 在前方距离 `0.75～1.20 m` 范围内线性减速 |
| 加分项：自主选择避障方向 | 比较左、右扇区的平均畅通程度，选择更空旷的一侧 |
| 加分项：连续避障 | 状态机持续运行；前方重新畅通后恢复直行 |
| 加分项：处理异常传感器数据 | 过滤 NaN、负值和超出量程的值；雷达超时后自动停车 |

### 6.3 避障算法

节点每收到一帧 `LaserScan`，将扫描数据划分为三个扇区：

| 扇区 | 角度范围 | 用途 |
| --- | --- | --- |
| 前方 | 约 -30°～+30° | 判断是否即将碰撞 |
| 左侧 | 约 +35°～+100° | 评估左侧畅通程度 |
| 右侧 | 约 -100°～-35° | 评估右侧畅通程度 |

状态机逻辑：

1. **FORWARD（直行）**
   - 前方最小距离不小于 `1.20 m`：以最大线速度 `0.18 m/s` 前进。
   - 前方距离在 `0.75～1.20 m`：距离越近速度越低，最低降至 `0.05 m/s`。
   - 前方距离小于 `0.75 m`：进入 TURN 状态。
2. **TURN（停车并原地转向）**
   - 线速度设为 0，比较左、右两侧的平均距离（即畅通程度）。
   - 选择更空旷的一侧，以 `0.7 rad/s` 原地转向。
   - 当前方最小距离重新达到 `0.95 m` 以上时，返回 FORWARD 状态。
3. **超时保护**
   - 如果超过 `0.5 s` 没有收到有效扫描数据，发布零速度使小车停车，不会继续使用旧数据行驶。

`0.75 m` 与 `0.95 m` 两个不同阈值形成迟滞，避免小车在阈值附近反复切换状态、原地抖动。

### 6.4 运行步骤

需要打开三个终端。每个终端如果还没有自动加载工作空间环境，可以先执行：

```bash
source ~/ros1_ws/devel/setup.bash
```

**终端 1：启动 Gazebo 障碍物环境**

```bash
export TURTLEBOT3_MODEL=burger
roslaunch turtlebot3_gazebo turtlebot3_world.launch
```

`turtlebot3_world.launch` 自带墙体和障碍物，满足使用已有仿真地图的要求。

**终端 2：启动 RViz 并显示雷达**

```bash
rosrun rviz rviz
```

在 RViz 中进行以下设置：

1. `Fixed Frame` 选择 `odom`。
2. 点击 `Add`，添加 `LaserScan`。
3. `Topic` 选择 `/scan`。
4. 可将 `Style` 设为 `Points` 或 `Flat Squares`，`Size` 设为约 `0.03`。
5. 可选：添加 `RobotModel` 显示 TurtleBot3 模型。

此时应能看到激光点随着小车运动和障碍物位置变化而变化。

**终端 3：启动避障节点**

```bash
rosrun turtlebot3_avoidance lidar_avoidance.py
```

### 6.5 验证方式

查看雷达话题是否持续发布：

```bash
rostopic hz /scan
```

查看速度指令：

```bash
rostopic echo /cmd_vel
```

查看节点是否运行：

```bash
rosnode list
```

预期现象：

- 前方没有障碍时，小车稳定向前行驶。
- 前方有障碍时先逐渐减速，距离过近时停车并原地转向。
- 转向时优先选择更空旷的一侧。
- 前方重新畅通后继续前进。
- 在 Gazebo 中用平移工具移动障碍物，小车仍能根据当前雷达数据避障。
- 在运行避障节点的终端按 `Ctrl+C`，节点退出前发送零速度，小车停车。

避障节点会持续运行并不断巡航，没有固定的“任务完成”时刻；这是自主避障的正常行为。

### 6.6 主要可调参数

参数位于 `scripts/lidar_avoidance.py` 的 `__init__` 中：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `max_linear` | `0.18 m/s` | 最大前进线速度 |
| `min_linear` | `0.05 m/s` | 减速时的最低前进速度 |
| `turn_speed` | `0.7 rad/s` | 原地转向角速度 |
| `start_turn_dist` | `0.75 m` | 前方小于此值，进入转向状态 |
| `resume_dist` | `0.95 m` | 前方大于此值，恢复直行 |
| `slow_dist` | `1.20 m` | 开始减速的距离 |
| `sensor_timeout` | `0.5 s` | 雷达数据超时时间 |

如果小车过于保守，可以适当减小 `start_turn_dist` 或增大 `max_linear`；如果转弯后容易重新遇到障碍，可以增大 `resume_dist`。修改后需要重新编译并加载环境。

## 7. 演示注意事项

- 两个功能都会发布 `/cmd_vel`，**不要同时运行 `t_traj.py` 和 `lidar_avoidance.py`**，否则会争抢速度控制权。演示完 T 形轨迹后，先结束其节点，再启动避障演示。
- T 形轨迹建议使用空地图环境；自主避障使用带障碍物的 `turtlebot3_world.launch` 环境。
- 演示前确认 Gazebo 中的 TurtleBot3 型号与 `TURTLEBOT3_MODEL` 环境变量一致。
- 如果运行避障时虚拟机较卡，RViz 只保留 `LaserScan` 和必要的 `RobotModel` 显示，不要同时启动 SLAM 或导航节点。
- 如果 `rosrun` 报找不到可执行节点，请检查脚本是否在对应包的 `scripts/` 下、是否有执行权限、`CMakeLists.txt` 是否有对应的 `catkin_install_python` 规则，以及修改后是否重新执行了 `catkin_make` 和 `source devel/setup.bash`。

## 8. Git 版本控制与 PR 提交

本项目使用 Git 进行版本控制，采用“**功能分支 → Pull Request（PR）**”的方式提交作业，不直接向主分支推送代码。

> 下面的 `<...>` 均为占位符。请在本地替换为自己的仓库地址和分支名，不要将真实仓库地址、访问令牌等私密信息写入 README。

### 8.1 关联远程仓库

如果已经把仓库克隆到本地，可以跳过 `git init`。在 `~/ros1_ws` 中执行：

```bash
cd ~/ros1_ws

# 仅在当前目录尚未初始化 Git 仓库时需要执行
git init

# origin：自己的 Fork 仓库；upstream：课程/团队的原始仓库
git remote add origin <你的 Fork 仓库地址>
git remote add upstream <上游仓库地址>

# 如果远程仓库已经配置过，不需要重复 add，直接查看即可
git remote -v
```

### 8.2 忽略编译产物

在仓库根目录创建 `.gitignore`，不要把本机编译生成物提交到仓库：

```gitignore
build/
devel/
__pycache__/
*.pyc
*.swp
.vscode/
```

### 8.3 创建功能分支并推送

```bash
cd ~/ros1_ws

# 同步上游主分支（请按实际主分支名替换 main，也可能是 master）
git fetch upstream
git checkout <主分支名>
git pull upstream <主分支名>

# 为本次作业创建独立的功能分支
git checkout -b feature/turtlebot3-traj-and-avoidance

# 查看工作区状态并暂存需要提交的文件
git status
git add README.md .gitignore src/turtlebot3_traj_control src/turtlebot3_avoidance
git diff --cached --stat

# 提交并推送到自己的 Fork（origin），不要直接推送到 upstream
git commit -m "feat: add T trajectory and lidar obstacle avoidance"
git push -u origin feature/turtlebot3-traj-and-avoidance
```

如果该分支已经推送过，后续修改只需：

```bash
git add README.md .gitignore src/turtlebot3_traj_control src/turtlebot3_avoidance
git commit -m "docs: update project documentation"
git push
```

### 8.4 发起 PR

推送成功后，在代码托管平台中按以下流程操作：

1. 进入自己的 Fork 仓库；
2. 选择分支 `feature/turtlebot3-traj-and-avoidance`；
3. 点击 Compare & pull request（或“新建 Pull Request”）；
4. 确认目标分支是课程/团队仓库的主分支，源分支是自己的功能分支；
5. 填写 PR 标题和说明，写明实现内容、编译命令、运行步骤及验证结果；
6. 提交 PR，等待审查和合并。

> 如果使用的平台把该功能称为 Merge Request（MR），操作含义相同。不要直接向 `upstream` 的主分支推送代码，也不要提交 `build/`、`devel/` 或包含隐私信息的文件。

## 9. AI 使用说明

- 使用工具：DSH
- 使用模型：DSH-v4.1-flash
- 辅助方式：AI 辅助开发
- 是否使用了已提供的小车包：是。本项目使用了官方 TurtleBot3 仿真包（`ROBOTIS-GIT/turtlebot3_simulations` 的 `noetic` 分支）中的 `turtlebot3_gazebo`，包括 TurtleBot3 小车模型、URDF、激光雷达仿真、底层驱动，以及用于自主避障的 `turtlebot3_world` 仿真地图；工作空间 `src` 中还保留了官方 `turtlebot3_msgs` 消息包。未从零搭建机器人模型和底层驱动。
- AI 参与内容：T 形轨迹节点与自主避障节点的方案设计、`scripts/t_traj.py` 和 `scripts/lidar_avoidance.py` 的代码生成与修改、编译及运行排错、注释补充，以及本 README 的编写。

## 10. 已知限制

- T 形轨迹控制按时间开环执行，不读取里程计做闭环纠正，因此实际轨迹会与理论值存在一定偏差。
- 自主避障是反应式局部避障，不进行全局路径规划或建图导航。
- 在非常狭窄、四面被围住的区域，小车可能持续原地寻找出口。
- 实际避障效果与障碍物密度、雷达噪声、小车尺寸和速度参数有关，可按仿真结果调节阈值。
