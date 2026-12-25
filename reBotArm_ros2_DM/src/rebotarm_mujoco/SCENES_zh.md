# B601 两指夹爪仿真环境与 ROS 2 接口

## 启动

从仓库根目录运行。为仿真和外部算法指定同一个独立 ROS 域，避免与真机或其他控制节点共用服务和动作名。首次构建或修改启动文件后重新构建两个包。

```bash
cd reBotArm_ros2_DM
source scripts/source_rebotarm_env.sh
colcon build --symlink-install --packages-select rebotarm_bringup rebotarm_mujoco
source scripts/source_rebotarm_env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 launch rebotarm_mujoco simulation.launch.py scene:=g use_rviz:=false
```

实验场景启动后，机械臂保持初始姿态，等待外部指令。物体依靠物理接触和摩擦运动。T2 假手随模拟时间移动。环境没有自动抓取、放置、等待或避障策略。

- 手动检查时追加 `use_joint_gui:=true`。滑块默认只发送刚改变的关节。接外部算法时关闭连续发布，避免覆盖目标。
- 无窗口运行时追加 `open_viewer:=false use_rviz:=false`。不需要 RGB 时追加 `use_camera:=false`。
- 在 MuJoCo 窗口按 **R** 重置。用 **Ctrl+C** 停止后切换场景。
- 省略 `scene` 使用原版 `default`，仍保留 Fake Driver、原电机命令接口和滑块。以下仿真专用控制接口适用于显式指定的实验场景。

## 外部算法接入

在另一个终端从仓库根目录运行。以下示例转动底座并打开夹爪，再单独调整夹爪。

```bash
cd reBotArm_ros2_DM
source scripts/source_rebotarm_env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 topic pub --once /rebotarm/mujoco/joint_targets sensor_msgs/msg/JointState "{name: [joint1, finger_left], position: [0.15, 0.03]}"
ros2 topic pub --once /rebotarm/mujoco/joint_targets sensor_msgs/msg/JointState "{name: [finger_left], position: [0.01]}"
ros2 topic echo --once /rebotarm/mujoco/physics_joint_states --qos-reliability best_effort
ros2 topic echo --once /rebotarm/mujoco/tcp_pose
ros2 topic echo --once /rebotarm/mujoco/object_states
ros2 service call /rebotarm/mujoco/reset_scene std_srvs/srv/Trigger '{}'
```

| 接口 | ROS 2 类型 | 用途 |
|---|---|---|
| `/rebotarm/mujoco/joint_targets` | `sensor_msgs/msg/JointState` | 发布位置目标，可带目标速度，使用 Reliable |
| `/rebotarm/mujoco/physics_joint_states` | `sensor_msgs/msg/JointState` | 订阅物理关节位置、速度和施加的控制力矩或力，使用 Best Effort |
| `/rebotarm/mujoco/tcp_pose` | `geometry_msgs/msg/PoseStamped` | 订阅相对 base_link 的实际 TCP 位姿 |
| `/rebotarm/move_to_pose_ik` | `rebotarm_msgs/srv/MoveToPoseIK` | 求六轴逆解，不执行动作 |
| `/rebotarm/move_to_pose` | `rebotarm_msgs/action/MoveToPose` | 请求末端位姿和运行时长，单位 m、s |
| `/rebotarm/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 按位置点和 time_from_start 执行六轴关节轨迹，夹爪另发 |
| `/rebotarm/mujoco/overhead_rgb/image_raw` 和同目录 `camera_info` | `sensor_msgs/msg/Image`、`sensor_msgs/msg/CameraInfo` | 原始 RGB 和内参，使用 Best Effort |
| `/rebotarm/mujoco/object_states` | `std_msgs/msg/String` | JSON 格式的仿真真值及评估数据 |
| `/rebotarm/mujoco/reset_scene` | `std_srvs/srv/Trigger` | 复位机械臂、夹爪、物体和模拟时钟，清空目标与测量峰值 |

### 在现有 Python 节点里接入

把下面的发布器和订阅器放在节点初始化逻辑中。这里的 `self.on_joints` 是算法自己的回调。发布器与仿真订阅器建立连接后再发第一条指令。

```python
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data

self.targets = self.create_publisher(JointState, "/rebotarm/mujoco/joint_targets", 10)
self.create_subscription(JointState, "/rebotarm/mujoco/physics_joint_states",
                         self.on_joints, qos_profile_sensor_data)
```

在控制循环中将算法输出的六个关节角 `q_rad` 和夹爪总行程 `width_m` 合成一条指令。

```python
msg = JointState()
msg.header.stamp = self.get_clock().now().to_msg()
msg.name = [f"joint{i}" for i in range(1, 7)] + ["finger_left"]
msg.position = [float(q) for q in q_rad] + [float(width_m) / 2]
self.targets.publish(msg)
```

### 控制约定

- 关节名为 `joint1` 到 `joint6`，位置用 rad。`finger_left` 使用**单指行程** 0–0.05 m，0 为闭合，右指自动镜像。发 0.03 m 对应两指总行程 60 mm。实际开度会受物体接触影响。
- 按名称更新，未列出的关节保持目标。位置按模型限位裁剪。`velocity` 可留空，留空时本次更新的关节目标速度置零。`effort` 不作为指令。重名、未知关节、长度不匹配和非有限数值会导致整条位置指令被忽略。
- 需要连续控制时，用一个发布器流式发送目标，避免多个节点同时写同一关节。关节目标直接进入带重力补偿的 PD 控制器。轨迹和末端动作使用墙钟时间插值，不做碰撞规划。终点按实际关节位置检查，容差为 0.003 rad，最多等 2 s。
- 末端控制使用 MJCF 中的 `tcp`，位于 `end_link` 局部坐标 (−0.105, 0, 0) m。沿用原逆解接口约定，全零四元数或单位四元数仅约束位置。ROS 四元数顺序为 xyzw。
- 复位前停止算法的持续发布。建议以 ROS 当前时间填写 `header.stamp`。复位会中止在执行的仿真轨迹，丢弃时间戳早于复位的指令。时间戳为零的单次命令仍会被接收。等待 `trial_id` 更新后再开始新试次。
- 视觉算法可只订阅 RGB、相机内参及关节反馈。物体真值留给独立评估节点，避免向被测算法泄露目标位姿。

## 场景和物体

`item` 只指定接触力、抬升和目标误差的监测对象，默认取第一项。所有物体都可以交互。各场景共用原机械臂、两指、600 × 520 mm 桌面和 1 ms 物理步长。场景在内存中生成，原 XML 保持不变。

| 启动参数 | 可选 item | 实验布置 |
|---|---|---|
| `scene:=s0` | `red_cube`、`blue_block`、`yellow_cylinder` | 50 mm 方块、90 × 44 × 36 mm 长方体、Ø44 × 70 mm 圆柱，配同色目标框 |
| `scene:=g` | `red_cube` | 40 mm 方块，默认 50 g。起点和目标中心相距 160 mm |
| `scene:=t1` | `egg`、`cup` | 55 g 刚性椭球、150 g 开口薄壁杯，送到分隔托盘的对应位置 |
| `scene:=t2` | `cup` | 杯子、固定柱、周期运动的假手及随动红色禁入区 |
| `scene:=s1` | `red_cube` | 固定方块，中心从 (280, −80) 移至 (280, 80) mm |
| `scene:=calibration` | 无 | 10 × 7 格、格距 30 mm 的棋盘格，9 × 6 个内角点 |
| `scene:=default` 或省略 | 原始场景 | 保持原三色桌面和交互方式 |

棋盘格仅供相机检查，可以移动机械臂和复位，没有物体试次记录。

```bash
ros2 launch rebotarm_mujoco simulation.launch.py scene:=s0 item:=blue_block
ros2 launch rebotarm_mujoco simulation.launch.py scene:=g randomize:=true seed:=42 mass_g:=50 friction:=1.5
ros2 launch rebotarm_mujoco simulation.launch.py scene:=t1 item:=egg break_force_n:=10
ros2 launch rebotarm_mujoco simulation.launch.py scene:=t1 item:=cup record_dir:="$HOME/rebot_sim_runs"
ros2 launch rebotarm_mujoco simulation.launch.py scene:=t2
```

- `randomize:=true` 按 `seed` 采样 XY 初始位置。S0 每轴 ±6 mm，G 每轴 ±30 mm。G 以 (240, −80) mm 为中心，目标为 (240, 80) mm。这个中心为腕关节保留了垂直抬升的空间。重置复用同一初值，换样本时指定新种子重新启动。G 和 S1 支持 `mass_g`、`friction`，不同载荷或摩擦下可能抓取失败。
- T1 的 `break_force_n` 为可调整的示例阈值，默认 10 N。任一指的峰值法向力或落盘支承峰值超过阈值，`break_proxy` 置真。杯壁用 16 块刚性薄片构成。没有模拟壳体破裂、塑性形变或液体，阈值未经实物标定。
- T2 假手按 8 秒的模拟周期往返。环境持续测量机械臂各连杆、夹爪及杯子到禁入盒的有符号最小距离，负值表示重叠。视觉网格按凸包近似。固定柱为物理障碍，未纳入禁入盒距离。是否避让由外部控制器决定。
- 默认相机为 `overhead_rgb`。侧视可用 `camera_name:=bench_side`，图像在 `/rebotarm/mujoco/bench_side/image_raw`，RViz 的 Image 需改选该话题。颜色检测仅配置为俯视模式。相机跟随实际模拟物体及假手位姿。
- 默认控制定时器请求 500 Hz，每次走 1 ms 模拟时间。墙钟耗时通常至少为模拟时长的两倍。测量任务时序请使用 `sim_time_s`。

## 监测和记录

指定 `record_dir` 后，每次启动创建独立的 `sim_*.jsonl`。文件以 `source=sim` 标记。按发布定时器采样，默认约 30 Hz 墙钟频率。记录包含配置、试次编号、模拟时间、目标与实际关节位置、各自由物体的三维位置和 wxyz 四元数。按 R 或调用重置后 `trial_id` 递增并清空峰值。每个物体的 `goal_xyz_m` 是目标支承面中心。按 `trial_id` 区分试次。

| 字段 | 定义 |
|---|---|
| `finger_n`、`peak_finger_n` | 当前目标物与左右手指接触点法向力之和及各自峰值，N |
| `support_n`、`landing_peak_n` | 桌面或托盘支承力，及曾抬升超过 20 mm 之后的支承力峰值，N |
| `max_lift_m`、`xy_error_m` | 最大相对抬升及当前物体中心到目标的平面距离，m |
| `hand_x_m`、`clearance_m`、`min_clearance_m` | T2 假手横坐标、当前和最小禁入区间距 |

峰值和最小距离在物理步上更新。JSONL 是降采样的仿真诊断记录，不能当作完整 1 kHz 原始采样、真机数据或论文正式结果。

## 无界面回归测试

从已加载环境的 ROS 工作空间运行。测试覆盖场景独立性、随机种子、关节与夹爪独立控制、错误输入、T1 阈值、T2 假手运动和距离、复位及日志。

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/rebotarm_mujoco/test/test_bench_scenes.py
```
