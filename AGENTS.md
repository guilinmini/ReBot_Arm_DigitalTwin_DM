# B601-DM 夹爪仿真平台使用指南

本指南适用于在本仓库接入、运行或验证外部算法的 Agent。平台提供 MuJoCo 场景、机械臂和夹爪控制、传感器反馈、复位和评估。把感知、抓取、避障等策略放在独立 ROS 2 节点中。接入算法时保持场景和控制器可复用，不要在物理循环里写入任务轨迹或直接修改物体位姿。

完整参数、Python 接入示例和记录字段见 [SCENES_zh.md](reBotArm_ros2_DM/src/rebotarm_mujoco/SCENES_zh.md)。安装依赖见 [README_zh.md](README_zh.md)。

## 先跑通一次无界面仿真

1. 在每个终端从仓库根目录执行以下命令。示例使用本机 ROS 域 73。启动前用 `ros2 node list --no-daemon` 检查该域是否已有节点。若有其他任务占用，选一个空闲域并同步修改所有终端。并行实验分别使用不同的域。

```bash
cd reBotArm_ros2_DM
source scripts/source_rebotarm_env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
```

2. 首次构建或修改包和启动文件后，在终端 A 构建工作空间内的相关依赖。已构建且代码未变时可跳过。构建后新开的终端也要执行第 1 步。

```bash
colcon build --symlink-install --packages-up-to rebotarm_mujoco
source scripts/source_rebotarm_env.sh
```

3. 在终端 A 启动标准方块场景，保持进程运行。显式指定 `scene`，省略会进入带 Fake Driver 的旧版 `default`。实验场景启动后机械臂静止等待指令，这是正常状态。

```bash
ros2 launch rebotarm_mujoco simulation.launch.py scene:=g \
  open_viewer:=false use_rviz:=false use_joint_gui:=false use_camera:=false
```

4. 在终端 B 执行第 1 步，再依次读取初始试次、发送小幅动作、检查物理反馈和复位。仿真任务仅通过下方仿真接口控制，不启动真机驱动，不向电机话题发命令。

```bash
timeout 15s ros2 topic echo --once --full-length /rebotarm/mujoco/object_states std_msgs/msg/String
timeout 10s ros2 topic pub --once /rebotarm/mujoco/joint_targets sensor_msgs/msg/JointState \
  "{name: [joint1, finger_left], position: [0.15, 0.03]}"
timeout 10s ros2 topic echo --once --qos-reliability best_effort /rebotarm/mujoco/physics_joint_states sensor_msgs/msg/JointState
timeout 10s ros2 service call /rebotarm/mujoco/reset_scene std_srvs/srv/Trigger '{}'
timeout 10s ros2 topic echo --once --full-length /rebotarm/mujoco/object_states std_msgs/msg/String
```

按 `name` 匹配实测 `position`，确认 `joint1` 接近 0.15 rad，`finger_left` 接近 0.03 m。复位应返回 `success=True`，随后 `trial_id` 加一。超时时先检查终端 A 日志、两端 ROS 域、场景名和订阅 QoS。完成后先停外部发布器，再对自己启动的 launch 发送 Ctrl+C 或 SIGINT，等待退出。不要批量终止其他 ROS 进程。

## 选择场景和输入

| 参数 | 布置与用途 |
|---|---|
| `scene:=g` | 40 mm 标准方块，适合先验证接口。可加 `randomize:=true seed:=42` |
| `scene:=s0` | 三色物体，可选 `item:=red_cube`、`blue_block`、`yellow_cylinder` |
| `scene:=t1` | 鸡蛋、薄壁杯和托盘，可选 `item:=egg` 或 `item:=cup`。破损标志为模拟力阈值 |
| `scene:=t2` | 杯子、固定柱、移动假手和禁入区。环境测量距离，避让由外部算法决定 |
| `scene:=s1`、`scene:=calibration` | 固定方块、相机棋盘格。棋盘格没有物体试次记录 |

- `item` 选择评估对象，不触发抓取。视觉任务把启动命令中的 `use_camera:=false` 改为 `true`。默认俯视，侧视加 `camera_name:=bench_side`。人工调试时可打开 `open_viewer` 和 `use_joint_gui`。
- 仅用传感器的实验中，将 `object_states` 的物体位姿和目标真值留给评估节点。若使用真值作为算法输入，在结果中注明。

## 外部节点接入约定

| ROS 2 接口 | 用法 |
|---|---|
| `/rebotarm/mujoco/joint_targets` | 发布 Reliable 的 `sensor_msgs/msg/JointState`。按名称更新，未指定关节保持原目标 |
| `/rebotarm/mujoco/physics_joint_states` | 订阅实际关节状态，使用 Best Effort 或 Python 的 `qos_profile_sensor_data` |
| `/rebotarm/mujoco/tcp_pose` | 订阅相对 `base_link` 的 `PoseStamped`。TCP 在 `end_link` 局部坐标 (−0.105, 0, 0) m |
| `/rebotarm/move_to_pose_ik` | 调用逆解服务，只返回关节解 |
| `/rebotarm/move_to_pose`、`/rebotarm/follow_joint_trajectory` | 发送末端位姿或六轴轨迹动作，夹爪单独控制。动作接口不做避障规划 |
| `/rebotarm/mujoco/overhead_rgb/image_raw`、同目录 `camera_info` | 订阅 RGB 和内参，使用 Best Effort。侧视时将 `overhead_rgb` 换成 `bench_side` |

- 六轴为 `joint1` 到 `joint6`，单位 rad。夹爪只发 `finger_left`，单位 m，范围 0 至 0.05。输入总开度时先除以 2，右指自动镜像。`effort` 不能直接控制夹持力。
- 同一关节同时只用一个控制源。等待订阅器连接后发送首条目标，填入当前 ROS 时间戳。复位前停止持续发布，等新试次反馈后再发指令。零时间戳旧指令无法按时间过滤。
- ROS 位姿四元数为 xyzw，物体 JSON 中的 `quat_wxyz` 为 wxyz。评估时使用 `sim_time_s`，动作插值使用墙钟时间。

## 验证与交付

需要记录时给 launch 追加 `record_dir:="$HOME/rebot_sim_runs"`。按文件和 `trial_id` 区分试次。复位复用同一初始布局，改变随机样本时用新种子重新启动。报告场景、物体、种子、输入来源、实际测量值及日志位置。动作执行成功只说明控制请求已完成，抓取结果还需检查接触、抬升和最终物体位置。

修改平台代码后，在已加载环境的 ROS 工作空间执行回归测试。控制链路有变化时再跑上方双终端检查。

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/rebotarm_mujoco/test/test_bench_scenes.py
```
