# quad_ws

四足机器人（black_dog）的 ROS 2 工作区：手柄 / 状态机 / 位置控制 / 强化学习策略推理 / MuJoCo 仿真。

> 架构细节、话题契约、已完成与未完成项见 **[ARCHITECTURE.md](ARCHITECTURE.md)**。

---

## 当前状态

| 模块 | 状态 |
|---|---|
| `robot_interfaces`（7 个消息） | ✅ |
| `robot_common`（FSM/插值/滤波） | ✅ |
| `posture_controller` | ✅ |
| `rl_controller`（HIMLoco 对齐） | ✅ |
| `inference_pc`（ONNX 推理） | ✅ |
| `sim_bridge`（仿真 PD 桥） | ✅ |
| `simulation`（MuJoCo + black_dog 模型） | ✅ 独立工作区 `~/quad_simulation_2027` |
| `joystick_command` | ✅（需 pygame） |
| `state_machine` | ✅ |
| `robot_bringup` | ✅ |
| `hardware_bridge/joint_motors`（实机电机 UDP） | 🚧 电机节点已迁移 |
| `hardware_bridge/joint_motors_im6014`（实机 IM6014 串口） | 🚧 单串口电机节点已迁移 |
| `hardware_bridge/joint_motors_m8010`（实机 M8010-6 四路 RS485） | 🚧 已迁移，机械常数待实机标定 |
| `hardware_bridge/imu`（实机 IMU） | 🚧 串口节点已迁移，需板端验证 |
| `inference_rknn`（板端 RL_TROT） | 🚧 已迁移，需板端 RKNN SDK 验证 |
| 任务管理 / 导航 / 感知 / 机械臂 | ⬜ |

---

## 依赖

| 依赖 | 说明 |
|---|---|
| ROS 2 Humble | |
| MuJoCo 仿真 | 位于独立工作区 `~/quad_simulation_2027`（含 MuJoCo 3.1.1 动态库与 black_dog 模型） |
| `onnxruntime` | `pip3 install --user onnxruntime` |
| `pygame`（可选） | `sudo apt install python3-pygame`，用手柄时需要 |
| RKNN SDK（仅板端） | 需要 `rknn_api.h` 和 `librknnrt.so`，用于编译 `inference_rknn_node` |

> 注意：`pip install onnxruntime` 可能把 numpy 升到 2.x，导致系统 `cv2` 失效。
> 若出现，执行 `pip3 install --user "numpy<2"`（本机验证版本 1.26.4）。

---

## 编译

```bash
./scripts/build.sh
source install/setup.bash
```

`scripts/build.sh` 已处理本机 conda 对 `PATH` / `LD_LIBRARY_PATH` 的污染，请勿直接 `colcon build`。

仿真位于独立工作区 `~/quad_simulation_2027`。需先完成本工作区编译，再单独编译仿真工作区：

```bash
~/quad_simulation_2027/build.sh
source ~/quad_simulation_2027/install/setup.bash
```

仿真工作区的 `build.sh` 会自动 source 本工作区的 `install/setup.bash` 以获取
`robot_interfaces` 依赖。

---

## 运行仿真

编译后需要 source 两个工作区：

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
source ~/quad_simulation_2027/install/setup.bash
```

仿真节点和控制栈分开启动，需要两个终端。

终端 1：启动 MuJoCo 仿真

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
source ~/quad_simulation_2027/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 launch simulate simulate.launch.py
```

终端 2：启动控制栈（默认不含实机电机节点）

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
source ~/quad_simulation_2027/install/setup.bash
export ROS_DOMAIN_ID=42

# 默认：手柄控制（需要 pygame）
ros2 launch robot_bringup robot_launch.py

# 没有手柄 / 没装 pygame
ros2 launch robot_bringup robot_launch.py enable_joystick:=false
```

控制栈默认使用 PC 推理：

```text
enable_pc_inference   = true
enable_rknn_inference = false
enable_imu            = false
```

> 未安装 pygame 时，手柄节点会**自动跳过**并在日志里提示一行，其它节点正常运行。

### 运行实机

实机同样先 `source` 本工作区，然后启动电机节点；必须关闭仿真桥，并
使用板端 RKNN 推理：

```bash
export ROS_DOMAIN_ID=0

ros2 launch robot_bringup robot_launch.py \
  enable_imu:=true \
  enable_joint_motors:=true \
  enable_sim_bridge:=false \
  enable_pc_inference:=false \
  enable_rknn_inference:=true
```

`joint_motors_node` 通过 UDP 与电机板通信，日志默认写入
`~/.ros/joint_motors_log.csv`。

使用 Unitree M8010-6 四路 RS485 驱动时改用：

```bash
ros2 launch robot_bringup robot_launch.py \
  enable_imu:=true \
  enable_joint_motors_m8010:=true \
  enable_sim_bridge:=false \
  enable_pc_inference:=false \
  enable_rknn_inference:=true
```

串口与波特率等参数默认值写在节点代码中（可用 ROS 参数覆盖），说明见 `src/robot_bridges/hardware_bridge/joint_motors_m8010/README.md`。

`imu_node` 通过 `/dev/ttyUSB0` 读取 HiPNUC IMU，默认波特率 `921600`。
如果提示串口权限不足，需要把用户加入 `dialout` 组后重新登录。

> 仿真时不要启用 `enable_imu`，因为 MuJoCo 也会发布
> `/quad/test_estm_state`，两个发布者会混在一起。

> `inference_pc` 和 `inference_rknn` 互斥，不能同时为 `true`。
> 板端需要安装 RKNN SDK（`rknn_api.h`、`librknnrt.so`）才能编译
> `inference_rknn_node`。

> ⚠️ **实机与仿真禁止共用同一个 `ROS_DOMAIN_ID`**。仿真统一使用：
> ```bash
> export ROS_DOMAIN_ID=42
> ```
> 实机使用默认 `0`。否则两边会看到同一批话题：手柄指令会同时驱动真机，
> 编码器数据也会混在一起。

### 手柄按键序列（进入 RL 步态）

```
STOP
  --LT + START（ENABLE）-->  PASSIVE
  --LB + A（UP_DOWN）----->  FIXED_DOWN
  --LB + A（UP_DOWN）----->  FIXED_STAND
  --LB + X（ENTER_RL）---->  RL_MOVE
```

策略切换：`RB + 十字键上/下/左/右` = TROT / CREEP / UPSTAIR / KNEEL
急停：`LB + B`（DAMPING）

> 板端 `inference_rknn` 当前只包含 `RL_TROT` 的 `policy.rknn`，
> 在板端运行时不要切换其它策略。

### 启动参数

`robot_bringup/robot_launch.py`：

| 参数 | 默认 | 说明 |
|---|---|---|
| `enable_joystick` | `true` | 没装 pygame 或无人值守时设 `false` |
| `enable_sim_bridge` | `true` | 实机运行时必须设 `false` |
| `enable_joint_motors` | `false` | 实机运行时设 `true` |
| `enable_imu` | `false` | 实机运行时设 `true`；仿真时必须保持 `false` |
| `enable_pc_inference` | `true` | 启动 PC ONNX 推理；板端运行时设 `false` |
| `enable_rknn_inference` | `false` | 启动板端 RKNN 推理；板端运行时设 `true` |
| `policy_path` | 空 | 空 = 包内 `models/policy.onnx`；可临时指定其它模型 |

`simulate/simulate.launch.py`：

| 参数 | 默认 | 说明 |
|---|---|---|
| `start_keyframe` | `lying` | MuJoCo 起始位形，可选 `lying` / `stand` |
| `start_paused` | `false` | 设 `true` 时启动后暂停，等按键开始 |

---

## 单独运行节点

```bash
ros2 run posture_controller pos_control_node
ros2 run rl_controller rl_control_node
ros2 run sim_bridge joint_control_node
ros2 run joint_motors joint_motors_node
ros2 run imu imu_node
ros2 run imu imu_listener
ros2 run inference_pc policy_runner_pc
ros2 run state_machine state_machine
ros2 run joystick_command joystick_handler_node

# 仅板端（需要 RKNN SDK）
ros2 run inference_rknn inference_rknn_node
```

---

## 已知问题

1. `hardware_bridge/joint_motors` 和 `hardware_bridge/imu` 已迁移；零位标定和急停链路尚未接入，实机完整运行仍需完善
2. `inference_rknn` 已迁移 RL_TROT 的 `policy.rknn`；当前 x86 机器没有 RKNN SDK，节点未编译，需在板端安装 SDK 后验证
3. `task_manager` / 导航 / 感知 / 机械臂均未迁入
4. pygame 未安装时手柄节点不可用
5. 目前只对 TROT 策略做了参数对齐，CREEP / UPSTAIR 未验证

---

## 协作

见 **[CONTRIBUTING.md](CONTRIBUTING.md)**。
