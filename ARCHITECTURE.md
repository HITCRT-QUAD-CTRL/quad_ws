# quad_ws 架构与进度说明

> 最后更新：2026-12-09
> 适用对象：接手本工作区的队友 / 后续维护者

---

## 1. 这是什么

四足机器人（black_dog）的 ROS 2 工作区，目标是：

1. 按**职责分层**组织代码：契约 / 公共 / 控制 / 驱动 / 决策 / 装配
2. 让**仿真（MuJoCo）和实机**共用同一套上层代码，切换时只换硬件层
3. 为 **HIMLoco 强化学习策略**的仿真验证与实机部署提供统一接口

旧的完整工程（含任务赛、导航、机械臂）保留在
`/home/miracle/quad_src_black/quad_src_black-dev`，本工作区是按需逐个迁移过来的。

---

## 2. 目录结构（当前实际）

```
quad_ws/
├── README.md                 # 快速开始
├── CONTRIBUTING.md           # 协作约定
├── ARCHITECTURE.md           # 本文件
├── scripts/build.sh          # 统一编译入口（处理 conda 环境）
└── src/
    ├── robot_interfaces/          ✅ 消息契约（7 个 msg）
    ├── robot_common/              ✅ 共享头文件（FSM/插值/滤波/互斥）
    ├── controllers/
    │   ├── posture_controller/    ✅ 位置 / 姿态控制
    │   ├── rl_controller/         ✅ 观测组装 + 动作解算
    │   ├── inference_pc/          ✅ PC 端 ONNX 推理
    │   └── inference_rknn/        🚧 板端 RKNN 推理（RL_TROT）
    ├── robot_bridges/
    │   ├── sim_bridge/            ✅ 仿真桥：位置指令 → 力矩
    │   └── hardware_bridge/
    │       ├── joint_motors/      🚧 实机电机 UDP 节点
    │       ├── joint_motors_im6014/ 🚧 实机 IM6014 单串口电机节点
    │       ├── joint_motors_m8010/  🚧 实机 M8010-6 四路 RS485 电机节点
    │       └── imu/               🚧 实机 IMU 串口节点
    ├── commands/
    │   ├── joystick_command/      ✅ 手柄输入与事件映射
    │   └── state_machine/         ✅ 底层运动状态机
    └── robot_bringup/             ✅ 配置与启动
```

MuJoCo 仿真已拆分为与 `quad_ws/` 同级的独立工作区：

```
quad_simulation_2027/
├── build.sh                    # 编译入口（自动 source quad_ws/install）
└── src/
    ├── simulate/               ✅ simulate 包
    ├── config/
    ├── launch/
    ├── models/                 ✅ black_dog 模型
    └── utils/
```

**尚未创建**（计划中）：

```
    ├── navigation/lidar_nav_cpp/       ⬜ 雷达导航
    ├── perception/aruco/               ⬜ 二维码识别
    └── manipulator/*                   ⬜ 机械臂
```

---

## 3. 分层架构

| 层 | 包 | 只做一件事 |
|---|---|---|
| 契约 | `robot_interfaces` | 定义消息 |
| 公共 | `robot_common` | 共享枚举与工具头文件 |
| 控制 | `posture_controller`、`rl_controller`、`inference_pc` / `inference_rknn` | 状态/策略 → 关节指令 |
| 驱动 | `sim_bridge`（仿真） / `hardware_bridge/joint_motors`、`imu`（实机） | 关节指令 → 力矩 / 电机 / IMU |
| 决策 | `joystick_command`、`state_machine` | 输入 → 事件 → 状态 |
| 装配 | `robot_bringup` | 参数与启动组合 |

> `robot_bridges/` 是"关节指令 ↔ 力矩/电机"的桥接层：仿真用 `sim_bridge`，实机用 `hardware_bridge/joint_motors`。

**核心解耦点**：`/quad/joint_cmd`（上）与 `/quad/encoder`（下）。
上层控制不知道自己在跟实机还是仿真打交道，切换只发生在这两个话题之间。

---

## 4. 数据流

### 4.1 手动 / RL 控制链路

```
joystick_command
  ├─ /quad/js_pub        (robot_interfaces/Joystick)
  ├─ /quad/cmd_evt       (std_msgs/Int8)
  └─ /quad/cmd_vel       (geometry_msgs/Twist)
        │
        ▼
state_machine
  ├─ /quad/high_command  (robot_interfaces/HighCommands)
  └─ /quad/state_array   (std_msgs/Int8MultiArray)
        │
        ├──► posture_controller ──┐
        │                         │
        └──► rl_controller ───────┤
              │  /quad/obs_data (270)
              │  /quad/quad_output (12)
              ▼
          /quad/joint_cmd (robot_interfaces/JointCmd)
              │
              ├──► sim_bridge ──/quad/joint_torques──► MuJoCo (../quad_simulation_2027)
              └──► hardware_bridge/joint_motors（实机电机）
```

### 4.2 反馈链路

```
MuJoCo / 电机
  ├─ /quad/encoder          (robot_interfaces/Encoder: qpos, qvel)  500 Hz（仿真）
  ├─ /quad/test_estm_state  (robot_interfaces/State: 四元数、角速度、位置)
  └─ /quad/imu              (sensor_msgs/Imu，仿真用)

实机 IMU 由 `imu_node` 从串口读取，发布 `/quad/test_estm_state`。
```

---

## 5. 话题契约

| 话题 | 类型 | 发布者 | 订阅者 |
|---|---|---|---|
| `/quad/js_pub` | `robot_interfaces/msg/Joystick` | `joystick_input_node` | `joystick_handler_node` |
| `/quad/cmd_evt` | `std_msgs/msg/Int8` | `joystick_handler_node` | `state_machine` |
| `/quad/cmd_vel` | `geometry_msgs/msg/Twist` | `joystick_handler_node` | `state_machine`、`posture_controller` |
| `/quad/state_array` | `std_msgs/msg/Int8MultiArray` | `state_machine` | `joystick_handler_node` |
| `/quad/high_command` | `robot_interfaces/msg/HighCommands` | `state_machine` | `posture_controller`、`rl_controller` |
| `/quad/obs_data` | `std_msgs/msg/Float32MultiArray`（270） | `rl_controller` | `policy_runner_pc` / `inference_rknn_node` |
| `/quad/quad_output` | `std_msgs/msg/Float32MultiArray`（12） | `policy_runner_pc` / `inference_rknn_node` | `rl_controller` |
| `/quad/inference_time` | `std_msgs/msg/Float64` | `policy_runner_pc` / `inference_rknn_node` | 监控 |
| `/quad/policy_select` | `std_msgs/msg/Int8` | `rl_controller` | `policy_runner_pc`（预留） |
| `/quad/joint_cmd` | `robot_interfaces/msg/JointCmd` | posture / rl | `sim_bridge` / `joint_motors` |
| `/quad/joint_torques` | `robot_interfaces/msg/Torque` | `sim_bridge` | MuJoCo |
| `/quad/encoder` | `robot_interfaces/msg/Encoder` | MuJoCo / `joint_motors` | 各控制器 |
| `/quad/test_estm_state` | `robot_interfaces/msg/State` | MuJoCo / `imu_node` | `rl_controller` |

> 约定：话题名、节点名、参数键保持 `/quad` 前缀不变，只替换消息类型前缀。

**消息清单（7 个）**：`Encoder`、`State`、`Torque`、`Quadimu`、`HighCommands`、`Joystick`、`JointCmd`。

已移除（需要时从旧工程取回）：`Action`、`Claw`、`MotorState`、`QrResult`、`StateCommand`。

---

## 6. 已完成的部分

### 6.1 `robot_interfaces`

- 7 个 msg，`msg/` 标准布局，`srv/`、`action/` 预留

### 6.2 `robot_common`

- `FSM.h`（`State_e` / `Control_Mode_e` / `Policy_e`）
- `InterPolate.hpp`、`LowPassFilter.hpp`、`Mutex.hpp`
- 通过 `ament_export_include_directories` 导出

### 6.3 `controllers/posture_controller`

- 节点 / 可执行：`pos_control_node`
- 发布 `/quad/joint_cmd` @ 200 Hz（**RL_MOVE 状态下不发布**，把控制权交给 `rl_controller`）
- 站姿使用 HIMLoco 默认站姿（对应模型 `stand` 关键帧）

### 6.4 `controllers/rl_controller`

- 节点 / 可执行：`rl_control_node`
- 观测 45 × 6 = 270 维，50 Hz
- 参数全部走 ROS 参数（不再硬编码）
- 启动时不预填充观测历史，攒满 6 帧真实观测后才发布

### 6.5 `controllers/inference_pc`

- 节点 / 可执行：`policy_runner_pc`（PC 端；板端对应 `inference_rknn_node`）
- 后端：ONNX Runtime（CPU）
- 输入 270 / 输出 12，由 `/quad/obs_data` 驱动
- 模型：`models/policy.onnx`（随包安装到 share）

### 6.6 `controllers/inference_rknn`

- 节点 / 可执行：`inference_rknn_node`
- 后端：Rockchip RKNN，固定加载 `models/policy.rknn`（RL_TROT）
- 输入 270 / 输出 12，由 `/quad/obs_data` 驱动
- 不订阅 `/quad/policy_select`，当前只支持 TROT
- 仅板端可编译：需要 `rknn_api.h` / `librknnrt.so`
- 与 `inference_pc` 互斥，由 `robot_launch.py` 的开关控制

### 6.7 `robot_bridges/sim_bridge`

- 节点 / 可执行：`joint_control_node`
- 参数：`kp_scale=2000`、`kd_scale=1/3`、`torque_limit=33.5`、`damping_kd=3.0`、`control_rate_hz=500`
- **仅用于仿真**，实机会和电机板内部 PD 冲突

### 6.8 `robot_bridges/hardware_bridge/joint_motors`

- 包 / 可执行：`joint_motors` / `joint_motors_node`
- 发布 `/quad/encoder`，订阅 `/quad/joint_cmd`
- UDP：本地 `1234` → `192.168.10.3:5001`
- 参数：`log_file`（默认 `~/.ros/joint_motors_log.csv`）
- **与 `sim_bridge` 互斥**：仿真时不要启动；实机启动时设 `enable_sim_bridge:=false`

### 6.8.1 `robot_bridges/hardware_bridge/joint_motors_m8010`

- 包 / 可执行：`joint_motors_m8010` / `joint_motors_m8010_node`
- 发布 `/quad/encoder`，订阅 `/quad/joint_cmd`（`robot_interfaces/msg/*`）
- 硬件：USB 转 4 路 RS485，每路 3 个 Unitree GO-M8010-6（电机 ID 0/1/2），4 个串口通道各一个通讯线程
- 物理通道与逻辑关节顺序一致：`0=FL, 1=FR, 2=RL, 3=RR`
- 参数：`serial_ports`、`baud_rate`（默认 4000000）、`leg_loop_sleep_ms`
- 参数默认值内置节点代码（可用 ROS 参数覆盖）；启动开关 `enable_joint_motors_m8010:=true`
- **机械常数（减速比/方向/零点）暂沿用白狗标定值，需黑狗实机重新标定**
- 与 `joint_motors`、`joint_motors_im6014` 互斥

### 6.9 `robot_bridges/hardware_bridge/imu`

- 包 / 可执行：`imu` / `imu_node`，调试节点 `imu_listener`
- 串口：默认 `/dev/ttyUSB0`，波特率 `921600`
- 发布 `/quad/test_estm_state`（`robot_interfaces/msg/State`）
- 参数：`serial_port`、`baud_rate`、`frame_id`、`imu_topic`
- **仿真时不要启动**：MuJoCo 也会发布 `/quad/test_estm_state`
- 实机启动时设 `enable_imu:=true`；串口权限需要 `dialout` 组

### 6.10 `commands/joystick_command`

- 可执行：`joystick_input_node`（pygame）、`joystick_handler_node`

### 6.11 `commands/state_machine`

- 可执行：`state_machine`
- 状态：STOP / PASSIVE / FIXED_DOWN / FIXED_STAND / FREE_STAND / RL_MOVE / JUMP / STRIDE / SMALL_JUMP / KNEEL_CRAWL
- 策略：TROT / CREEP / UPSTAIR / KNEEL_CRAWL
- `high_command` @ 50 Hz，`state_array` @ 20 Hz
- 已移除 `StateCommand`（task_manager 未接入）

### 6.12 `robot_bringup`

- `launch/robot_launch.py`：控制器 + 推理（PC/RKNN 互斥开关）+ 状态机 + 可选 `sim_bridge` / `joint_motors` / `imu`
- MuJoCo 不再由本 launch 启动，改用 `simulate` 包单独启动
- `config/{posture,rl,sim_bridge}.yaml`

### 6.13 `simulation`（MuJoCo 仿真，独立工作区）

- 位于与 `quad_ws` 同级的独立工作区 `~/quad_simulation_2027/`，代码在 `src/` 下
- `simulate` 包：MuJoCo 物理步进 + ROS 2 桥接
- `models/black_dog`：HIMLoco 训练用模型（总质量 14.228 kg）
- 依赖 `robot_interfaces`，话题类型为 `robot_interfaces/msg/*`
- MuJoCo 3.1.1 动态库随包提供（`simulate/lib/libmujoco.so.3.1.1`）
- 需先编译 `quad_ws`，再在 `quad_simulation_2027` 中运行 `./build.sh` 单独构建；运行仿真时需 source 两个工作区

### 已验证的实测结果

| 检查 | 结果 |
|---|---|
| 全量编译 | 通过；`inference_rknn` 无 RKNN SDK 时仅安装模型与配置 |
| `/quad/obs_data` | 50 Hz，270 维 |
| `/quad/joint_cmd`（RL 接管） | 50 Hz |
| `/quad/joint_torques` | 500 Hz |
| `policy.onnx` 与 TorchScript 数值差 | 3.34e-06 |
| 单次推理耗时 | 0.152 ms |
| MuJoCo 零指令 6 秒漂移 | 0.013 m |
| MuJoCo `vx=0.3` 实测 | 0.27 m/s |
| 站立高度 z | 0.23–0.28 m（与 HIMLoco sim2sim 一致） |

---

## 7. 与 HIMLoco 的对齐

| 项 | HIMLoco | 本工作区 | 状态 |
|---|---|---|---|
| 单步观测 / 历史 / 输入 | 45 / 6 / 270 | 同 | ✅ |
| 观测顺序 | cmd, ang_vel, gravity, dof_pos, dof_vel, action | 同 | ✅ |
| `obs_scales` | 2.0 / 0.25 / 1.0 / 0.05 | 同 | ✅ |
| `clip_obs` / `clip_action` | 100 / 100 | 同 | ✅ |
| `action_scale` | 0.25 | 0.25 | ✅ |
| `hip_reduction` | 1.0 | 1.0 | ✅ |
| 默认角 FL/FR | 0 / −0.845 / 1.497 | 同 | ✅ |
| 默认角 RL/RR | 0 / −0.910 / 1.469 | 同 | ✅ |
| 控制频率 | 50 Hz | 50 Hz | ✅ |
| 命令缩放 | 策略内 ×[2, 2, 0.25] | 不再额外缩放 | ✅ |
| PD | kp 40 / kd 1.0 / 33.5 Nm | 0.02×2000 / 3.0÷3 / 33.5 | ✅ |
| 关节顺序 | FL, FR, RL, RR × (hip, thigh, calf) | 同 | ✅ |
| 仿真模型 | `black_dog.xml` 14.228 kg | 同 | ✅ |
| 策略格式 | TorchScript 270→12 | 转 ONNX | ✅ |

**未验证**：CREEP / UPSTAIR / KNEEL 三种策略只保留了参数位，未做行为验证。

---

## 8. 还没做的部分

| 步 | 内容 | 说明 |
|---|---|---|
| 11 | 空目录占位 | `lidar_nav_cpp`、`aruco`、`manipulator/*` 只放 README |
| 12 | `controllers/inference_rknn` | 已迁移 RL_TROT 的 `policy.rknn`；板端 RKNN SDK 编译与实机验证待做 |
| 13 | `robot_bridges/hardware_bridge` 实现 | `joint_motors` 和 `imu` 节点已迁入；零位标定、限幅、急停待完善 |
| 14 | 任务/导航/感知/机械臂 | 从旧工程迁入 |

**已知问题**

1. `hardware_bridge/joint_motors` 和 `hardware_bridge/imu` 已迁移；零位标定和急停链路尚未接入，实机完整运行仍需完善
2. `inference_rknn` 已迁移 RL_TROT 的 `policy.rknn`；当前 x86 机器没有 RKNN SDK，节点未编译，需在板端安装 SDK 后验证
3. pygame 未安装时手柄节点不可用
4. 本机 conda 会污染编译环境，必须用 `scripts/build.sh`
5. CREEP / UPSTAIR / KNEEL 策略未验证

---

## 9. 编译与运行

### 9.1 编译

```bash
./scripts/build.sh
source install/setup.bash

# 主工作区编译完成后，再编译独立的仿真工作区
~/quad_simulation_2027/build.sh
source ~/quad_simulation_2027/install/setup.bash
```

### 9.2 运行仿真

仿真节点与控制栈分开启动，需要两个终端，均需 source 两个工作区。

终端 1：MuJoCo

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
source ~/quad_simulation_2027/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 launch simulate simulate.launch.py
```

终端 2：控制栈

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
source ~/quad_simulation_2027/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 launch robot_bringup robot_launch.py
```

不用手柄时加 `enable_joystick:=false`。`robot_launch.py` 默认
`enable_sim_bridge:=true`、`enable_joint_motors:=false`、
`enable_imu:=false`、`enable_pc_inference:=true`、
`enable_rknn_inference:=false`。

### 9.3 运行实机

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
export ROS_DOMAIN_ID=0

ros2 launch robot_bringup robot_launch.py \
  enable_imu:=true \
  enable_joint_motors:=true \
  enable_sim_bridge:=false \
  enable_pc_inference:=false \
  enable_rknn_inference:=true
```

`joint_motors_node` 通过 UDP 与电机板通信，日志默认写入
`~/.ros/joint_motors_log.csv`。`imu_node` 通过 `/dev/ttyUSB0` 读取
HiPNUC IMU，默认波特率 `921600`；串口权限不足时需要把用户加入
`dialout` 组。`inference_pc` 与 `inference_rknn` 互斥，不能同时启动；
板端需要 RKNN SDK 才能编译 `inference_rknn_node`。

### 9.4 手柄按键序列

```
STOP
  --LT + START（ENABLE）-->  PASSIVE
  --LB + A（UP_DOWN）----->  FIXED_DOWN
  --LB + A（UP_DOWN）----->  FIXED_STAND
  --LB + X（ENTER_RL）---->  RL_MOVE
```

策略切换：`RB + 十字键`；急停：`LB + B`。

> 板端 `inference_rknn` 当前只包含 `RL_TROT` 的 `policy.rknn`，
> 在板端运行时不要切换其它策略。

### 9.5 常用检查

```bash
ros2 topic hz /quad/obs_data
ros2 topic hz /quad/quad_output
ros2 topic hz /quad/inference_time
ros2 topic hz /quad/test_estm_state
ros2 topic hz /quad/joint_torques
ros2 param get /quad/rl_control_node hip_reduction
ros2 param get /quad/joint_control_node torque_limit
ros2 interface show robot_interfaces/msg/JointCmd
```

---

## 10. 给接手的人

1. 先读第 4 节数据流，再对照第 5 节话题表
2. 改参数优先改 `robot_bringup/config/*.yaml`，不要改代码默认值
3. 判断改动属于哪一层：
   - 姿态/PD → `posture_controller` / `rl_controller`
   - 状态跳转 → `commands/state_machine`
   - 关节换算 → `sim_bridge` / `hardware_bridge`
   - 策略/观测 → `rl_controller` + `inference_pc`
4. **不要改话题名和节点名**，会破坏 launch、录制脚本和已有数据
5. 改 `robot_interfaces` 前先看 `CONTRIBUTING.md`

---

## 11. 变更记录

| 日期 | 内容 |
|---|---|
| 2026-12-02 | 完成接口包、公共头、位置控制、RL 控制、仿真桥、手柄、状态机 |
| 2026-12-04 | 新增 `inference_pc`（ONNX 推理），导出并验证 `policy.onnx` |
| 2026-12-05 | 新增 `robot_bringup`，MuJoCo 闭环跑通（站立 + 速度跟踪） |
| 2026-12-05 | `ctrl_sim` 消息类型同步完成 |
| 2026-12-06 | 移除 `rl_command_source`（改用手柄）；精简消息接口（12 → 7）；新增 README/CONTRIBUTING/build.sh |
| 2026-12-07 | 仿真包并入本仓库 `src/simulation/`；文档改为单工作区编译与运行 |
| 2026-12-08 | 新增 `hardware_bridge/joint_motors` 实机电机节点；仿真改为独立终端启动；更新 black_dog 模型（默认 `lying`） |
| 2026-12-09 | 新增 `inference_rknn`（RL_TROT `policy.rknn`）；`robot_launch.py` 增加 PC/RKNN 推理互斥开关 |
| 2026-12-09 | 新增 `hardware_bridge/imu` 串口节点；`robot_launch.py` 增加 `enable_imu` 开关 |
| 2026-12-16 | 将仿真拆分为与 `quad_ws` 同级的独立工作区 `quad_simulation_2027`，新增独立 `build.sh` |
