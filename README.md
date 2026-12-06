# quad_ws

四足机器人（black_dog）的 ROS 2 工作区：手柄 / 状态机 / 位置控制 / 强化学习策略推理 / MuJoCo 仿真。

> 架构细节、话题契约、已完成与未完成项见 **[ARCHITECTURE.md](ARCHITECTURE.md)**。
> 推理格式说明（Torch vs ONNX）见 **[docs/inference_torch_vs_onnx.md](docs/inference_torch_vs_onnx.md)**。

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
| `joystick_command` | ✅（需 pygame） |
| `state_machine` | ✅ |
| `robot_bringup` | ✅ |
| 实机驱动（`unitree_motor` / `hipnuc_imu`） | ⬜ |
| 板端 RKNN 推理 | ⬜ |
| 任务管理 / 导航 / 感知 / 机械臂 | ⬜ |

---

## 依赖

| 依赖 | 说明 |
|---|---|
| ROS 2 Humble | |
| MuJoCo 仿真 | 独立工作区 `~/ctrl_sim/mujoco_simulate_node` |
| `onnxruntime` | `pip3 install --user onnxruntime` |
| `pygame`（可选） | `sudo apt install python3-pygame`，用手柄时需要 |

> 注意：`pip install onnxruntime` 可能把 numpy 升到 2.x，导致系统 `cv2` 失效。
> 若出现，执行 `pip3 install --user "numpy<2"`（本机验证版本 1.26.4）。

---

## 编译

```bash
./scripts/build.sh
source install/setup.bash
```

`scripts/build.sh` 已处理本机 conda 对 `PATH` / `LD_LIBRARY_PATH` 的污染，请勿直接 `colcon build`。

---

## 运行仿真

先编译并 source 两个工作区（**顺序不能反**）：

```bash
source /opt/ros/humble/setup.bash
source ~/quad_ws/install/setup.bash
source ~/ctrl_sim/mujoco_simulate_node/install/setup.bash
```

启动：

```bash
# 默认：手柄控制（需要 pygame）
ros2 launch robot_bringup sim.launch.py

# 没有手柄 / 没装 pygame
ros2 launch robot_bringup sim.launch.py enable_joystick:=false
```

> 未安装 pygame 时，手柄节点会**自动跳过**并在日志里提示一行，其它节点正常运行。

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

### 启动参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `start_keyframe` | `home` | MuJoCo 起始位形，RL 测试必须用 `home`；测起立可设 `lying` |
| `start_sim` | `true` | 设 `false` 只起控制栈（仿真分机运行时用） |
| `enable_joystick` | `true` | 没装 pygame 或无人值守时设 `false` |
| `enable_sim_bridge` | `true` | 只起控制栈时设 `false`，避免仿真桥介入 |
| `policy_path` | 空 | 空 = 包内 `models/policy.onnx`；可临时指定其它模型 |

---

## 单独运行节点

```bash
ros2 run posture_controller pos_control_node
ros2 run rl_controller rl_control_node
ros2 run sim_bridge joint_control_node
ros2 run inference_pc policy_runner_pc
ros2 run state_machine state_machine
ros2 run joystick_command joystick_handler_node
```

---

## 已知问题

1. `unitree_motor`、`hipnuc_imu` 只有 README，实机无法运行
2. RKNN 板端推理节点未创建
3. `task_manager` / 导航 / 感知 / 机械臂均未迁入
4. pygame 未安装时手柄节点不可用
5. 目前只对 TROT 策略做了参数对齐，CREEP / UPSTAIR 未验证
6. `ctrl_sim` 是独立工作区，每次需先 source `quad_ws`

---

## 协作

见 **[CONTRIBUTING.md](CONTRIBUTING.md)**。
