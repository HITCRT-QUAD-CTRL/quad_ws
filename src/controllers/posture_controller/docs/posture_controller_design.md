# posture_controller 详解与动作设计指南

> 适用代码：`src/controllers/posture_controller`
> 依赖：`robot_common`（`FSM.h` / `InterPolate.hpp` / `Mutex.hpp`）、`robot_interfaces`（`JointCmd` / `HighCommands` / `Encoder`）、`geometry_msgs/Twist`

---

## 目录

- [1. 包的整体结构](#1-包的整体结构)
- [2. `pd_type.hpp`：底层类型与 PD 参数表](#2-pd_typehpp底层类型与-pd-参数表)
- [3. `unified_action_controller.hpp`：接口与数据模型](#3-unified_action_controllerhpp接口与数据模型)
- [4. `unified_action_controller.cpp`：逐个函数](#4-unified_action_controllercpp逐个函数)
- [5. `pos_control_node.h`：成员变量分组](#5-pos_control_nodeh成员变量分组)
- [6. `pos_control_node.cpp`：逐个函数](#6-pos_control_nodecpp逐个函数)
- [7. 整体工作流程](#7-整体工作流程)
- [8. 现有三个动作的详细设计](#8-现有三个动作的详细设计)
- [9. 如何设计并实现一个新动作](#9-如何设计并实现一个新动作)
- [10. 经验法则与检查清单](#10-经验法则与检查清单)
- [11. 已知问题与注意事项](#11-已知问题与注意事项)
- [12. 进阶扩展方向](#12-进阶扩展方向)

---

## 1. 包的整体结构

```text
src/controllers/posture_controller/
├── include/posture_controller/
│   ├── pd_type.hpp                   # 关节索引 / PD 参数表
│   ├── unified_action_controller.hpp # 分阶段动作播放器（声明）
│   └── pos_control_node.h            # ROS2 节点（声明）
├── src/
│   ├── unified_action_controller.cpp # 动作相位表实现 + 12 维目标姿态常量
│   └── pos_control_node.cpp          # 节点实现：状态机 + 200 Hz 控制循环
├── docs/
│   └── posture_controller_design.md  # 本文档
└── CMakeLists.txt                    # 生成单一可执行文件 pos_control_node
```

`CMakeLists.txt` 将 `pos_control_node.cpp` 与 `unified_action_controller.cpp` 编进同一个可执行文件 `pos_control_node`。

---

## 2. `pd_type.hpp`：底层类型与 PD 参数表

该头文件没有函数，只有三个类型/表，但它是整个控制的“单位系统”。

| 内容 | 作用 |
|---|---|
| `enum JointIndex { HIP=0, THIGH=1, CALF=2, JOINT_NUM=3 }` | 定义单腿三个关节的顺序：髋（横滚/外摆）、大腿、小腿。代码中用它索引 PD 表和 12 维数组。 |
| `struct PDParam { double kp; double kd; }` | 一个关节的 PD 增益对。 |
| `enum PDProfile { PD_SOFT, PD_NORMAL, PD_STIFF, PD_JUMP, PD_NUM }` | 4 组“预设刚度”，动作的每个相位可指定使用哪一组。 |
| `static const PDParam PD_TABLE[PD_NUM][JOINT_NUM]` | 数值表，行 = 预设，列 = 关节。 |

### PD_TABLE 数值

| 预设 | HIP (kp, kd) | THIGH (kp, kd) | CALF (kp, kd) | 工程用途 |
|---|---|---|---|---|
| `PD_SOFT` | 0.012, 6.3 | 0.012, 6.3 | 0.012, 6.0 | 触地、落地、收尾——软且阻尼大，吸收冲击 |
| `PD_NORMAL` | 0.03, 2.3 | 0.03, 2.3 | 0.03, 2.3 | 绝大多数过渡 |
| `PD_STIFF` | 0.012, 0.9 | 0.012, 0.9 | 0.012, 0.9 | **当前相位表未使用** |
| `PD_JUMP` | 0.1, 0.5 | 0.1, 0.5 | 0.1, 0.5 | 蹬伸/爆发——硬且阻尼小，出速度 |

> 这里是**力矩级 PD**，`kp` 在 0.01~0.1 量级，真正的放大倍数在下游 `sim_bridge` 的 `kp_scale_` 中。

---

## 3. `unified_action_controller.hpp`：接口与数据模型

核心抽象：**将“动作”表示为一串“相位（phase）”，用余弦插值在相位之间过渡**。

### 3.1 动作类型枚举

| 枚举 | 含义 | 对应 `FSM.h` 状态 |
|---|---|---|
| `ActionType::STRIDE_WALKING` | 跨步走 | `STRIDE`（跳沙坑） |
| `ActionType::JUMP_ADD` | 跳上台 + 青蛙翻 | `JUMP`（高墙） |
| `ActionType::SMALL_JUMP` | 小跳 | `SMALL_JUMP`（均匀跳桥） |

### 3.2 三个动作各自的内部状态枚举

仅用于相位命名与日志可读性：

- `StrideWalkingState`：`Init → Down1 → Up1 → Up12 → Middle → Reach → Buffer1 → Wait → Down2 → Up2 → Up22 → Still → Done → Stand`（14 个）
- `JumpState`：`Init → Down → Jump → Up → Wait1 → Bala → Down2 → Wait2 → Pre_Frog → Frog → Push → Stend → Stend1 → Stand → Done`（15 个）
- `SmallJumpState`：`Init → Prepare → Crouch → Jump → Air → Land → Recover → Still → Stand → Push → Push1 → Done`（12 个）

### 3.3 `struct ActionPhase`：相位表的一行

```cpp
struct ActionPhase {
    int state_id;                 // 相位对应的枚举名（仅用于调试/可读性）
    std::array<double, 12> target; // 该相位终点姿态（绝对关节角）
    double duration;              // 从上一相位过渡到 target 的时间（秒）
    PDProfile pd_id;              // 过渡期间使用的 PD 预设
};
```

**一个动作 = 一串 `ActionPhase`**。播放器只做一件事：按时间从 `phase_start_pos` 余弦插值到 `phase.target`，时间到就切下一行。

### 3.4 公开接口

| 函数 | 作用 |
|---|---|
| `UnifiedActionController()` | 构造函数，调用三个 `init_*_phases()` 填好相位表。 |
| `compute_action_cmd(action_type, current, t)` | **主入口**。按动作类型分派到对应 `compute_*_cmd`，返回本周期 12 个关节目标角。`current` 为“动作开始时的目标姿态”，`t` 为动作开始后经过的秒数。 |
| `get_current_state_id(action_type)` | 返回当前相位**下标**（不是 `state_id` 字段）。当前代码中**未被调用**。 |
| `get_current_pd(action_type, pd_out[6])` | 按当前相位 `pd_id` 从 `PD_TABLE` 取出 `[kp_hip, kp_thigh, kp_calf, kd_hip, kd_thigh, kd_calf]`。 |
| `reset_action(action_type)` | 清空该动作运行期数据（`initialized=false`），下次 `compute` 时以当前姿态重新锚定起点。 |
| `is_initialized(action_type)` | 查询是否已启动。当前代码中**未被调用**。 |

### 3.5 私有成员

- `init_stride_walking_phases()` / `init_jump_add_phases()` / `init_small_jump_phases()`：构建相位表。
- `compute_stride_walking_cmd` / `compute_jump_add_cmd` / `compute_small_jump_cmd`：三套同构的相位播放逻辑。
- `stride_target_*` / `jump_target_*` / `small_jump_target_*`：所有姿态常量，`static const std::array<double,12>`，格式为 `[leg0_hip, leg0_thigh, leg0_calf, leg1..., leg2..., leg3...]`。
- `struct ActionData`：每个动作独立的一份运行期状态。

```cpp
struct ActionData {
    std::vector<ActionPhase> phases;          // 相位表
    size_t current_phase = 0;                 // 当前相位下标
    size_t loop_count = 0;                    // 已执行次数（当前未使用）
    size_t max_loop = 7;                      // 期望循环次数（当前未使用）
    double phase_start_time = 0.0;            // 当前相位起始时刻
    std::array<double, 12> phase_start_pos{}; // 当前相位起始姿态
    bool initialized = false;                 // 是否已锚定起点
};
```

- `get_action_data(ActionType)`：`switch` 返回对应 `ActionData&`，有 `const` 与**非 `const`** 两个重载。

---

## 4. `unified_action_controller.cpp`：逐个函数

### `UnifiedActionController()`（第 9 行）

构造函数，只调用三个 `init_*_phases()`。

### `init_stride_walking_phases()`（第 16 行）

分配 14 个相位并逐行赋值，总时长约 **3.21 s**。要点：

- `Down1/Up1` 用 0.1 / 0.01 s 做“猛抬腿”，`Up1` 使用 `PD_JUMP`；
- `Buffer1`、`Done` 使用 `PD_SOFT` 放松吸冲击；
- `Init`、`Wait` 各 0.8 s，为上层决策/观察留窗口。

### `init_jump_add_phases()`（第 34 行）与注释版本（第 53–70 行）

当前启用版本总时长约 **5.75 s**；注释版本为调参前的旧时间表，保留作对照。

### `init_small_jump_phases()`（第 73 行）与注释版本（第 90–105 行）

分配 **12** 个相位，总时长约 **4.01 s**。要点：

- `Still`、`Stand` 各 0.8 s，`Push/Push1` 各 0.2 s；
- 最后一行 `Done` 的 target 复用 `small_jump_target_push1`；
- “连续跳 7 次”的循环逻辑在 `compute_small_jump_cmd` 中被注释掉。

### `compute_action_cmd()`（第 108 行）

纯分派器：三个 `case` 分别转给三个 `compute_*_cmd`，`default` 原样返回 `current`。本身不持有状态。

### `compute_stride_walking_cmd(current, t)`（第 126 行）：核心算法

三个 `compute_*` 完全同构，分三步：

**① 首次调用锚定**

```cpp
if (!data.initialized) {
    data.phase_start_pos = current;   // 从“动作开始时的目标姿态”出发
    data.phase_start_time = t;        // 时间基准对齐
    data.current_phase = 0;
    data.initialized = true;
}
```

**② 相位推进**

```cpp
if (tau >= phase.duration && phase.duration > 1e-6) {
    data.phase_start_time += phase.duration;          // 用“计划时间”累加，避免抖动漂移
    data.phase_start_pos = data.phases[prev].target;  // 从上一相位终点继续
    if (当前不是最后一个) ++data.current_phase;
}
```

- 每个控制周期**最多推进一个相位**（5 ms 远小于最短相位 0.01 s）；
- 到最后一相位（`Stand`）后**锁死不动**，动作不会自动结束，必须靠上层状态切换。

**③ 余弦插值输出**

```cpp
pos_des_cur[i] = cosineInterpolate(phase_start_pos[i], phase.target[i], phase.duration, tau);
```

`cosineInterpolate`（`robot_common/InterPolate.hpp`）为 `s = 0.5(1-cos(πt/T))`，`t>=T` 时强制 `s=1`，保证起止速度均为 0。

> 实现细节：`const auto& phase = data.phases[data.current_phase]` 在推进**之前**取引用，因此切换相位的那一个周期仍输出旧相位终点值（`tau` 已超过 `duration`，插值被钳到 1）。从“连续不突跳”角度是安全的，只是慢约 5 ms。

### `compute_jump_add_cmd()`（第 189 行）

同上，末相位判断使用 `JumpState::Done`，写法为“超过 Done 就钳到 Done”。

### `compute_small_jump_cmd()`（第 250 行）

同上。第 293–305 行为**被注释的循环逻辑**：到 `Done` 后 `loop_count++`，若 `< max_loop(7)` 则回到相位 0 并以当前姿态重新锚定，实现“连跳 7 次”。当前关闭，故只跳一次。

### `get_current_state_id()`（第 328 行）

`phases` 为空返回 `-1`，否则返回 `current_phase`（**下标**，不是 `state_id`）。未使用。

### `get_current_pd()`（第 334 行）

从当前相位 `pd_id` 查 `PD_TABLE`，按 `HIP/THIGH/CALF` 摆成 6 元数组。**注意**：若 `phases` 为空或 `current_phase` 越界，函数直接 `return` 而不写 `pd_out`，调用方会拿到未初始化值。

### `reset_action()`（第 353 行）

清 `initialized` / `current_phase` / `phase_start_time` / `phase_start_pos`。不清 `loop_count`，也不清 `phases`（相位表是常量）。

### `is_initialized()`（第 364 行）

直接返回 `data.initialized`。未使用。

### `get_action_data()` 两个重载（第 370、384 行）

`switch` 到三个成员之一，`default` 回退到 `stride_walking_data_`。

### 第 398–857 行：姿态常量

绝大多数是数据。理解要点：

- 每条腿 3 个数：`[hip_roll, thigh_pitch, calf]`；
- 四腿顺序为 **FL, FR, RL, RR**，与 `pos_control_node` 中 `3*l+j` 一致；
- 同名常量出现多次时（如 `small_jump_target_*`），只有第一份生效，其余被 `//` 注释，代表不同调参阶段（“15cm 全过程”、“最远距离”等）；
- `jump_target_stend/stend1/stand` 在 595–614 行也有注释的旧版本。

---

## 5. `pos_control_node.h`：成员变量分组

| 组 | 成员 | 含义 |
|---|---|---|
| **状态** | `current_mode_` | 遗留变量，**从未使用** |
| | `current_policy_` | `TROT / CREEP / UPSTAIR / KNEEL_CRAWL_POLICY`，决定 `FIXED_STAND` 使用哪套站姿 |
| | `current_state_` | `State_e` 主状态 |
| **关节数据** | `pos_cur_[12]` | 编码器反馈（`/quad/encoder`） |
| | `pos_start_[12]` | 状态切换瞬间的目标角，作为平滑插值起点 |
| | `pos_des_cur_[12]` | 本周期发送给下位机的目标角（核心输出缓冲） |
| | `pos_start_arr` | 同上，`std::array` 版本，供 `compute_action_cmd` 使用 |
| **PD** | `pd_param_default_[6]` | 从 ROS 参数读入的默认 PD |
| | `pd_param_current_[6]` | 本周期实际生效的 PD |
| **姿态表** | `pos_stand_ / pos_down_ / pos_creep_ / pos_kneel_prepare_ / pos_kneel_crawl_` | 从 ROS 参数读入的 5 套 12 维姿态 |
| **跪姿爬行参数** | `kneel_prepare_duration_`、`kneel_gait_period_`、`kneel_thigh_amp_`、`kneel_trigger_vel_x_`、`kneel_rear_thigh_amp_scale_`、`kneel_rear_calf_lift_offset_`、`kneel_stop_blend_duration_` | 均可在 YAML 中修改 |
| **跪姿爬行状态** | `kneel_crawl_active_`、`kneel_stop_blending_`、`kneel_gait_start_time_`、`kneel_stop_blend_start_time_`、`kneel_stop_blend_start_pos_` | 爬行步态相位机 + 停止缓出起点 |
| **时间** | `action_start_time_` | **状态进入**时刻，`time_from_start` 基准 |
| | `last_time_` | 声明但**未使用** |
| **通信** | `joint_cmd_pub_`、`encoder_sub_`、`high_cmd_sub_`、`cmd_vel_sub_`、`timer_` | 1 发布 + 3 订阅 + 200 Hz 定时器 |
| **内嵌控制器** | `action_controller_` | `UnifiedActionController` 实例 |

---

## 6. `pos_control_node.cpp`：逐个函数

### 文件顶部常量（第 4–36 行）

5 套默认姿态兜底值：

| 常量 | 内容 |
|---|---|
| `POS_STAND` | 前腿 `-1.0 / 1.4`，后腿 `-0.8 / 1.4` |
| `POS_DOWN` | 全 0 |
| `POS_CREEP` | 全 `0.3 / -0.4 / 0.6` |
| `POS_KNEEL_PREPARE` | 全 `-0.1 / -1.1 / 0.7` |
| `POS_KNEEL_CRAWL_DEFAULT` | 全 `0 / -1.1 / 0.8` |

它们只是 `declare_parameter` 的默认值，实际值由 launch/YAML 覆盖。

### `PosControlNode::PosControlNode()`（第 38 行）

构造函数做 6 件事：

1. 建发布者 `/quad/joint_cmd`；
2. 建 3 个订阅：`/quad/encoder`、`/quad/high_command`、`/quad/cmd_vel`；
3. 建 **5 ms（200 Hz）** 墙钟定时器，回调 `update_pos_cmd`——唯一真正算控制的节拍；
4. 时间基准初始化 + `pos_cur_` 清零 + `current_state_ = STOP`；
5. 声明/读取**默认 PD 参数**（kp 0.03、kd 3.0），写入 `pd_param_default_` 并立即 `set_pd_from_array` 生效；
6. 声明/读取**5 套姿态 + 7 个跪姿爬行参数**。

### `encoder_callback(msg)`（第 111 行）

把 `/quad/encoder` 的 `qpos[12]` 拷进 `pos_cur_`。纯缓存，不滤波、不加锁。

### `high_command_callback(msg)`（第 118 行）

**唯一的命令入口**，逻辑为“只在变化时动作”：

```cpp
State_e parsed = current_state_;
if (try_parse_state(msg->command, parsed) && parsed != current_state_) {
    current_state_ = parsed;  need_transition = true;
}
// policy 同理
if (need_transition) reset_action_transition();
```

状态机以 50 Hz 持续发送同样的 `high_command`，这里靠“值没变就不 reset”避免每 20 ms 把动作打回第一相位。

### `cmd_vel_callback(msg)`（第 139 行）

只做 `target_velocity_ = *msg`。**仅用于跪姿爬行的启动/停止判断**，其他状态不关心速度。

### `update_pos_cmd()`（第 144 行）：全包最重要的函数

200 Hz 主循环，结构为 `switch(current_state_)` 决定“本周期如何得到 `pos_des_cur_`”：

| 状态 | 行为 |
|---|---|
| `STOP` | `ctrl_mode = DISABLE_MODE`，其余不动 → 下位机输出 0 力矩 |
| `PASSIVE` | `ctrl_mode = DAMPING_MODE`，`pos_des_cur_ = pos_cur_`，默认 PD → 下位机走纯阻尼 `-kd*qvel` |
| `FIXED_DOWN` | `ENABLE_MODE`，`target_pos = &pos_down_`，默认 PD |
| `FIXED_STAND` | `ENABLE_MODE`，按 `current_policy_` 选姿态：`TROT/UPSTAIR → pos_stand_`，`CREEP → pos_creep_`，`KNEEL_CRAWL_POLICY → pos_kneel_crawl_` |
| `FREE_STAND` | `ENABLE_MODE` + 默认 PD，不改 `pos_des_cur_`（保持上一目标） |
| `RL_MOVE` | `is_rl_mode = true`，`pos_des_cur_ = pos_cur_` → **本节点不发布**，`/quad/joint_cmd` 交给 `rl_control_node` |
| `JUMP` | `ENABLE_MODE`，`compute_action_cmd(JUMP_ADD, ...)` + `get_current_pd(JUMP_ADD)` |
| `STRIDE` | 同上，动作换成 `STRIDE_WALKING` |
| `SMALL_JUMP` | 同上，动作换成 `SMALL_JUMP` |
| `KNEEL_CRAWL` | 见下 |

#### `KNEEL_CRAWL` 分支（第 237–317 行）

**阶段 1：准备**

`time_from_start < kneel_prepare_duration_` 时，用 `update_jointcmd_smoothly(pos_kneel_prepare_, ...)` 从 `pos_start_` 余弦过渡到跪姿准备姿态；同时清零 `kneel_crawl_active_/kneel_stop_blending_`，设置 `kneel_gait_start_time_ = t`。

**阶段 2：停止/待机**（`linear.x <= kneel_trigger_vel_x_`）

- 若之前在爬、现在要停：记录当前姿态与时间，进入“缓出”；
- 缓出中：`cosineInterpolate(起点, pos_kneel_prepare_, kneel_stop_blend_duration_, 已过时间)` 平滑回到准备姿态；
- 否则直接保持 `pos_kneel_prepare_`；
- 最后清 `kneel_crawl_active_`、重置步态时间。

**阶段 3：爬行**（`linear.x > kneel_trigger_vel_x_`）

```cpp
phase = fmod(t - kneel_gait_start_time_, kneel_gait_period_) / kneel_gait_period_; // 0~1
for 每条腿 l in 0..3:
    leg_phase = (l==1 || l==2) ? fmod(phase+0.5, 1.0) : phase;  // 对角腿反相 → 小跑步态
    thigh = -1.1 + thigh_amp * cos(2π*leg_phase);
    calf  = -0.4 - thigh;                       // 保持 thigh+calf 恒定，脚大致竖直
    if (leg_phase < 0.5) {                      // 摆动相
        roll = 0.6*sin(2π*leg_phase) - 0.1;     // 髋外摆抬脚
        if (后腿) calf += kneel_rear_calf_lift_offset_;
    } else roll = 0.0;                          // 支撑相
    后腿 thigh_amp *= kneel_rear_thigh_amp_scale_;
```

本质是**只由时间驱动的开环对角步态**：`lin.x > 阈值` 就跑，`<= 阈值` 就缓停，速度大小不调节相位快慢。

#### switch 之后（第 321–339 行）

```cpp
if (target_pos != nullptr)   // 仅 FIXED_DOWN / FIXED_STAND 会进入
    update_jointcmd_smoothly(*target_pos, time_from_start, pos_change_duration_);

if (!is_rl_mode) {           // 组装 12 组 kp/kd/pos_des 并发布
    for l in 0..3:
        msg.pos_des[3l+j] = pos_des_cur_[3l+j];
        msg.kp[3l+{0,1,2}] = pd_param_current_[0..2];
        msg.kd[3l+{0,1,2}] = pd_param_current_[3..5];
    joint_cmd_pub_->publish(msg);
}
```

### `update_jointcmd_smoothly(target, time_from_start, duration)`（第 342 行）

对 12 个关节逐一 `cosineInterpolate(pos_start_[i], target[i], duration, time_from_start)`。

**注意**：起点是 `pos_start_`（状态切换那一刻记录的目标角），不是实时反馈；时间基准是 `time_from_start`。实现的是“**切换状态后的 1 秒内，从旧目标平滑过渡到新目标**”。

### `set_pd_from_array(pd[6])`（第 350 行）

把外部 6 个 PD 数字拷进 `pd_param_current_`，无校验。

### `try_parse_state(raw, out)`（第 357 行）

范围检查 `STOP..KNEEL_CRAWL`，越界打印 `WARN` 并返回 `false`（调用方因此保持原状态）。

### `try_parse_policy(raw, out)`（第 366 行）

同上，范围 `TROT..KNEEL_CRAWL_POLICY`。

### `reset_action_transition()`（第 375 行）：状态切换的统一收口

```cpp
action_start_time_ = now();                 // 重启所有时间基准
pos_start_[i] = pos_des_cur_[i];            // 把“当前目标”记为插值起点
pos_start_arr[i] = pos_start_[i];
action_controller_.reset_action(JUMP_ADD / STRIDE_WALKING / SMALL_JUMP);
kneel_crawl_active_ = kneel_stop_blending_ = false;
kneel_gait_start_time_ = now();
```

它是“**无冲击切换**”的关键：无论从哪个状态切到哪个状态，都从当前目标位置继续，不会跳变。

### `main()`（第 390 行）

标准 `rclcpp::init → 建节点 → spin → shutdown`。单线程执行器，定时器与订阅回调串行。

---

## 7. 整体工作流程

### 7.1 系统层面的数据流

```text
           ┌─────────────────────┐
 手柄/任务 ─┤ cmd_evt / cmd_vel   │
           └──────────┬──────────┘
                      ▼
              ┌────────────────┐   50 Hz  ┌──────────────────────┐
              │ state_machine  │─────────►│ /quad/high_command   │
              │ (模式/状态/策略)│          │ command/policy/lin_x…│
              └────────────────┘          └──────────┬───────────┘
                                                     │
  /quad/cmd_vel ─────────────────────────────────────┤
                                                     ▼
                                       ┌──────────────────────────┐
  /quad/encoder ◄──────────────────────┤ pos_control_node (本包)   │
                                       │ 200 Hz: 状态机+相位播放   │
                                       └──────────┬───────────────┘
                                                  │ /quad/joint_cmd
                                                  ▼
                                       ┌──────────────────────────┐
                                       │ sim_bridge/joint_control  │
                                       │ τ = kp·(des−fb) − kd·vel  │
                                       └──────────┬───────────────┘
                                                  │ /quad/joint_torques
                                                  ▼
                                              仿真 / 电机
```

说明：`HighCommands` 也带 `lin_x/lin_y/ang_yaw`，但本包**只订阅 `/quad/cmd_vel` 获取速度**；`rl_control_node` 才使用 `high_command` 中的速度字段。

### 7.2 单个控制周期时序（200 Hz，每 5 ms）

```text
[异步] encoder_callback   → pos_cur_[12] = 最新反馈
[异步] high_command_cb    → 若 state/policy 变化：reset_action_transition()
                             ├─ action_start_time_ = now
                             ├─ pos_start_ = 当前 pos_des_cur_
                             └─ action_controller_.reset_action(×3)
[异步] cmd_vel_cb         → target_velocity_ = 最新速度
─────────────────────────────────────────────────────────────
[5 ms 定时] update_pos_cmd():
  1. 算 time_from_start
  2. switch(state) → 得到 pos_des_cur_ / pd_param_current_ / ctrl_mode
     ├─ 静态姿态类 → 标记 target_pos，循环末尾统一余弦插值
     ├─ 动作类     → 相位播放器内部自行余弦插值
     └─ 跪姿类     → 准备 / 缓停 / 开环对角步态
  3. 组装 JointCmd{ctrl_mode, kp[12], kd[12], pos_des[12]}
  4. publish /quad/joint_cmd（RL_MOVE 时不发）
```

### 7.3 状态迁移的完整生命周期

1. **上电**：`current_state_ = STOP` → 持续发 `DISABLE_MODE`，电机无力。
2. **切 PASSIVE**：`DAMPING_MODE`，目标=实际，下位机只做速度阻尼。
3. **切 FIXED_DOWN / FIXED_STAND**：记录 `pos_start_`，1 s 内余弦过渡到趴下/站立姿态；`FIXED_STAND` 的站姿由 `policy_switch` 决定。
4. **切 STRIDE / JUMP / SMALL_JUMP**：`reset_action_transition()` 清空三个动作的相位表；下一 tick 首次 `compute_action_cmd` 时以“当前目标姿态”锚定第 0 相位，按 3.21 s / 5.75 s / 4.01 s 播放；**播放到末相位后停在末姿态不动**，需上层再发 `FIXED_STAND` 才回站姿。
5. **切 RL_MOVE**：本节点停止发布，控制权交给 `rl_control_node`。
6. **切 KNEEL_CRAWL**：先 1 s 到跪姿准备姿态；速度 > 阈值就跑时间驱动的对角步态，速度掉下来就在 `kneel_stop_blend_duration_` 内余弦缓出回准备姿态。

### 7.4 三个“时间基准”不要混淆

| 变量 | 何时重置 | 使用者 |
|---|---|---|
| `action_start_time_` → `time_from_start` | 每次状态/策略切换 | 动作相位播放器、`update_jointcmd_smoothly` |
| `ActionData::phase_start_time` | 每进入一个新相位 | 相位表内部插值 |
| `kneel_gait_start_time_` | 进入/退出爬行 | 跪姿步态相位 |

---

## 8. 现有三个动作的详细设计

### 8.1 统一设计模式

#### 一个动作 = 一张相位表

播放语义只有三条：

1. **首相位起步**：第一次 `compute_action_cmd` 时 `phase_start_pos = current`（传入的 `pos_start_arr` 是**上一状态的目标角**，不是实测角），因此动作总是“从上次命令的位置接着走”。
2. **相位推进**：`tau >= duration` 就 `phase_start_time += duration`、`phase_start_pos = 上一相位 target`、`current_phase++`；每 5 ms **最多推进一格**。
3. **插值**：`cosineInterpolate(phase_start_pos, phase.target, duration, tau)`，起止速度均为 0。

#### 三个设计要素的分工

| 要素 | 控制什么 | 类比 |
|---|---|---|
| `target[12]` | **姿态形状**（关键帧） | 动画关键帧 |
| `duration` | **快慢**（过渡时间） | 帧间隔 |
| `pd_id` | **软硬**（关节阻抗） | 材质 |

调动作的本质：**摆关键帧、定过渡时间、选刚度**。同一姿态重复出现在多个相位，就是在用 `duration` 做“停留”。

#### 关节索引约定

`target[3*l + j]`，`l = 0..3` 依次为 **FL, FR, RL, RR**；`j = 0/1/2` 为 **髋横滚 / 大腿 / 小腿**。

### 8.2 `STRIDE_WALKING`（跳沙坑）：14 相位 / 3.21 s

| # | 相位 | 时长 | PD | 目标（前腿 / 后腿） | 意图 |
|---|---|---|---|---|---|
| 0 | Init | 0.8 | NORMAL | -0.17/0.33 全部 | 归位到统一起点 |
| 1 | Down1 | 0.1 | NORMAL | 0/0.1 全部 | 快速微蹲蓄力 |
| 2 | Up1 | **0.01** | **JUMP** | 前 0/1.1，后 0.1/1.32 | 0.01 s + 高刚度 = 速度冲击 |
| 3 | Up12 | 0.2 | NORMAL | 同 Up1 | 保持抬升、消化冲击 |
| 4 | Middle | 0.18 | NORMAL | -0.6/0.7 全部 | 全腿收拢，重心前移 |
| 5 | Reach | 0.08 | NORMAL | 前 -1.3/1.2，后 -0.9/1.1 | **前腿组先迈出** |
| 6 | Buffer1 | 0.12 | **SOFT** | -0.6/1.0 全部 | 前腿落地缓冲 |
| 7 | Wait | 0.8 | NORMAL | -0.6/0.7~0.8 | 长停留，等稳定/决策 |
| 8 | Down2 | 0.1 | NORMAL | -0.55/0.65 全部 | 后半程蓄力 |
| 9 | Up2 | **0.01** | **JUMP** | 前 0/1.0，后 -0.1/1.8 | 后腿组发力 |
| 10 | Up22 | 0.15 | NORMAL | 同 Up2 | 保持 |
| 11 | Still | 0.18 | NORMAL | 前 -1.5/0.9，后 -0.6/0.7 | 后腿收，重心过渡 |
| 12 | Done | 0.08 | SOFT | 前 -1.1/0.7，后 -0.8/1.1 | 落地收腿 |
| 13 | Stand | 0.4 | NORMAL | -0.5/0.6 全部 | 站定，之后锁死 |

**设计手法**：整体是“两次半身跨步”（`Down1..Buffer1` 一次，`Down2..Still` 一次），中间用 `Wait 0.8 s` 断开；爆发相位用 `0.01 s + PD_JUMP`；触地用 `PD_SOFT`；前后腿组目标永远不同（不对称设计）。

### 8.3 `JUMP_ADD`（翻高墙）：15 相位 / 5.75 s

| # | 相位 | 时长 | PD | 目标（前 / 后） | 意图 |
|---|---|---|---|---|---|
| 0 | Init | 0.5 | NORMAL | 0.2/0.15 | 归位 |
| 1 | Down | 0.5 | NORMAL | 0.4/0.2 | 深蹲蓄力 |
| 2 | Jump | 0.25 | NORMAL | 前 -0.57/1.55，后 -0.17/0.685 | 全腿蹬伸 |
| 3 | Up | 0.3 | **JUMP** | 前 0/0，后 -0.15/1.3 | 收前腿、伸后腿 → 身体前倾上抛 |
| 4 | Wait1 | 0.5 | NORMAL | 前 -0.5/0，后 -0.11/1.3 | 空中待机 |
| 5 | Bala | 0.2 | NORMAL | 前 0/1.4 | 前腿“扒”住墙沿 |
| 6 | Down2 | 0.2 | **SOFT** | 前 -2.3/1.5 | 前腿压上墙，缓冲 |
| 7 | Wait2 | 0.5 | NORMAL | 后 0.7/-0.11/1.5 | 髋外摆，准备翻转 |
| 8 | Pre_Frog | 0.5 | NORMAL | 后 0.7/-0.3/0 | 后腿收腹 |
| 9 | Frog | 0.5 | NORMAL | 后 0.7/-1.6/0 | **青蛙式翻身上墙** |
| 10 | Push | 0.8 | **JUMP** | 全腿 0.2/-1.9/1.7 | 后腿蹬墙推躯干 |
| 11 | Stend | 0.3 | NORMAL | 0.2/-1.8/1.3 | 收腿 |
| 12 | Stend1 | 0.2 | **SOFT** | 0.2/-1.7/1.3 | 继续收，软着落 |
| 13 | Stand | 0.3 | **SOFT** | 0.1/-1.0/1.4 | 站定 |
| 14 | Done | 0.2 | NORMAL | 同 Stand | 保持 |

**设计手法**：三大阶段——**蓄力蹬伸（Down→Up）→ 上半身扒墙（Bala→Down2）→ 下半身蛙翻（Wait2→Push）**；前后腿目标差异巨大（非对称）；`Wait1/Wait2` 各 0.5 s 提供调参观察窗口。

### 8.4 `SMALL_JUMP`（跳桥）：12 相位 / 4.01 s

| # | 相位 | 时长 | PD | 目标 | 意图 |
|---|---|---|---|---|---|
| 0 | Init | 0.8 | NORMAL | -0.17/0.33 | 归位 |
| 1 | Prepare | 0.4 | NORMAL | -0.35/0 | 微蹲 |
| 2 | Crouch | 0.1 | **JUMP** | 前 -0.35/0.45，后 -0.35/**2.0** | 后腿深蹲（极限位） |
| 3 | Jump | 0.15 | NORMAL | 同 Crouch | 目标相同 = 保持 |
| 4 | Air | 0.1 | NORMAL | -0.7/0.8 | 收腿空中 |
| 5 | Land | 0.08 | NORMAL | 同 Air | 保持 |
| 6 | Recover | 0.08 | NORMAL | 同 Air | 保持 |
| 7 | Still | 0.8 | **SOFT** | -0.4/0.6（后 -0.3） | 落地稳定 |
| 8 | Stand | 0.8 | **SOFT** | 同 Still | 保持 |
| 9 | Push | 0.2 | SOFT | 同 | 保持 |
| 10 | Push1 | 0.2 | NORMAL | 同 | 保持 |
| 11 | Done | 0.3 | NORMAL | 同 | 保持 |

**设计手法**：大量连续相位共用同一 target，本质是用 `duration` 拼出“保持 X 秒”；原设计的 7 次循环（`loop_count/max_loop`）被注释，故只跳一次。

### 8.5 四个动作共同遵守的“潜规则”

1. **第一个相位永远是归位相位**（0.4–0.8 s），目标接近 `pos_stand_` 或统一初始姿态 → 轨迹可复现。
2. **末相位一定是稳定站/趴姿态**，因为播放器到末相位后**一直锁死**，不会自动退出。
3. **爆发用“小 duration + `PD_JUMP`”**，不要用极小 duration 硬拉（会被限速/力矩饱和吃掉）。
4. **冲击相位（触地、落定）用 `PD_SOFT`**。
5. **长动作中间插入 `Wait` 相位**，便于观察与调参。
6. **左右对称的腿永远用同一个值**，只有前后两组可以不同。

---

## 9. 如何设计并实现一个新动作

### Step 0：先判断是否该用 `UnifiedActionController`

| 新动作特征 | 选择 |
|---|---|
| 固定关键帧、纯时间驱动、不需要根据传感器改相位 | ✅ 用 `UnifiedActionController`（本流程） |
| 需要按速度/频率调制（像跪爬）、需要外力触发切相位（接触检测）、需要与 RL 混合 | ❌ 不要用相位表，写新的 `case` 分支（参考 `KNEEL_CRAWL`） |
| 需要在运行时从 YAML 读轨迹 | ⚠ 可以，但需给控制器加“外部注入相位表”的接口（见第 12 节） |

### Step 1：运动学设计（先不写代码）

1. 画出 **4~6 个关键帧**（起始、蓄力、爆发、空中、落地、收尾）。
2. 每个关键帧写出 12 个角：`[hip, thigh, calf] × 4 腿`，顺序 FL/FR/RL/RR。
3. 给每段定 `duration` 与 `PD`。
4. **两项数值自检**：
   - 相邻帧每关节差 ÷ duration ≤ ~6 rad/s（超过就加长 duration 或拆中间帧）；
   - 所有角度在机械限位内（`calf` 尤其注意，现有常量最大用到 2.0）。
5. 计算总时长，确认上层状态机可接受。

### Step 2：命名约定

- 动作枚举：`ActionType::XXX`
- 内部状态枚举：`enum class XxxState { Init, ..., Done }`（**必须以 `Done` 结尾**，代码用它当上界）
- 常量：`xxx_target_<phase>`
- 数据成员：`xxx_data_`
- 三个函数：`init_xxx_phases()`、`compute_xxx_cmd()`、`get_action_data` 里的 `case`

### Step 3：改 `unified_action_controller.hpp`

```cpp
enum class ActionType {
    STRIDE_WALKING = 0,
    JUMP_ADD = 1,
    SMALL_JUMP = 2,
    BACK_JUMP = 3,          // ← 新增，必须追加在末尾
};

enum class BackJumpState {  // ← 新增
    Init, Crouch, Push, Air, Land, Recover, Stand, Done
};

// private 区新增：
void init_back_jump_phases();
std::array<double,12> compute_back_jump_cmd(
    const std::array<double,12>& current, double t);
static const std::array<double,12> back_jump_target_init;
static const std::array<double,12> back_jump_target_crouch;
// ... 每个相位一个
ActionData back_jump_data_;      // ← 第 4 份运行期数据
```

### Step 4：改 `unified_action_controller.cpp`（6 处）

**(a) 构造函数登记**

```cpp
UnifiedActionController::UnifiedActionController() {
    init_stride_walking_phases();
    init_jump_add_phases();
    init_small_jump_phases();
    init_back_jump_phases();     // ← 新增
}
```

**(b) 相位表**

```cpp
void UnifiedActionController::init_back_jump_phases() {
    back_jump_data_.phases.resize(8);
    back_jump_data_.phases[0] = {(int)BackJumpState::Init,    back_jump_target_init,    0.50, PD_NORMAL};
    back_jump_data_.phases[1] = {(int)BackJumpState::Crouch,  back_jump_target_crouch,  0.30, PD_NORMAL};
    back_jump_data_.phases[2] = {(int)BackJumpState::Push,    back_jump_target_push,    0.12, PD_JUMP};
    back_jump_data_.phases[3] = {(int)BackJumpState::Air,     back_jump_target_air,     0.25, PD_NORMAL};
    back_jump_data_.phases[4] = {(int)BackJumpState::Land,    back_jump_target_land,    0.10, PD_SOFT};
    back_jump_data_.phases[5] = {(int)BackJumpState::Recover, back_jump_target_recover, 0.30, PD_NORMAL};
    back_jump_data_.phases[6] = {(int)BackJumpState::Stand,   back_jump_target_stand,   0.30, PD_NORMAL};
    back_jump_data_.phases[7] = {(int)BackJumpState::Done,    back_jump_target_stand,   0.20, PD_NORMAL};
}
```

**(c) 播放函数**——复制 `compute_small_jump_cmd`，只改两处：

```cpp
std::array<double,12> UnifiedActionController::compute_back_jump_cmd(
    const std::array<double,12>& current, double t) {
    ActionData& data = back_jump_data_;                                   // ← 改数据源
    ...
    const size_t last_phase = static_cast<size_t>(BackJumpState::Done);   // ← 改上界
    ...
}
```

**(d) 分派**

```cpp
case ActionType::BACK_JUMP:
    return compute_back_jump_cmd(current, t);
```

**(e) `get_action_data` 两个重载**各加一个 `case` + `back_jump_data_`。

**(f) 常量定义**：在文件末尾数据区加 8 个 `const std::array<double,12>`。

### Step 5：改 `pos_control_node.cpp`（2 处）

**(a) `update_pos_cmd` 的 switch 加 case**（照抄 JUMP 分支）：

```cpp
case BACK_JUMP: {
    msg.ctrl_mode = ENABLE_MODE;
    auto pos_des_ = action_controller_.compute_action_cmd(
        ActionType::BACK_JUMP, pos_start_arr, time_from_start);
    for (int i = 0; i < 12; ++i) pos_des_cur_[i] = pos_des_[i];
    double pd_param[6];
    action_controller_.get_current_pd(ActionType::BACK_JUMP, pd_param);
    set_pd_from_array(pd_param);
    break;
}
```

**(b) `reset_action_transition()` 加一行**

```cpp
action_controller_.reset_action(ActionType::BACK_JUMP);
```

> **漏掉这一行会导致动作“续播”**：从上次停下的相位继续，而不是从头开始。

### Step 6：打通上层（3 个位置，全部“末尾追加”）

| 文件 | 改动 |
|---|---|
| `src/robot_common/include/robot_common/FSM.h` | `State_e` 末尾加 `BACK_JUMP`；**同时把 `try_parse_state` 的上界从 `KNEEL_CRAWL` 改成 `BACK_JUMP`**（否则命令会被当成非法值丢弃） |
| `src/commands/state_machine/state_machine/state_machine.py` | `StateID` 加 `BACK_JUMP = 10`；`EventID` 加 `BACK_JUMP = 22`；`STATE_TRANSITIONS` 加“进入”（如 `FIXED_DOWN → BACK_JUMP`）与“退出”（`DAMPING → PASSIVE`、`UP_DOWN → FIXED_DOWN`） |
| `src/commands/joystick_command/joystick_command/joystick_handler.py` | `EventID` 同步加一条；`EVENT_BUTTONS` 绑定组合键（`('RB','HAT_UP')` 已被占用，需换一个） |

> ⚠ **所有枚举值必须追加在末尾，绝不能插入中间**。原因：`StateID`（Python）与 `State_e`（C++）是两份手写镜像，值通过 `HighCommands.command`（`int8`）跨语言传输；`joystick_handler` 中还有硬编码 `lower_state_ == 5`（RL_MOVE），插入会让它错位。

### Step 7：编译、联调、验证

```bash
colcon build --packages-up-to posture_controller state_machine joystick_command
ros2 topic echo /quad/high_command     # 看 command 是否变成新值
ros2 topic echo /quad/joint_cmd        # 看 pos_des 是否按相位推进
```

调试顺序：

1. **悬空测试**：机器人吊起，只验证轨迹形状与相位顺序；把 `kp` 降到 1/3 左右，观察日志 `BackJump phase switch: prev=.. new=..` 是否按时间推进；
2. **落地低速测试**：只跑前 2~3 个相位；
3. **全流程**：逐步放开；
4. 每次只改**一个变量**（一个 duration 或一个 target），否则无法归因。

### 9.1 `BACK_JUMP` 参考轨迹（模板）

```cpp
// 后跳：蹲 → 后腿猛蹬 → 空中收腿 → 落地 → 回站
const std::array<double,12> back_jump_target_init = {
    0.0, -0.5, 0.6,   0.0, -0.5, 0.6,   0.0, -0.5, 0.6,   0.0, -0.5, 0.6 };

const std::array<double,12> back_jump_target_crouch = {          // 前后腿一起深蹲
    0.0,  0.4, 0.2,   0.0,  0.4, 0.2,   0.0,  0.4, 0.2,   0.0,  0.4, 0.2 };

const std::array<double,12> back_jump_target_push = {            // 后腿蹬直，前腿略收
    0.0, -0.2, 0.9,   0.0, -0.2, 0.9,   0.0, -1.6, 1.7,   0.0, -1.6, 1.7 };

const std::array<double,12> back_jump_target_air = {             // 空中收腿
    0.0, -0.9, 0.8,   0.0, -0.9, 0.8,   0.0, -0.9, 0.8,   0.0, -0.9, 0.8 };

const std::array<double,12> back_jump_target_land = {            // 触地，膝盖略弯
    0.0, -0.6, 0.7,   0.0, -0.6, 0.7,   0.0, -0.5, 0.7,   0.0, -0.5, 0.7 };

const std::array<double,12> back_jump_target_recover = {
    0.0, -0.5, 0.65,  0.0, -0.5, 0.65,  0.0, -0.5, 0.65,  0.0, -0.5, 0.65 };

const std::array<double,12> back_jump_target_stand = {
    0.0, -1.0, 1.4,   0.0, -1.0, 1.4,   0.0, -0.8, 1.4,   0.0, -0.8, 1.4 };
```

> 数值仅为结构示意，必须按实际机械限位与实测重新标定。

---

## 10. 经验法则与检查清单

### 轨迹层面

- [ ] 首相位是“归位”，末相位是稳定姿态；
- [ ] 相邻相位每个关节的角速度 ≤ 6 rad/s；
- [ ] 同一相位内不要既要求“快”又要求“大角度”，拆成两帧；
- [ ] 触地/落地帧用 `PD_SOFT`；
- [ ] 需要“保持”时，直接复制上一个 target，配一个 0.3~0.8 s 的 duration。

### 代码层面

- [ ] `ActionType` 新值追加在末尾；
- [ ] 新枚举以 `Done` 结尾（播放函数用它当上界）；
- [ ] `reset_action_transition()` 里加 `reset_action`；
- [ ] `get_action_data` 的两个重载都要加（否则 `const` 调用会静默返回 stride 数据，是隐蔽 bug）；
- [ ] `FSM.h` 新状态追加在末尾 + 更新 `try_parse_state` 上界；
- [ ] Python 三个枚举（`StateID` / `EventID` / `EVENT_BUTTONS`）同步。

### 安全层面

- [ ] 新状态下 `DAMPING` 仍能急停（状态机里给它加 `(EventID.DAMPING, StateID.PASSIVE)`）；
- [ ] 悬空测试时降低 `kp`；
- [ ] 先验证“能退出”再验证“能进去”。

---

## 11. 已知问题与注意事项

1. **`pos_des_cur_` 构造时未初始化**（构造函数只清了 `pos_cur_`）。第一次从 `STOP` 切到任何状态时，`pos_start_` 可能取到脏值，理论上存在一个周期的异常插值起点。
2. **`set_pos_mutex` 形同虚设**：`robot_common/Mutex.hpp` 中是一个 `inline std::mutex` 全局变量，只有 `update_pos_cmd` 加锁，`encoder_callback` / `high_command_callback` 都不加锁。单线程执行器下不会真并发，但换成 `MultiThreadedExecutor` 就会出问题。
3. **`PD_STIFF` 从未被任何相位引用**；`loop_count/max_loop`、`current_mode_`、`last_time_`、`get_current_state_id()`、`is_initialized()` 均为未使用/遗留代码。
4. **相位切换那一拍**：输出仍用旧相位目标，但 `get_current_pd` 已读到新相位的 PD，存在约 5 ms 的 PD/位置错配（影响很小）。
5. **`RCLCPP_INFO_THROTTLE` 每个周期都 `rclcpp::Clock::make_shared()`**，开销不必要；`RCLCPP_INFO` 的相位切换日志在动作较快时会比较吵。
6. **`SMALL_JUMP` 末相位目标复用 `push1`**，`Done` 没有独立收尾姿态。
7. **`KNEEL_CRAWL` 步态是开环的**：只判断 `lin.x` 是否过阈值，不按速度调频率/幅度，也不闭环修正姿态，实际精度依赖 `pos_kneel_crawl` 标定。
8. **Python 与 C++ 枚举靠手工同步**，没有代码生成，改动时极易错位（见第 9 节 Step 6 的警告）。

---

## 12. 进阶扩展方向

### 12.1 参数化动作（免重编译调参）

当前相位表是编译期常量。两种改法：

- **轻量**：把关键 `duration`/`amplitude` 声明为 ROS 参数（像 `kneel_*` 那样），在 `PosControlNode` 构造时读入并注入控制器——需要给 `UnifiedActionController` 增加 `set_phases(ActionType, std::vector<ActionPhase>)` 接口；
- **重量**：把整张表序列化到 YAML，节点启动时加载。

### 12.2 重构掉重复代码

新增第 4 个动作后，`get_action_data` / `compute_action_cmd` 的 `switch` 会越来越长。可改为：

```cpp
std::array<ActionData, (size_t)ActionType::NUM> data_;
```

配合 `ActionType::NUM` 哨兵，三处 `switch` 全部变成一行下标访问。这是当前结构最值得做的一次重构。

### 12.3 事件驱动的相位切换

若某个动作需要“检测到触地才进入下一相位”，则不再适用纯时间驱动，需要：
- 在 `ActionData` 中增加等待标志；
- 通过节点把接触力/IMU 等信息传入控制器（目前控制器不持有 ROS 句柄）；
- 或直接在 `pos_control_node` 中按 `KNEEL_CRAWL` 的模式自写状态机。
