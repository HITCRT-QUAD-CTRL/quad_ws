# joint_motors_m8010

实机 Unitree GO-M8010-6 关节电机串口节点，通过 **USB 转 4 路 RS485** 模块驱动 12 个关节电机。
与 `joint_motors` / `joint_motors_im6014` 使用相同话题：

- 订阅 `/quad/joint_cmd`（`robot_interfaces/msg/JointCmd`）
- 发布 `/quad/encoder`（`robot_interfaces/msg/Encoder`）

## 硬件连接

- 1 个 USB 口接 4 路 RS485 转换模块，Linux 下枚举为 4 个 tty 设备。
- 每路 RS485 挂一条腿的 3 个电机，电机 ID 为 `0/1/2`。
- 物理通道顺序与逻辑关节顺序一致：`串口通道 0=FL, 1=FR, 2=RL, 3=RR`。
- 逻辑关节顺序为 `FL, FR, RL, RR`，每条腿依次 `hip, thigh, calf`。

## 结构

- `src/joint_motors_m8010_node.cpp`：ROS 接口、关节换算、4 腿并行串口线程、状态发布、急停制动。
- `include/joint_motors_m8010/joint_motors_m8010_node.h`：节点类声明。
- `third_party/unitree_sdk/`：Unitree 官方 SDK 头文件与 `Linux64` / `Arm64` 预编译动态库。

每个串口通道对应一个独立线程 `legControlLoop`，循环向本腿 3 个电机依次 `sendRecv`，每轮后休眠 `leg_loop_sleep_ms` 毫秒。
ROS 定时器每 2 ms 从共享缓存读取电机状态，换算为关节角速度并发布 `/quad/encoder`。

## 控制模式

| `ctrl_mode` | 电机层行为 |
|---|---|
| `0` DISABLE | 发送 BRAKE 制动 |
| `1` DAMPING | FOC 模式，`kp=0`，`kd` 取 `/quad/joint_cmd` 下发的 `msg->kd[i]` |
| `2` ENABLE | FOC 位置模式，下发换算后的目标位置与上层 `kp` / `kd` |

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `serial_ports` | `["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2", "/dev/ttyACM3"]` | 4 路串口，顺序 FL、FR、RL、RR；长度必须为 4 |
| `baud_rate` | `4000000` | 电机串口波特率 |
| `leg_loop_sleep_ms` | `2` | 每条腿通讯线程每轮休眠时间（ms） |

参数默认值写在节点代码中（与 `joint_motors_im6014` 一致），启动时可通过 ROS 参数覆盖：

```bash
ros2 run joint_motors_m8010 joint_motors_m8010_node --ros-args \
  -p serial_ports:="['/dev/ttyACM0','/dev/ttyACM1','/dev/ttyACM2','/dev/ttyACM3']"
```

## 串口权限与设备固定

### 检查权限

```bash
ls -l /dev/ttyACM*
id
```

设备应为 `root:dialout`、权限 `crw-rw----`，且当前用户组包含 `dialout`。如果没有：

```bash
sudo usermod -aG dialout $USER
```

之后需要**注销重新登录或重启**使权限生效；`newgrp dialout` 只对当前终端生效，不能替代重新登录。

验证能否打开串口：

```bash
stty -F /dev/ttyACM0
```

不报 `Permission denied` 即表示权限正常。刚插上时显示默认波特率 `57600` 是正常的，节点启动后会自行配置为 `4000000`。不要使用 `sudo ros2 launch ...` 启动节点。

如果串口已经可见但节点仍打开失败，检查是否被其他进程占用：

```bash
sudo lsof /dev/ttyACM0
```

`/dev/ttyACM*` 也可能被 ModemManager 抢占，必要时停用：

```bash
sudo systemctl disable --now ModemManager
```

### 用 udev 固定 4 路串口名称

默认 `ttyACM0~3` 的顺序可能在插拔或重启后变化，建议绑定固定名称。先查看设备属性：

```bash
udevadm info -q property -n /dev/ttyACM0
ls -l /dev/serial/by-id/ /dev/serial/by-path/
```

记录 `ID_VENDOR_ID`、`ID_MODEL_ID`、`ID_SERIAL_SHORT`、`ID_USB_INTERFACE_NUM` 或 `ID_PATH`，其中同一 USB 转 4 路模块通常用 `ID_USB_INTERFACE_NUM` 区分通道。创建 `/etc/udev/rules.d/99-quad-motors.rules`，示例：

```udev
SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="yyyy", \
  ATTRS{serial}=="XXXX", ENV{ID_USB_INTERFACE_NUM}=="00", \
  SYMLINK+="quad/leg_fl", GROUP="dialout", MODE="0660"

SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="yyyy", \
  ATTRS{serial}=="XXXX", ENV{ID_USB_INTERFACE_NUM}=="01", \
  SYMLINK+="quad/leg_fr", GROUP="dialout", MODE="0660"

SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="yyyy", \
  ATTRS{serial}=="XXXX", ENV{ID_USB_INTERFACE_NUM}=="02", \
  SYMLINK+="quad/leg_rl", GROUP="dialout", MODE="0660"

SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="yyyy", \
  ATTRS{serial}=="XXXX", ENV{ID_USB_INTERFACE_NUM}=="03", \
  SYMLINK+="quad/leg_rr", GROUP="dialout", MODE="0660"
```

请按 `udevadm info` 的实际输出填写字段，然后重新加载规则并重新插拔设备：

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/quad/
```

使用固定名称时，将节点的 `serial_ports` 设置为：

```yaml
serial_ports:
  - /dev/quad/leg_fl
  - /dev/quad/leg_fr
  - /dev/quad/leg_rl
  - /dev/quad/leg_rr
```

## 关节换算

每个关节：

GO-M8010-6 协议本身已按关节输出端定义，SDK 不再额外计入 6.33 内部减速比，节点只换算外部减速比。

```text
scale = 方向系数 / 外部减速比
qpos  = motor_q * scale + zero_offset
qvel  = motor_dq * scale
motor_q_cmd = (pos_des - zero_offset) / scale
```

## ⚠️ 机械参数待标定

`src/joint_motors_m8010_node.cpp` 顶部的以下常量暂时沿用旧白狗 `unitree_motor_node` 的标定值，仅作迁移占位，**上车前必须按黑狗实机重新确认**：

- `EXTERNAL_REDUCTION_RATIO`（小腿 1.166）
- `LEG_MIRROR_COE`（方向系数，已按 FL、FR、RL、RR 重排）
- `REAL_INIT_POS`（零点，已按 FL、FR、RL、RR 重排；标定方法：先将 `REAL_INIT_POS` 设为 0，把机器人摆到期望初始姿态，读取此时关节角度填入）

## 编译与启动

```bash
./scripts/build.sh --packages-select joint_motors_m8010
source install/setup.bash

ros2 launch robot_bringup robot_launch.py \
  enable_sim_bridge:=false \
  enable_joint_motors_m8010:=true
```

`enable_joint_motors`、`enable_joint_motors_im6014`、`enable_joint_motors_m8010` 三者互斥，只能启用一个。
