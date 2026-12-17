# joint_motors_im6014

实机 IM6014 电机串口节点。一个 USB 转 4 路 RS485 模块对应 4 个串口，每条腿一个通讯线程，通过本腿串口依次与本腿 3 个电机通讯。

与 `joint_motors` 使用相同话题：

- 订阅 `/quad/joint_cmd`
- 发布 `/quad/encoder`

## 结构

- `comm_basic/serial_port`：操作系统串口的打开、关闭和字节读写。
- `comm_basic/serial_communicator`：发送完整包、读取串口数据、字节缓存、拆包、粘包和包头查找。
- `protocol/motor_protocol`：完整数据包构建、包头和 CRC32 校验、字段编解码和单位换算。
- `src/joint_motors_im6014_node.cpp`：
  - ROS 接口和关节换算
  - 4 条腿各自独立的通讯线程
  - 目标指令和当前反馈共享缓存

## 串口通道与电机 ID

串口通道顺序与逻辑关节一致：

```text
serial_ports[0] = FL，电机 ID 0、1、2
serial_ports[1] = FR，电机 ID 0、1、2
serial_ports[2] = RL，电机 ID 0、1、2
serial_ports[3] = RR，电机 ID 0、1、2
```

映射在 `src/joint_motors_im6014_node.cpp` 顶部的 `LOGICAL_TO_MOTOR_MAP` 中配置。

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `serial_ports` | `/dev/ttyACM0`～`/dev/ttyACM3` | 4 路串口，顺序 FL、FR、RL、RR |
| `baud_rate` | `6000000` | 电机波特率 |
| `leg_loop_sleep_ms` | `2` | 每条腿通讯线程每轮休眠时间（ms） |
| `response_timeout_ms` | `20` | 等待当前电机反馈的超时时间（ms） |
| `feedback_timeout_ms` | `200` | 反馈过期告警阈值（ms） |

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

不报 `Permission denied` 即表示权限正常。刚插上时显示默认波特率 `57600` 是正常的，节点启动后会自行配置为 `6000000`。不要使用 `sudo ros2 launch ...` 启动节点。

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

## 机械参数

在 `src/joint_motors_im6014_node.cpp` 顶部修改：

- `JOINT_REDUCTION_RATIO`：关节到电机输出端的附加减速比
- `JOINT_DIRECTION`：方向一致填 `1`，相反填 `-1`
- `REAL_INIT_POS` / `JOINT_INIT_POS`：用于计算关节零位偏置

换算关系：

```text
scale = JOINT_DIRECTION / JOINT_REDUCTION_RATIO
qpos  = motor_position * scale + zero_offset
qvel  = motor_speed * scale
motor_position_cmd = (pos_des - zero_offset) / scale
```

协议本身已按 IM6014 内部减速比换算到输出端，因此默认附加减速比为 `1.0`。

## 启动

```bash
ros2 launch robot_bringup robot_launch.py \
  enable_sim_bridge:=false \
  enable_joint_motors_im6014:=true
```
