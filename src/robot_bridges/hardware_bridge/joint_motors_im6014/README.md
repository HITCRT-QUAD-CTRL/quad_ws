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
