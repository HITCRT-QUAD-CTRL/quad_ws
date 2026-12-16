# joint_motors_im6014

实机 IM6014 电机串口节点。与 `joint_motors` 使用相同话题：

- 订阅 `/quad/joint_cmd`
- 发布 `/quad/encoder`（200 Hz）

## 结构

- `comm_basic/serial_port`：操作系统串口的打开、关闭和字节读写。
- `comm_basic/serial_communicator`：发送完整包、读取串口数据、字节缓存、拆包、粘包和包头查找。
- `protocol/motor_protocol`：完整数据包构建、包头和 CRC32 校验、字段编解码和单位换算。
- `src/joint_motors_im6014_node.cpp`：ROS 接口、关节与电机换算、定时收发、日志。

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `serial_port` | `/dev/ttyUSB0` | 串口设备 |
| `baud_rate` | `6000000` | 电机波特率 |
| `feedback_timeout_ms` | `200` | 反馈超时告警阈值 |

关节映射和机械参数在 `src/joint_motors_im6014_node.cpp` 顶部的常量中修改：

- `JOINT_TO_MOTOR_MAP`：逻辑关节对应的电机 ID
- `JOINT_REDUCTION_RATIO`：关节到电机输出端的附加减速比
- `JOINT_DIRECTION`：方向一致填 `1`，相反填 `-1`
- `REAL_INIT_POS` / `JOINT_INIT_POS`：用于计算关节零位偏置

关节与电机输出端换算关系：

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

`enable_joint_motors` 与 `enable_joint_motors_im6014` 不能同时为 true。

节点使用 5 ms 定时器依次执行指令更新、串口发送、串口接收和编码器发布。
