#include "joint_motors_m8010/joint_motors_m8010_node.h"

#include <chrono>
#include <stdexcept>
#include <utility>
#include <vector>

namespace joint_motors_m8010 {
namespace {

constexpr int DISABLE_MODE = 0;
constexpr int DAMPING_MODE = 1;
constexpr int ENABLE_MODE = 2;

// 逻辑关节顺序（与 quad_ws 控制器一致）：FL、FR、RL、RR，
// 每条腿依次为 hip、thigh、calf。
//
// serial_idx 是 serial_ports 数组下标，通道顺序与逻辑关节一致：
//   0=FL, 1=FR, 2=RL, 3=RR
static constexpr std::array<UnitreeMotorMap, 12> LOGICAL_TO_UNITREE_MAP = {{
    {0, 0}, {0, 1}, {0, 2},  // FL: 通道 0
    {1, 0}, {1, 1}, {1, 2},  // FR: 通道 1
    {2, 0}, {2, 1}, {2, 2},  // RL: 通道 2
    {3, 0}, {3, 1}, {3, 2},  // RR: 通道 3
}};

// ==================== 机械参数（待新白狗实机标定） ====================
// 以下数值暂时沿用旧白狗 unitree_motor_node 的标定值，仅作为迁移占位，
// 上车前必须按新白狗实机重新确认减速比、方向系数和零点。

static constexpr std::array<double, 12> MOTOR_REDUCTION_RATIO = {
    6.33, 6.33, 6.33, 6.33, 6.33, 6.33,
    6.33, 6.33, 6.33, 6.33, 6.33, 6.33};

// 每条腿依次为 hip、thigh、calf 的外部减速比。
static constexpr std::array<double, 12> EXTERNAL_REDUCTION_RATIO = {
    1, 1, 1.166, 1, 1, 1.166, 1, 1, 1.166, 1, 1, 1.166};

// 逻辑顺序 FL、FR、RL、RR 的方向系数；已按新关节顺序重排。
static constexpr std::array<double, 12> LEG_MIRROR_COE = {
    1,  -1, -1,  -1, 1, 1,
    1,  1,  1,   -1, -1, -1};

// 标定方法：将 REAL_INIT_POS 设为 0，把机器人摆到期望初始姿态，
// 读取此时各关节角度填入 REAL_INIT_POS。已按 FL、FR、RL、RR 顺序重排。
static constexpr std::array<double, 12> REAL_INIT_POS = {
    0.428,  -0.535, -0.643,   // FL
    -1.189, -0.40,  0.688,    // FR
    0.282,  -0.111, 0.128,    // RL
    -0.98,  -1.4,   -0.518};  // RR

static constexpr std::array<double, 12> JOINT_INIT_POS = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
// ===================================================================

// 构造一个字段全部确定的空反馈，避免未通信前发布未初始化数据。
MotorData makeEmptyMotorData() {
    MotorData data;
    data.motorType = MotorType::GO_M8010_6;
    data.hex_len = 0;
    data.motor_id = 0;
    data.mode = 0;
    data.temp = 0;
    data.merror = 0;
    data.tau = 0.0f;
    data.dq = 0.0f;
    data.q = 0.0f;
    data.correct = false;
    data.footForce = 0;
    data.LW = 0.0f;
    data.Acc = 0;
    for (auto& value : data.gyro) {
        value = 0.0f;
    }
    for (auto& value : data.acc) {
        value = 0.0f;
    }
    return data;
}

// 构造一个字段全部确定的制动指令。
MotorCmd makeBrakeCommand(uint16_t motor_id) {
    MotorCmd cmd;
    cmd.motorType = MotorType::GO_M8010_6;
    cmd.hex_len = 0;
    cmd.id = motor_id;
    cmd.mode = static_cast<unsigned short>(
        queryMotorMode(MotorType::GO_M8010_6, MotorMode::BRAKE));
    cmd.tau = 0.0f;
    cmd.dq = 0.0f;
    cmd.q = 0.0f;
    cmd.kp = 0.0f;
    cmd.kd = 0.0f;
    cmd.Res = COMData32{};
    return cmd;
}

}  // namespace

JointMotorsM8010Node::JointMotorsM8010Node()
    : Node("joint_motors_m8010_node") {
    // 1. 初始化 ROS 接口（话题名与其它电机桥保持一致）
    encoder_pub_ =
        this->create_publisher<robot_interfaces::msg::Encoder>(
            "/quad/encoder", 10);
    joint_cmd_sub_ =
        this->create_subscription<robot_interfaces::msg::JointCmd>(
            "/quad/joint_cmd", 10,
            std::bind(&JointMotorsM8010Node::jointcmd_callback, this,
                      std::placeholders::_1));

    // 2. 声明参数并初始化关节换算关系
    param_init();

    // 3. 初始化共享缓存：上电默认 BRAKE，反馈默认全 0
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        const auto& map = LOGICAL_TO_UNITREE_MAP[i];
        target_cmds_[i] = makeBrakeCommand(
            static_cast<uint16_t>(map.motor_id));
        current_states_[i] = makeEmptyMotorData();
    }
    encoder_msg_.qpos.fill(0.0);
    encoder_msg_.qvel.fill(0.0);

    // 4. 打开 4 路串口（一个 USB 转 4 路 RS485 模块对应 4 个 tty 设备）
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        try {
            serial_[leg] = std::make_shared<SerialPort>(
                serial_port_names_[leg], 16,
                static_cast<uint32_t>(baud_rate_), 20000, BlockYN::NO);
            RCLCPP_INFO(this->get_logger(), "Leg %zu serial opened: %s @ %d",
                        leg, serial_port_names_[leg].c_str(), baud_rate_);
        } catch (const std::exception& e) {
            serial_[leg] = nullptr;
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to open leg %zu serial port %s: %s", leg,
                         serial_port_names_[leg].c_str(), e.what());
        }
    }

    // 5. 每条腿启动一个独立通讯线程
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        leg_threads_[leg] = std::thread(
            &JointMotorsM8010Node::legControlLoop, this,
            static_cast<int>(leg));
    }

    // 6. ROS 2 定时发布状态（2 ms）
    update_data_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(2),
        std::bind(&JointMotorsM8010Node::publishState, this));
}

JointMotorsM8010Node::~JointMotorsM8010Node() {
    running_ = false;
    for (auto& thread : leg_threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }

    // 停止线程后对所有电机发送 BRAKE，确保安全停机
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        if (!serial_[leg]) {
            continue;
        }
        for (size_t motor = 0; motor < MOTORS_PER_LEG; ++motor) {
            MotorCmd stop_cmd =
                makeBrakeCommand(static_cast<uint16_t>(motor));
            MotorData dummy = makeEmptyMotorData();
            try {
                serial_[leg]->sendRecv(&stop_cmd, &dummy);
            } catch (const std::exception& e) {
                RCLCPP_WARN(this->get_logger(),
                            "Leg %zu motor %zu brake send failed: %s", leg,
                            motor, e.what());
            }
        }
    }
    RCLCPP_INFO(this->get_logger(), "Motors braked and node shutdown safely.");
}

void JointMotorsM8010Node::param_init() {
    const std::vector<std::string> default_ports = {
        "/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2", "/dev/ttyACM3"};
    const auto ports = this->declare_parameter<std::vector<std::string>>(
        "serial_ports", default_ports);
    baud_rate_ = this->declare_parameter<int>("baud_rate", 4000000);
    damping_kd_ = this->declare_parameter<double>("damping_kd", 0.2);
    leg_loop_sleep_ms_ =
        this->declare_parameter<int>("leg_loop_sleep_ms", 2);

    if (ports.size() != LEG_COUNT) {
        throw std::invalid_argument(
            "serial_ports must contain exactly 4 device paths "
            "(order: FL, FR, RL, RR)");
    }
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        serial_port_names_[leg] = ports[leg];
        // 允许配置空字符串表示该腿暂不连接
    }
    if (baud_rate_ <= 0) {
        throw std::invalid_argument("baud_rate must be positive");
    }
    if (leg_loop_sleep_ms_ <= 0) {
        throw std::invalid_argument("leg_loop_sleep_ms must be positive");
    }

    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        motor_to_joint_scale_[i] =
            1.0 / MOTOR_REDUCTION_RATIO[i] /
            EXTERNAL_REDUCTION_RATIO[i] * LEG_MIRROR_COE[i];
        zero_offset_[i] = JOINT_INIT_POS[i] - REAL_INIT_POS[i];
    }
}

void JointMotorsM8010Node::jointcmd_callback(
    const robot_interfaces::msg::JointCmd::SharedPtr msg) {
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        const auto& map = LOGICAL_TO_UNITREE_MAP[i];

        // 显式初始化所有字段，避免 tau 等未赋值导致随机指令
        MotorCmd cmd = makeBrakeCommand(
            static_cast<uint16_t>(map.motor_id));

        if (msg->ctrl_mode == DISABLE_MODE) {
            // 保持 BRAKE
        } 
        else if (msg->ctrl_mode == DAMPING_MODE) {
            cmd.mode = static_cast<unsigned short>(
                queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC));
            cmd.kd = static_cast<float>(damping_kd_);
        } 
        else if (msg->ctrl_mode == ENABLE_MODE) {
            cmd.mode = static_cast<unsigned short>(
                queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC));
            cmd.q = static_cast<float>(
                (msg->pos_des[i] - zero_offset_[i]) /
                motor_to_joint_scale_[i]);
            cmd.kp = static_cast<float>(msg->kp[i]);
            cmd.kd = static_cast<float>(msg->kd[i]);
        } 
        else {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "Unknown control mode: %d, joint %zu -> BRAKE",
                static_cast<int>(msg->ctrl_mode), i);
        }

        {
            std::lock_guard<std::mutex> lock(leg_mutex_[map.serial_idx]);
            target_cmds_[i] = cmd;
        }
    }
}

void JointMotorsM8010Node::legControlLoop(int leg_id) {
    MotorCmd local_cmds[MOTORS_PER_LEG];
    MotorData local_data[MOTORS_PER_LEG];
    for (size_t motor = 0; motor < MOTORS_PER_LEG; ++motor) {
        local_cmds[motor] = makeBrakeCommand(static_cast<uint16_t>(motor));
        local_data[motor] = makeEmptyMotorData();
    }

    while (running_ && rclcpp::ok()) {
        // 1. 从共享缓存取出本腿 3 个电机的目标指令
        {
            std::lock_guard<std::mutex> lock(leg_mutex_[leg_id]);
            for (size_t i = 0; i < JOINT_COUNT; ++i) {
                const auto& map = LOGICAL_TO_UNITREE_MAP[i];
                if (map.serial_idx == leg_id) {
                    local_cmds[map.motor_id] = target_cmds_[i];
                }
            }
        }

        // 2. 依次给本腿 3 个电机发指令收反馈（不锁主线程）
        if (serial_[leg_id]) {
            for (size_t motor = 0; motor < MOTORS_PER_LEG; ++motor) {
                local_data[motor].motorType = MotorType::GO_M8010_6;
                try {
                    serial_[leg_id]->sendRecv(&local_cmds[motor],
                                              &local_data[motor]);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR_THROTTLE(
                        this->get_logger(), *this->get_clock(), 1000,
                        "Leg %d motor %zu sendRecv failed: %s", leg_id,
                        motor, e.what());
                }
            }
        }

        // 3. 把本腿反馈写回共享缓存
        {
            std::lock_guard<std::mutex> lock(leg_mutex_[leg_id]);
            for (size_t i = 0; i < JOINT_COUNT; ++i) {
                const auto& map = LOGICAL_TO_UNITREE_MAP[i];
                if (map.serial_idx == leg_id) {
                    current_states_[i] = local_data[map.motor_id];
                }
            }
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(leg_loop_sleep_ms_));
    }
}

void JointMotorsM8010Node::publishState() {
    // 每条腿只加锁一次，拷贝该腿 3 个电机的状态快照
    std::array<MotorData, JOINT_COUNT> snapshot;
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        snapshot[i] = makeEmptyMotorData();
    }
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        std::lock_guard<std::mutex> lock(leg_mutex_[leg]);
        for (size_t i = 0; i < JOINT_COUNT; ++i) {
            if (LOGICAL_TO_UNITREE_MAP[i].serial_idx ==
                static_cast<int>(leg)) {
                snapshot[i] = current_states_[i];
            }
        }
    }

    // 电机空间 -> 关节空间
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        encoder_msg_.qpos[i] =
            snapshot[i].q * motor_to_joint_scale_[i] + zero_offset_[i];
        encoder_msg_.qvel[i] =
            snapshot[i].dq * motor_to_joint_scale_[i];
    }

    encoder_pub_->publish(encoder_msg_);
}

}  // namespace joint_motors_m8010

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(
            std::make_shared<joint_motors_m8010::JointMotorsM8010Node>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("joint_motors_m8010_node"),
                     "Node initialization failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
