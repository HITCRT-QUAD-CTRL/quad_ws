#include "joint_motors_im6014/joint_motors_im6014_node.h"

#include <algorithm>
#include <functional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace joint_motors_im6014 {
namespace {

using Clock = std::chrono::steady_clock;

constexpr int DISABLE_MODE = 0;
constexpr int DAMPING_MODE = 1;
constexpr int ENABLE_MODE = 2;

// 逻辑关节顺序：FL、FR、RL、RR，每条腿依次为 hip、thigh、calf。
// serial_idx 是 serial_ports 数组下标，通道顺序与逻辑关节一致：
//   0=FL, 1=FR, 2=RL, 3=RR
static constexpr std::array<MotorMap, 12> LOGICAL_TO_MOTOR_MAP = {{
    {0, 0}, {0, 1}, {0, 2},  // FL
    {1, 0}, {1, 1}, {1, 2},  // FR
    {2, 0}, {2, 1}, {2, 2},  // RL
    {3, 0}, {3, 1}, {3, 2},  // RR
}};

// 协议已换算到电机输出端，这里填关节到电机输出端的附加减速比。
static constexpr std::array<double, 12> JOINT_REDUCTION_RATIO = {
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

// 关节正方向与电机正方向一致填 1，相反填 -1。
static constexpr std::array<double, 12> JOINT_DIRECTION = {
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

// 标定方法：先将 REAL_INIT_POS 设为 0，把机器人摆到期望初始姿态，
// 读取此时各关节角度填入 REAL_INIT_POS。
static constexpr std::array<double, 12> REAL_INIT_POS = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static constexpr std::array<double, 12> JOINT_INIT_POS = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

// 构造字段全部确定的失能指令。
MotorCommand makeStopCommand() {
    MotorCommand cmd;
    cmd.mode = MOTOR_MODE_DISABLE;
    cmd.timeout = false;
    return cmd;
}

// 判断关节是否属于指定腿，并返回该腿内的电机 ID。
int jointMotorId(int leg_id, size_t joint_index) {
    const auto& map = LOGICAL_TO_MOTOR_MAP[joint_index];
    if (map.serial_idx != leg_id) {
        return -1;
    }
    return map.motor_id;
}

}  // namespace

// 初始化 ROS 接口、共享缓存、4 路串口和每条腿的通讯线程。
JointMotorsIm6014Node::JointMotorsIm6014Node()
    : Node("joint_motors_im6014_node") {
    encoder_pub_ = this->create_publisher<robot_interfaces::msg::Encoder>("/quad/encoder", 10);
    joint_cmd_sub_ = this->create_subscription<robot_interfaces::msg::JointCmd>(
        "/quad/joint_cmd", 10,
        std::bind(&JointMotorsIm6014Node::jointcmd_callback, this,
                  std::placeholders::_1));

    param_init();

    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        target_commands_[i] = makeStopCommand();
        current_feedback_[i] = FeedbackSnapshot{};
    }
    encoder_msg_.qpos.fill(0.0);
    encoder_msg_.qvel.fill(0.0);

    const auto now = Clock::now();
    last_error_log_time_.fill(now);
    last_stale_log_time_.fill(now);

    // 一个 USB 转 4 路 RS485 模块在系统中枚举为 4 个独立串口。
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        serial_[leg] = std::make_unique<SerialCommunicator>(
            FEEDBACK_HEADER0, FEEDBACK_HEADER1, FEEDBACK_PACKET_SIZE);
        std::string error;
        if (serial_[leg]->open(serial_port_names_[leg], baud_rate_, 0.2,
                               &error)) {
            RCLCPP_INFO(this->get_logger(),
                        "Leg %zu serial opened: %s baud=%d (actual %d)",
                        leg, serial_port_names_[leg].c_str(), baud_rate_,
                        serial_[leg]->actualBaudrate());
        } 
        else {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to open leg %zu serial port %s: %s", leg,
                         serial_port_names_[leg].c_str(), error.c_str());
        }
    }

    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        leg_threads_[leg] = std::thread(
            &JointMotorsIm6014Node::legControlLoop, this,
            static_cast<int>(leg));
    }

    update_data_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(2),
        std::bind(&JointMotorsIm6014Node::publishState, this));
}

// 停止各腿线程，发送失能帧并关闭所有串口。
JointMotorsIm6014Node::~JointMotorsIm6014Node() {
    running_ = false;
    for (auto& thread : leg_threads_) {
        if (thread.joinable()) {
            thread.join();      // 如果目标线程尚未执行，阻塞当前线程，等待thread线程结束
        }
    }

    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        if (!serial_[leg] || !serial_[leg]->isOpen()) {
            continue;
        }
        for (size_t motor = 0; motor < MOTORS_PER_LEG; ++motor) {
            const auto packet = protocol_.buildControlPacket(
                static_cast<uint8_t>(motor), MOTOR_MODE_DISABLE, false,
                0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            std::string error;
            if (!serial_[leg]->sendPacket(packet.data(), packet.size(),
                                          &error)) {
                RCLCPP_WARN(this->get_logger(),
                            "Leg %zu motor %zu stop send failed: %s", leg,
                            motor, error.c_str());
                break;
            }
        }
        serial_[leg]->close();
    }
}

// 读取串口参数，并根据顶部常量初始化关节换算关系。
void JointMotorsIm6014Node::param_init() {
    const std::vector<std::string> default_ports = {
        "/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2", "/dev/ttyACM3"};
    const auto ports = this->declare_parameter<std::vector<std::string>>(
        "serial_ports", default_ports);
    baud_rate_ = this->declare_parameter<int>("baud_rate", 6000000);
    leg_loop_sleep_ms_ =
        this->declare_parameter<int>("leg_loop_sleep_ms", 2);
    response_timeout_ms_ =
        this->declare_parameter<int>("response_timeout_ms", 20);
    feedback_timeout_ms_ =
        this->declare_parameter<int>("feedback_timeout_ms", 200);

    // 数值检验
    if (ports.size() != LEG_COUNT) {
        throw std::invalid_argument(
            "serial_ports must contain exactly 4 device paths "
            "(order: FL, FR, RL, RR)");
    }
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        serial_port_names_[leg] = ports[leg];
    }
    if (baud_rate_ <= 0) {
        throw std::invalid_argument("baud_rate must be positive");
    }
    if (leg_loop_sleep_ms_ <= 0) {
        throw std::invalid_argument("leg_loop_sleep_ms must be positive");
    }
    if (response_timeout_ms_ <= 0 || feedback_timeout_ms_ <= 0) {
        throw std::invalid_argument(
            "response_timeout_ms and feedback_timeout_ms must be positive");
    }

    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        motor_to_joint_scale_[i] =
            JOINT_DIRECTION[i] / JOINT_REDUCTION_RATIO[i];
        zero_offset_[i] = JOINT_INIT_POS[i] - REAL_INIT_POS[i];
    }
}

// 把 ROS 关节指令转换成电机控制量并写入对应腿的共享缓存。
void JointMotorsIm6014Node::jointcmd_callback(
    const robot_interfaces::msg::JointCmd::SharedPtr msg) {
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        MotorCommand command = makeStopCommand();

        if (msg->ctrl_mode == DISABLE_MODE) {
            // 保持失能
        } 
        else if (msg->ctrl_mode == DAMPING_MODE) {
            command.mode = MOTOR_MODE_ENABLE;
            command.timeout = true;
            command.kp = 0.0f;
            command.kd = static_cast<float>(msg->kd[i]);
        } 
        else if (msg->ctrl_mode == ENABLE_MODE) {
            command.mode = MOTOR_MODE_ENABLE;
            command.timeout = true;
            command.position = static_cast<float>(
                (msg->pos_des[i] - zero_offset_[i]) /
                motor_to_joint_scale_[i]);
            command.kp = static_cast<float>(msg->kp[i]);
            command.kd = static_cast<float>(msg->kd[i]);
        } 
        else {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "Unknown control mode: %d, joint %zu -> disable",
                static_cast<int>(msg->ctrl_mode), i);
        }

        const auto& map = LOGICAL_TO_MOTOR_MAP[i];
        std::lock_guard<std::mutex> lock(leg_mutex_[map.serial_idx]);
        target_commands_[i] = command;
    }
}

// 一条腿的通讯线程：按电机 ID 依次发送指令并等待对应反馈。
void JointMotorsIm6014Node::legControlLoop(int leg_id) {
    std::array<MotorCommand, MOTORS_PER_LEG> local_commands;
    std::array<FeedbackSnapshot, MOTORS_PER_LEG> local_feedback;
    local_commands.fill(makeStopCommand());
    local_feedback.fill(FeedbackSnapshot{});

    uint64_t logged_rejected = 0;

    while (running_.load() && rclcpp::ok()) {    // rclcpp::ok()在节点shutdown后，返回 false
        // 1. 取出本腿 3 个电机的目标指令。
        {
            std::lock_guard<std::mutex> lock(leg_mutex_[leg_id]);
            for (size_t i = 0; i < JOINT_COUNT; ++i) {
                const int motor_id = jointMotorId(leg_id, i);
                if (motor_id >= 0) {
                    local_commands[motor_id] = target_commands_[i];
                }
            }
        }

        if (serial_[leg_id] && serial_[leg_id]->isOpen()) {
            for (size_t motor = 0; motor < MOTORS_PER_LEG; ++motor) {
                if (!running_.load() || !rclcpp::ok()) {
                    break;
                }
                const auto& command = local_commands[motor];
                const auto packet = protocol_.buildControlPacket(
                    static_cast<uint8_t>(motor), command.mode,
                    command.timeout, command.torque, command.speed,
                    command.position, command.kp, command.kd);

                std::string error;
                if (!serial_[leg_id]->sendPacket(packet.data(), packet.size(),
                                                 &error)) {
                    RCLCPP_ERROR_THROTTLE(
                        this->get_logger(), *this->get_clock(), 1000,
                        "Leg %d motor %zu send failed: %s", leg_id, motor,
                        error.c_str());
                    break;
                }

                // 2. 等待当前电机回复，同时保存期间收到的其他反馈。
                auto deadline = Clock::now() + std::chrono::milliseconds(response_timeout_ms_);
                bool got_feedback = false;
                while (running_.load() && rclcpp::ok() &&
                       Clock::now() < deadline) {
                    std::string read_error;
                    const auto packets = serial_[leg_id]->receivePackets(
                        [this](const std::vector<uint8_t>& data) {
                            return protocol_.parseFeedbackPacket(data)
                                .has_value();
                        },
                        &read_error);
                    if (!read_error.empty()) {
                        RCLCPP_ERROR_THROTTLE(
                            this->get_logger(), *this->get_clock(), 1000,
                            "Leg %d serial receive failed: %s", leg_id,
                            read_error.c_str());
                        break;
                    }

                    for (const auto& received : packets) {
                        const auto feedback =
                            protocol_.parseFeedbackPacket(received);
                        if (!feedback.has_value() ||
                            feedback->motor_id >= MOTORS_PER_LEG) {
                            continue;
                        }
                        auto& slot = local_feedback[feedback->motor_id];
                        slot.valid = true;
                        slot.feedback = *feedback;
                        slot.received_at = Clock::now();
                        if (feedback->motor_id == motor) {
                            got_feedback = true;
                        }
                    }
                    if (got_feedback) {
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }

                if (!got_feedback) {
                    RCLCPP_WARN_THROTTLE(
                        this->get_logger(), *this->get_clock(), 1000,
                        "Leg %d motor %zu feedback timeout", leg_id, motor);
                }

                const auto stats = serial_[leg_id]->stats();
                if (stats.rejected_packets > logged_rejected) {
                    RCLCPP_WARN_THROTTLE(
                        this->get_logger(), *this->get_clock(), 1000,
                        "Leg %d rejected packets: %llu",
                        leg_id,
                        static_cast<unsigned long long>(
                            stats.rejected_packets));
                    logged_rejected = stats.rejected_packets;
                }
            }

            // 3. 把本腿反馈写回共享缓存。
            {
                std::lock_guard<std::mutex> lock(leg_mutex_[leg_id]);
                for (size_t i = 0; i < JOINT_COUNT; ++i) {
                    const int motor_id = jointMotorId(leg_id, i);
                    if (motor_id >= 0) {
                        current_feedback_[i] = local_feedback[motor_id];
                    }
                }
            }
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(leg_loop_sleep_ms_));
    }
}

// 读取 12 个关节反馈快照，换算成关节位置速度并发布。
void JointMotorsIm6014Node::publishState() {
    std::array<FeedbackSnapshot, JOINT_COUNT> snapshot{};
    for (size_t leg = 0; leg < LEG_COUNT; ++leg) {
        std::lock_guard<std::mutex> lock(leg_mutex_[leg]);
        for (size_t i = 0; i < JOINT_COUNT; ++i) {
            if (LOGICAL_TO_MOTOR_MAP[i].serial_idx ==
                static_cast<int>(leg)) {
                snapshot[i] = current_feedback_[i];
            }
        }
    }

    const auto now = Clock::now();
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        const auto& item = snapshot[i];
        const double pos =
            item.valid
                ? item.feedback.position * motor_to_joint_scale_[i] +
                      zero_offset_[i]
                : 0.0;
        const double vel =
            item.valid ? item.feedback.speed * motor_to_joint_scale_[i] : 0.0;
        encoder_msg_.qpos[i] = pos;
        encoder_msg_.qvel[i] = vel;

        if (!item.valid) {
            continue;
        }
        if (item.feedback.error_code != 0) {
            const auto since = now - last_error_log_time_[i];
            if (since >= std::chrono::seconds(1)) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "[Leg:%d|Motor:%d|Joint:%zu] error=0x%X [%s]",
                    LOGICAL_TO_MOTOR_MAP[i].serial_idx,
                    LOGICAL_TO_MOTOR_MAP[i].motor_id, i,
                    item.feedback.error_code,
                    MotorProtocol::getErrorDescription(
                        item.feedback.error_code)
                        .c_str());
                last_error_log_time_[i] = now;
            }
        }

        const auto age_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                now - item.received_at)
                .count();
        if (age_ms > feedback_timeout_ms_) {
            const auto since = now - last_stale_log_time_[i];
            if (since >= std::chrono::seconds(1)) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[Leg:%d|Motor:%d|Joint:%zu] feedback stale: %lld ms",
                    LOGICAL_TO_MOTOR_MAP[i].serial_idx,
                    LOGICAL_TO_MOTOR_MAP[i].motor_id, i,
                    static_cast<long long>(age_ms));
                last_stale_log_time_[i] = now;
            }
        }
    }

    encoder_pub_->publish(encoder_msg_);
}

}  // namespace joint_motors_im6014

// 初始化 ROS 并运行电机节点。
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<joint_motors_im6014::JointMotorsIm6014Node>());
    rclcpp::shutdown();
    return 0;
}
