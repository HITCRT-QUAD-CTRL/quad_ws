#include "joint_motors_im6014/joint_motors_im6014_node.h"

#include <algorithm>

namespace joint_motors_im6014 {
namespace {

using Clock = std::chrono::steady_clock;

constexpr int DISABLE_MODE = 0;
constexpr int DAMPING_MODE = 1;
constexpr int ENABLE_MODE = 2;

// 逻辑关节顺序：FL、FR、RL、RR，每个关节 3 个自由度。
static constexpr std::array<int, 12> JOINT_TO_MOTOR_MAP = {
    9, 10, 11,
    6, 7, 8,
    3, 4, 5,
    0, 1, 2
};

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

}  // namespace

// 初始化 ROS 接口、参数、串口和日志。
JointMotorsIm6014Node::JointMotorsIm6014Node()
    : Node("joint_motors_im6014_node"),
      serial_communicator_(FEEDBACK_HEADER0, FEEDBACK_HEADER1,
                           FEEDBACK_PACKET_SIZE) {
    encoder_pub_ =
        this->create_publisher<robot_interfaces::msg::Encoder>("/quad/encoder",
                                                              10);
    joint_cmd_sub_ = this->create_subscription<robot_interfaces::msg::JointCmd>(
        "/quad/joint_cmd", 10,
        std::bind(&JointMotorsIm6014Node::jointcmd_callback, this,
                  std::placeholders::_1));
    update_data_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(5),
        std::bind(&JointMotorsIm6014Node::update_data, this));

    param_init();
    encoder_msg_.qpos.fill(0.0);
    encoder_msg_.qvel.fill(0.0);
}

// 退出前发送停止帧并关闭串口。
JointMotorsIm6014Node::~JointMotorsIm6014Node() {
    if (serial_communicator_.isOpen()) {
        sendStopFramesBestEffort();
        serial_communicator_.close();
    }
}

// 读取串口参数，并根据顶部常量初始化关节换算关系。
void JointMotorsIm6014Node::param_init() {
    serial_port_name_ =
        this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baudrate_ = this->declare_parameter<int>("baud_rate", 6000000);
    feedback_timeout_ms_ =
        this->declare_parameter<int>("feedback_timeout_ms", 200);

    state_ = DISABLE_MODE;
    kp_.fill(0.0);
    kd_.fill(0.0);
    pos_des_.fill(0.0);

    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        motor_to_joint_scale_[i] =
            JOINT_DIRECTION[i] / JOINT_REDUCTION_RATIO[i];
        zero_offset_[i] = JOINT_INIT_POS[i] - REAL_INIT_POS[i];
        active_motor_ids_.push_back(
            static_cast<uint8_t>(JOINT_TO_MOTOR_MAP[i]));
    }
    std::sort(active_motor_ids_.begin(), active_motor_ids_.end());

    const auto now = Clock::now();
    last_error_log_time_.fill(now);
    last_stale_log_time_.fill(now);

    std::string error;
    if (!serial_communicator_.open(serial_port_name_, baudrate_, 0.2,
                                   &error)) {
        RCLCPP_ERROR(this->get_logger(), "Serial open failed: %s",
                     error.c_str());
        return;
    }

    RCLCPP_INFO(this->get_logger(),
                "Serial opened: port=%s baud=%d (actual %d) "
                "feedback_timeout=%dms",
                serial_port_name_.c_str(), baudrate_,
                serial_communicator_.actualBaudrate(), feedback_timeout_ms_);
}

// 保存上层发来的控制模式和关节目标。
void JointMotorsIm6014Node::jointcmd_callback(
    const robot_interfaces::msg::JointCmd::SharedPtr msg) {
    state_ = msg->ctrl_mode;
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        kp_[i] = msg->kp[i];
        kd_[i] = msg->kd[i];
        pos_des_[i] = msg->pos_des[i];
    }
}

// 每个定时周期执行一次发送、接收和发布。
void JointMotorsIm6014Node::update_data() {
    write();
    read();
    encoder_pub_->publish(encoder_msg_);
}

// 生成控制量并写入串口。
void JointMotorsIm6014Node::write() {
    updateMotorCommand();
    sendMotorCommand();
}

// 读取串口并更新关节反馈。
void JointMotorsIm6014Node::read() {
    receiveFeedback();
    updateMotorFeedback();
}

// 把 12 个关节指令转换成对应电机 ID 的控制量。
void JointMotorsIm6014Node::updateMotorCommand() {
    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        const size_t hw_id = static_cast<size_t>(JOINT_TO_MOTOR_MAP[i]);
        MotorCommand command;

        if (state_ == ENABLE_MODE) {
            command.mode = MOTOR_MODE_ENABLE;
            command.timeout = true;
            command.position = static_cast<float>(
                (pos_des_[i] - zero_offset_[i]) /
                motor_to_joint_scale_[i]);
            command.kp = static_cast<float>(kp_[i]);
            command.kd = static_cast<float>(kd_[i]);
        } else if (state_ == DAMPING_MODE) {
            command.mode = MOTOR_MODE_ENABLE;
            command.timeout = true;
            command.kp = 0.0f;
            command.kd = static_cast<float>(kd_[i]);
        } else if (state_ == DISABLE_MODE) {
            command.mode = MOTOR_MODE_DISABLE;
            command.timeout = false;
        } else {
            command.mode = MOTOR_MODE_DISABLE;
            command.timeout = false;
        }
        commands_[hw_id] = command;
    }
}

// 编码所有活动电机的控制数据区并封帧发送。
void JointMotorsIm6014Node::sendMotorCommand() {
    if (!serial_communicator_.isOpen()) {
        return;
    }

    for (const uint8_t id : active_motor_ids_) {
        const auto& command = commands_[id];
        const auto packet = protocol_.buildControlPacket(
            id, command.mode, command.timeout, command.torque, command.speed,
            command.position, command.kp, command.kd);
        std::string error;
        if (!serial_communicator_.sendPacket(packet.data(), packet.size(),
                                             &error)) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                  "Serial write failed: %s", error.c_str());
            return;
        }
    }
}

// 给每台活动电机发送停止帧，失败时立即结束。
void JointMotorsIm6014Node::sendStopFramesBestEffort() {
    for (const uint8_t id : active_motor_ids_) {
        const auto packet = protocol_.buildControlPacket(
            id, MOTOR_MODE_DISABLE, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        std::string error;
        if (!serial_communicator_.sendPacket(packet.data(), packet.size(),
                                             &error)) {
            break;
        }
    }
}

// 从串口接收完整反馈包，并解析更新对应电机的反馈。
void JointMotorsIm6014Node::receiveFeedback() {
    if (!serial_communicator_.isOpen()) {
        return;
    }

    std::string error;
    const auto packets = serial_communicator_.receivePackets(
        [this](const std::vector<uint8_t>& packet) {
            return protocol_.parseFeedbackPacket(packet).has_value();
        },
        &error);
    if (!error.empty()) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                              "Serial receive failed: %s", error.c_str());
    }

    for (const auto& packet : packets) {
        const auto feedback = protocol_.parseFeedbackPacket(packet);
        if (!feedback.has_value() || feedback->motor_id >= MOTOR_ID_COUNT) {
            continue;
        }
        auto& slot = feedback_[feedback->motor_id];
        slot.valid = true;
        slot.feedback = *feedback;
        slot.received_at = Clock::now();
    }
}

// 把电机反馈换算为关节位置和速度，并输出必要警告。
void JointMotorsIm6014Node::updateMotorFeedback() {
    const auto now_clock = Clock::now();

    for (size_t i = 0; i < JOINT_COUNT; ++i) {
        const size_t hw_id = static_cast<size_t>(JOINT_TO_MOTOR_MAP[i]);
        const auto& snapshot = feedback_[hw_id];

        const double pos =
            snapshot.valid
                ? snapshot.feedback.position * motor_to_joint_scale_[i] + zero_offset_[i]
                : 0.0;
        const double vel =
            snapshot.valid
                ? snapshot.feedback.speed * motor_to_joint_scale_[i]
                : 0.0;
        encoder_msg_.qpos[i] = pos;
        encoder_msg_.qvel[i] = vel;

        if (snapshot.valid) {
            if (snapshot.feedback.error_code != 0) {
                const auto since = now_clock - last_error_log_time_[i];
                if (since >= std::chrono::seconds(1)) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "[Joint:%zu|HW:%zu] error=0x%X [%s]",
                                 i, hw_id, snapshot.feedback.error_code,
                                 MotorProtocol::getErrorDescription(
                                     snapshot.feedback.error_code)
                                     .c_str());
                    last_error_log_time_[i] = now_clock;
                }
            }

            const auto age_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    now_clock - snapshot.received_at)
                    .count();
            if (age_ms > feedback_timeout_ms_) {
                const auto since = now_clock - last_stale_log_time_[i];
                if (since >= std::chrono::seconds(1)) {
                    RCLCPP_WARN(this->get_logger(),
                                "[Joint:%zu|HW:%zu] feedback stale: %lld ms",
                                i, hw_id, static_cast<long long>(age_ms));
                    last_stale_log_time_[i] = now_clock;
                }
            }
        }

    }

    const auto stats = serial_communicator_.stats();
    if (stats.rejected_packets > logged_crc_errors_) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Rejected packets: %llu (valid packets: %llu)",
            static_cast<unsigned long long>(stats.rejected_packets),
            static_cast<unsigned long long>(stats.valid_packets));
        logged_crc_errors_ = stats.rejected_packets;
    }
}

}  // namespace joint_motors_im6014

// 初始化 ROS 并运行电机节点。
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<joint_motors_im6014::JointMotorsIm6014Node>());
    rclcpp::shutdown();
    return 0;
}
