#ifndef JOINT_MOTORS_IM6014_JOINT_MOTORS_IM6014_NODE_H
#define JOINT_MOTORS_IM6014_JOINT_MOTORS_IM6014_NODE_H

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "motor_protocol.h"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/encoder.hpp"
#include "robot_interfaces/msg/joint_cmd.hpp"
#include "serial_communicator.h"

namespace joint_motors_im6014 {

struct MotorCommand {
    uint8_t mode = 0;  // 0: 停机, 1: FOC
    bool timeout = false;
    float torque = 0.0f;
    float speed = 0.0f;
    float position = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
};

struct FeedbackSnapshot {
    bool valid = false;
    MotorFeedback feedback{};
    std::chrono::steady_clock::time_point received_at{};
};

class JointMotorsIm6014Node : public rclcpp::Node {
   public:
    JointMotorsIm6014Node();
    ~JointMotorsIm6014Node() override;

   private:
    static constexpr size_t JOINT_COUNT = 12;
    static constexpr size_t MOTOR_ID_COUNT = 16;   // 电机共有 16 个 ID 可选

    /** @brief 5 ms 定时任务：发送指令、读取反馈并发布编码器 */
    void update_data();

    /** @brief 非阻塞读取串口并取出校验通过的反馈数据区 */
    void receiveFeedback();

    /** @brief 给所有活动电机编码并发送控制帧 */
    void sendMotorCommand();

    /** @brief 把电机反馈换算为关节状态，并记录日志和告警 */
    void updateMotorFeedback();

    /** @brief 根据当前关节指令生成各电机的控制量 */
    void updateMotorCommand();

    /** @brief 一次完整的写操作：生成指令并发送 */
    void write();

    /** @brief 一次完整的读操作：接收反馈并更新关节状态 */
    void read();

    /** @brief 声明参数、校验配置、打开日志和串口 */
    void param_init();

    /** @brief 接收 /quad/joint_cmd，保存模式、kp、kd 和目标位置 */
    void jointcmd_callback(const robot_interfaces::msg::JointCmd::SharedPtr msg);

    /** @brief 退出时给所有活动电机尽力发送停止帧 */
    void sendStopFramesBestEffort();

    SerialCommunicator serial_communicator_;
    MotorProtocol protocol_;

    std::string serial_port_name_;
    int baudrate_ = 6000000;
    int feedback_timeout_ms_ = 200;

    std::array<double, JOINT_COUNT> motor_to_joint_scale_{};
    std::array<double, JOINT_COUNT> zero_offset_{};
    std::vector<uint8_t> active_motor_ids_;     //  12 个电机实际用到的 ID

    int state_ = 0;
    std::array<double, JOINT_COUNT> kp_{};
    std::array<double, JOINT_COUNT> kd_{};
    std::array<double, JOINT_COUNT> pos_des_{};
    std::array<MotorCommand, MOTOR_ID_COUNT> commands_{};
    std::array<FeedbackSnapshot, MOTOR_ID_COUNT> feedback_{};

    std::array<std::chrono::steady_clock::time_point, JOINT_COUNT>
        last_error_log_time_{};
    std::array<std::chrono::steady_clock::time_point, JOINT_COUNT>
        last_stale_log_time_{};
    uint64_t logged_crc_errors_ = 0;

    rclcpp::Publisher<robot_interfaces::msg::Encoder>::SharedPtr encoder_pub_;
    rclcpp::Subscription<robot_interfaces::msg::JointCmd>::SharedPtr joint_cmd_sub_;
    rclcpp::TimerBase::SharedPtr update_data_timer_;
    robot_interfaces::msg::Encoder encoder_msg_;
};

}  // namespace joint_motors_im6014

#endif  // JOINT_MOTORS_IM6014_JOINT_MOTORS_IM6014_NODE_H
