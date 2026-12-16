#ifndef JOINT_MOTORS_IM6014_JOINT_MOTORS_IM6014_NODE_H
#define JOINT_MOTORS_IM6014_JOINT_MOTORS_IM6014_NODE_H

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "motor_protocol.h"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/encoder.hpp"
#include "robot_interfaces/msg/joint_cmd.hpp"
#include "serial_communicator.h"

namespace joint_motors_im6014 {

/** @brief 逻辑关节到物理电机（串口通道 + 本通道电机 ID）的映射 */
struct MotorMap {
    int serial_idx = 0;  // serial_ports 数组下标：0=FL, 1=FR, 2=RL, 3=RR
    int motor_id = 0;    // 同一路 RS485 上的电机 ID：0/1/2
};

struct MotorCommand {
    uint8_t mode = 0;  // 0: 失能, 1: FOC 使能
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
    static constexpr size_t LEG_COUNT = 4;
    static constexpr size_t MOTORS_PER_LEG = 3;

    /** @brief 声明参数、校验配置并初始化关节换算关系 */
    void param_init();

    /** @brief 接收 /quad/joint_cmd，写入各腿共享的目标指令缓存 */
    void jointcmd_callback(
        const robot_interfaces::msg::JointCmd::SharedPtr msg);

    /** @brief 每条腿一个线程：依次与本腿 3 个电机通讯 */
    void legControlLoop(int leg_id);

    /** @brief 定时读取共享反馈并向 /quad/encoder 发布 */
    void publishState();

    // 关节空间换算参数
    std::array<double, JOINT_COUNT> motor_to_joint_scale_{};
    std::array<double, JOINT_COUNT> zero_offset_{};

    // ROS 参数
    std::array<std::string, LEG_COUNT> serial_port_names_{};
    int baud_rate_ = 6000000;
    int leg_loop_sleep_ms_ = 2;
    int response_timeout_ms_ = 20;
    int feedback_timeout_ms_ = 200;

    // 底层协议与硬件
    MotorProtocol protocol_;
    std::atomic<bool> running_{true};
    std::array<std::unique_ptr<SerialCommunicator>, LEG_COUNT> serial_{};
    std::array<std::thread, LEG_COUNT> leg_threads_;
    std::array<std::mutex, LEG_COUNT> leg_mutex_;

    // 主线程与 4 个通讯线程之间的共享缓存
    std::array<MotorCommand, JOINT_COUNT> target_commands_{};
    std::array<FeedbackSnapshot, JOINT_COUNT> current_feedback_{};

    // 告警限频时间，只由状态发布定时器访问
    std::array<std::chrono::steady_clock::time_point, JOINT_COUNT>
        last_error_log_time_{};
    std::array<std::chrono::steady_clock::time_point, JOINT_COUNT>
        last_stale_log_time_{};

    // ROS 2 对象
    rclcpp::Publisher<robot_interfaces::msg::Encoder>::SharedPtr encoder_pub_;
    rclcpp::Subscription<robot_interfaces::msg::JointCmd>::SharedPtr
        joint_cmd_sub_;
    rclcpp::TimerBase::SharedPtr update_data_timer_;
    robot_interfaces::msg::Encoder encoder_msg_;
};

}  // namespace joint_motors_im6014

#endif  // JOINT_MOTORS_IM6014_JOINT_MOTORS_IM6014_NODE_H
