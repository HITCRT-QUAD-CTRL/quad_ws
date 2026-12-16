#ifndef JOINT_MOTORS_M8010_JOINT_MOTORS_M8010_NODE_H
#define JOINT_MOTORS_M8010_JOINT_MOTORS_M8010_NODE_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/encoder.hpp"
#include "robot_interfaces/msg/joint_cmd.hpp"
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"

namespace joint_motors_m8010 {

/** @brief 逻辑关节到物理电机（串口通道 + 电机 ID）的映射 */
struct UnitreeMotorMap {
    int serial_idx = 0;  // serial_ports 数组下标：0=FL, 1=FR, 2=RL, 3=RR
    int motor_id = 0;    // 同一路 RS485 上的电机 ID：0/1/2
};

class JointMotorsM8010Node : public rclcpp::Node {
   public:
    JointMotorsM8010Node();
    ~JointMotorsM8010Node() override;

   private:
    static constexpr size_t JOINT_COUNT = 12;
    static constexpr size_t LEG_COUNT = 4;
    static constexpr size_t MOTORS_PER_LEG = 3;

    /** @brief 声明参数、校验配置并初始化换算关系 */
    void param_init();

    /** @brief 接收 /quad/joint_cmd，写入各腿共享的目标指令缓存 */
    void jointcmd_callback(
        const robot_interfaces::msg::JointCmd::SharedPtr msg);

    /** @brief 定时读取共享状态并向 /quad/encoder 发布 */
    void publishState();

    /** @brief 每条腿一个线程：独立负责本腿 3 个电机的串口收发 */
    void legControlLoop(int leg_id);

    // 关节空间换算参数
    std::array<double, JOINT_COUNT> motor_to_joint_scale_{};
    std::array<double, JOINT_COUNT> zero_offset_{};

    // ROS 参数
    std::array<std::string, LEG_COUNT> serial_port_names_{};
    int baud_rate_ = 4000000;
    int leg_loop_sleep_ms_ = 2;

    // 底层硬件与线程
    std::atomic<bool> running_{true};
    std::array<std::shared_ptr<SerialPort>, LEG_COUNT> serial_{};
    std::array<std::thread, LEG_COUNT> leg_threads_;
    std::array<std::mutex, LEG_COUNT> leg_mutex_;

    // 主线程与 4 个底层线程之间的共享缓存
    std::array<MotorCmd, JOINT_COUNT> target_cmds_{};
    std::array<MotorData, JOINT_COUNT> current_states_{};

    // ROS 2 对象
    rclcpp::Publisher<robot_interfaces::msg::Encoder>::SharedPtr encoder_pub_;
    rclcpp::Subscription<robot_interfaces::msg::JointCmd>::SharedPtr
        joint_cmd_sub_;
    rclcpp::TimerBase::SharedPtr update_data_timer_;
    robot_interfaces::msg::Encoder encoder_msg_;
};

}  // namespace joint_motors_m8010

#endif  // JOINT_MOTORS_M8010_JOINT_MOTORS_M8010_NODE_H
