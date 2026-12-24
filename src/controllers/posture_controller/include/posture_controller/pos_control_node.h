#ifndef POS_CONTROL_NODE_H_
#define POS_CONTROL_NODE_H_

#include <array>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "robot_common/FSM.h"
#include "robot_common/Mutex.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "robot_interfaces/msg/high_commands.hpp"
#include "robot_interfaces/msg/encoder.hpp"
#include "robot_interfaces/msg/joint_cmd.hpp"
#include "complex_action_controller.hpp"
#include "simple_action_controller.hpp"
#include "kneel_crawl_controller.hpp"

class PosControlNode : public rclcpp::Node {
   public:
    PosControlNode();

   private:
    // 控制周期回调函数
    void update_pos_cmd();
    // 编码器接收中断回调函数
    void encoder_callback(const robot_interfaces::msg::Encoder::SharedPtr msg);
    // 高层命令接收中断回调函数
    void high_command_callback(const robot_interfaces::msg::HighCommands::SharedPtr msg);
    // 速度命令缓存回调函数（用于跪姿爬行触发）
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

    bool try_parse_state(int raw_state, State_e& parsed_state) const;
    bool try_parse_policy(int raw_policy, Policy_e& parsed_policy) const;
    void reset_action_transition();

    // 状态
    int current_mode_ = DISABLE_MODE;   // 关节控制模式 0:失能 1:失能 2:阻尼模式
    int current_policy_ = TROT;         // 当前策略,需要根据策略设置站立位置
    double pos_change_duration_ = 1.0;  // 关节位置变化总时间
    std::array<double, 12> pos_cur_{};
    std::array<double, 12> pos_start_{};
    std::array<double, 12> pos_des_cur_{};
    std::array<double, 6> pd_param_default_{};
    std::array<double, 6> pd_param_current_{};
    State_e current_state_;
    geometry_msgs::msg::Twist target_velocity_;

    // 三类动作控制器
    SimpleActionController simple_controller_;    // 简单动作
    ComplexActionController action_controller_;   // 复杂动作
    KneelCrawlController kneel_controller_;       // 匍匐动作

    rclcpp::Time action_start_time_;  // 开始时间
    rclcpp::Time last_time_;          // 上次时间
    rclcpp::Publisher<robot_interfaces::msg::JointCmd>::SharedPtr joint_cmd_pub_;
    rclcpp::Subscription<robot_interfaces::msg::Encoder>::SharedPtr encoder_sub_;
    rclcpp::Subscription<robot_interfaces::msg::HighCommands>::SharedPtr high_cmd_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

#endif
