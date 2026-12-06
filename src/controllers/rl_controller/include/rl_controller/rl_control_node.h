#ifndef RL_CONTROL_NODE_H
#define RL_CONTROL_NODE_H

#include <array>
#include <deque>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "robot_common/FSM.h"
#include "robot_common/Mutex.hpp"
#include "robot_interfaces/msg/encoder.hpp"
#include "robot_interfaces/msg/high_commands.hpp"
#include "robot_interfaces/msg/joint_cmd.hpp"
#include "robot_interfaces/msg/quadimu.hpp"
#include "robot_interfaces/msg/state.hpp"
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int8.hpp>

struct Vec3 {
    float x, y, z;
};

struct NormalizationConfig {
    struct ObsScales {
        double lin_vel = 2.0;
        double ang_vel = 0.25;
        double dof_pos = 1.0;
        double dof_vel = 0.05;
    } obs_scales;
    double clip_observations = 100.0;
    double clip_actions = 100.0;
};

struct ControlConfig {
    double action_scale = 0.25;
    double hip_reduction = 1.0;   // HIMLoco black_dog 配置
};

class RLControlNode : public rclcpp::Node {
   public:
    RLControlNode();
    virtual ~RLControlNode() = default;

   private:
    void state_callback(const robot_interfaces::msg::State::SharedPtr msg);
    void encoder_callback(const robot_interfaces::msg::Encoder::SharedPtr msg);
    void high_command_callback(
        const robot_interfaces::msg::HighCommands::SharedPtr msg);
    void rl_action_callback(
        const std_msgs::msg::Float32MultiArray::SharedPtr msg);
    void update_rl_obs();
    void load_parameters();

    Vec3 quatRotateInverse(const Vec3& v, float x, float y, float z, float w);

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<robot_interfaces::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<robot_interfaces::msg::Encoder>::SharedPtr encoder_sub_;
    rclcpp::Subscription<robot_interfaces::msg::HighCommands>::SharedPtr high_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr action_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr obs_pub_;
    rclcpp::Publisher<robot_interfaces::msg::JointCmd>::SharedPtr joint_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr policy_select_pub_;

    State_e current_state_;
    Policy_e current_policy_;
    NormalizationConfig normalization_;
    ControlConfig control_;

    struct SensorData_t {
        robot_interfaces::msg::Quadimu imu;
        robot_interfaces::msg::Encoder encoder;
    } sensor_;

    struct Joy_t {
        double lin_x = 0.0, lin_y = 0.0, ang_yaw = 0.0;
    } joy_;

    struct Cmd_t {
        double x = 0.0, y = 0.0, dyaw = 0.0;
    } cmd_;

    std::array<double, 12> last_action_;
    std::deque<std::array<double, 45>> obs_queue_;

    int obs_history_length_ = 6;
    std::vector<double> default_dof_angles_;
    std::vector<double> default_angles_trot_;
    std::vector<double> default_angles_creep_;
    std::vector<double> default_angles_upstair_;
    std::vector<double> default_angles_kneel_crawl_;
};

#endif  // RL_CONTROL_NODE_H
