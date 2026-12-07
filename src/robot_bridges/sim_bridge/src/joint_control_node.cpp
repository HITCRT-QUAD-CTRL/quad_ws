#include <algorithm>
#include <array>
#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "JointPdController.hpp"
#include "robot_common/FSM.h"
#include "robot_interfaces/msg/encoder.hpp"
#include "robot_interfaces/msg/joint_cmd.hpp"
#include "robot_interfaces/msg/torque.hpp"

class JointControlNode : public rclcpp::Node {
   public:
    JointControlNode() : Node("joint_control_node") {
        // 仿真侧 PD 换算参数（以 HIMLoco black_dog 为准）
        // 上层下发板卡单位，这里换算成 Nm/rad 与 Nm*s/rad
        kp_scale_ = this->declare_parameter<double>("kp_scale", 2000.0);
        kd_scale_ = this->declare_parameter<double>("kd_scale", 1.0 / 3.0);
        torque_limit_ = this->declare_parameter<double>("torque_limit", 33.5);
        damping_kd_ = this->declare_parameter<double>("damping_kd", 3.0);
        const double rate_hz =
            this->declare_parameter<double>("control_rate_hz", 500.0);

        current_ctrl_mode_ = DISABLE_MODE;
        Kp_.fill(0.0);
        Kd_.fill(0.0);
        feedback_pos_.fill(0.0);
        feedback_vel_.fill(0.0);
        target_pos_.fill(0.0);
        for (auto& pd : pd_) {
            pd.setPD(0.0, 0.0);
        }

        joint_cmd_sub_ = this->create_subscription<robot_interfaces::msg::JointCmd>(
            "/quad/joint_cmd", 10,
            std::bind(&JointControlNode::jointcmd_callback, this,
                      std::placeholders::_1));

        encoder_sub_ = this->create_subscription<robot_interfaces::msg::Encoder>(
            "/quad/encoder", 10,
            std::bind(&JointControlNode::encoder_callback, this,
                      std::placeholders::_1));

        torque_pub_ = this->create_publisher<robot_interfaces::msg::Torque>(
            "/quad/joint_torques", 10);

        control_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / rate_hz),
            std::bind(&JointControlNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(),
                    "sim_bridge ready: rate=%.0f Hz, kp_scale=%.1f, "
                    "kd_scale=%.4f, torque_limit=%.1f Nm",
                    rate_hz, kp_scale_, kd_scale_, torque_limit_);
    }

   private:
    void jointcmd_callback(
        const robot_interfaces::msg::JointCmd::SharedPtr msg) {
        current_ctrl_mode_ = static_cast<Control_Mode_e>(msg->ctrl_mode);
        for (int i = 0; i < 12; ++i) {
            Kp_[i] = msg->kp[i] * kp_scale_;
            Kd_[i] = msg->kd[i] * kd_scale_;
            target_pos_[i] = msg->pos_des[i];
        }
    }

    void encoder_callback(
        const robot_interfaces::msg::Encoder::SharedPtr msg) {
        for (int i = 0; i < 12; ++i) {
            feedback_pos_[i] = msg->qpos[i];
            feedback_vel_[i] = msg->qvel[i];
        }
    }

    void control_loop() {
        for (auto& pd : pd_) {
            (void)pd;
        }
        for (int i = 0; i < 12; ++i) {
            pd_[i].setPD(Kp_[i], Kd_[i]);
        }

        robot_interfaces::msg::Torque torque_msg;
        switch (current_ctrl_mode_) {
            case ENABLE_MODE:
                for (int i = 0; i < 12; ++i) {
                    torque_msg.joint_torques[i] = std::clamp(
                        pd_[i].calcPD(target_pos_[i], feedback_pos_[i],
                                      feedback_vel_[i]),
                        -torque_limit_, torque_limit_);
                }
                break;
            case DAMPING_MODE:
                for (int i = 0; i < 12; ++i) {
                    torque_msg.joint_torques[i] = std::clamp(
                        -damping_kd_ * feedback_vel_[i],
                        -torque_limit_, torque_limit_);
                }
                break;
            case DISABLE_MODE:
            default:
                torque_msg.joint_torques.fill(0.0);
                break;
        }
        torque_pub_->publish(torque_msg);
    }

    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::Publisher<robot_interfaces::msg::Torque>::SharedPtr torque_pub_;
    rclcpp::Subscription<robot_interfaces::msg::Encoder>::SharedPtr encoder_sub_;
    rclcpp::Subscription<robot_interfaces::msg::JointCmd>::SharedPtr joint_cmd_sub_;

    Control_Mode_e current_ctrl_mode_;
    JointPdController pd_[12];
    std::array<double, 12> Kp_{};
    std::array<double, 12> Kd_{};
    std::array<double, 12> feedback_pos_{};
    std::array<double, 12> feedback_vel_{};
    std::array<double, 12> target_pos_{};

    double kp_scale_ = 2000.0;
    double kd_scale_ = 1.0 / 3.0;
    double torque_limit_ = 33.5;
    double damping_kd_ = 3.0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JointControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}