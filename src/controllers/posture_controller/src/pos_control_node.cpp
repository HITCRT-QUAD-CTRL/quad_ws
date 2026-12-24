#include "pos_control_node.h"

PosControlNode::PosControlNode() : Node("pos_control_node") {
    joint_cmd_pub_ =
        this->create_publisher<robot_interfaces::msg::JointCmd>("/quad/joint_cmd", 10);

    encoder_sub_ = this->create_subscription<robot_interfaces::msg::Encoder>(
        "/quad/encoder", 10,
        std::bind(&PosControlNode::encoder_callback, this,
                  std::placeholders::_1));

    high_cmd_sub_ = this->create_subscription<robot_interfaces::msg::HighCommands>(
        "/quad/high_command", 10,
        std::bind(&PosControlNode::high_command_callback, this,
                  std::placeholders::_1));
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/quad/cmd_vel", 10,
        std::bind(&PosControlNode::cmd_vel_callback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
        std::chrono::duration<double>(0.005),
        std::bind(&PosControlNode::update_pos_cmd, this));

    action_start_time_ = this->now();
    last_time_ = this->now();
    for (int i = 0; i < 12; i++) {
        pos_cur_[i] = 0.0;
    }

    current_state_ = STOP;

    // PD参数
    this->declare_parameter<double>("kp_hip", 0.03);
    this->declare_parameter<double>("kp_thigh", 0.03);
    this->declare_parameter<double>("kp_calf", 0.03);
    this->declare_parameter<double>("kd_hip", 3.0);
    this->declare_parameter<double>("kd_thigh", 3.0);
    this->declare_parameter<double>("kd_calf", 3.0);
    pd_param_default_[0] = this->get_parameter("kp_hip").as_double();
    pd_param_default_[1] = this->get_parameter("kp_thigh").as_double();
    pd_param_default_[2] = this->get_parameter("kp_calf").as_double();
    pd_param_default_[3] = this->get_parameter("kd_hip").as_double();
    pd_param_default_[4] = this->get_parameter("kd_thigh").as_double();
    pd_param_default_[5] = this->get_parameter("kd_calf").as_double();
    pd_param_current_ = pd_param_default_;

    // 姿态关节位置参数
    this->declare_parameter("pos_stand", SimpleActionController::DEFAULT_POS_STAND);
    this->declare_parameter("pos_down", SimpleActionController::DEFAULT_POS_DOWN);
    this->declare_parameter("pos_creep", SimpleActionController::DEFAULT_POS_CREEP);
    this->declare_parameter("pos_kneel_prepare", KneelCrawlController::DEFAULT_POS_KNEEL_PREPARE);
    this->declare_parameter("pos_kneel_crawl", SimpleActionController::DEFAULT_POS_KNEEL_CRAWL);
    this->declare_parameter<double>("kneel_prepare_duration", 1.0);
    this->declare_parameter<double>("kneel_gait_period", 1.5);
    this->declare_parameter<double>("kneel_thigh_amplitude", 0.2);
    this->declare_parameter<double>("kneel_trigger_vel_x", 0.05);
    this->declare_parameter<double>("kneel_rear_thigh_amp_scale", 1.35);
    this->declare_parameter<double>("kneel_rear_calf_lift_offset", -0.08);
    this->declare_parameter<double>("kneel_stop_blend_duration", 1.0);

    simple_controller_.configure(
        this->get_parameter("pos_stand").as_double_array(),
        this->get_parameter("pos_down").as_double_array(),
        this->get_parameter("pos_creep").as_double_array(),
        this->get_parameter("pos_kneel_crawl").as_double_array(),
        pd_param_default_,
        pos_change_duration_);

    KneelCrawlConfig kneel_cfg;
    kneel_cfg.pos_kneel_prepare = this->get_parameter("pos_kneel_prepare").as_double_array();
    kneel_cfg.prepare_duration = this->get_parameter("kneel_prepare_duration").as_double();
    kneel_cfg.gait_period = this->get_parameter("kneel_gait_period").as_double();
    kneel_cfg.thigh_amp = this->get_parameter("kneel_thigh_amplitude").as_double();
    kneel_cfg.trigger_vel_x = this->get_parameter("kneel_trigger_vel_x").as_double();
    kneel_cfg.rear_thigh_amp_scale = this->get_parameter("kneel_rear_thigh_amp_scale").as_double();
    kneel_cfg.rear_calf_lift_offset = this->get_parameter("kneel_rear_calf_lift_offset").as_double();
    kneel_cfg.stop_blend_duration = this->get_parameter("kneel_stop_blend_duration").as_double();
    kneel_controller_.configure(kneel_cfg);
    kneel_controller_.reset(this->now().seconds());
}

void PosControlNode::encoder_callback(
    const robot_interfaces::msg::Encoder::SharedPtr msg) {
    for (int i = 0; i < 12; i++) {
        pos_cur_[i] = msg->qpos[i];
    }
}

void PosControlNode::high_command_callback(
    const robot_interfaces::msg::HighCommands::SharedPtr msg) {
    bool need_transition = false;
    State_e parsed_state = current_state_;
    if (try_parse_state(msg->command, parsed_state) && parsed_state != current_state_) {
        current_state_ = parsed_state;
        need_transition = true;
    }

    Policy_e parsed_policy = static_cast<Policy_e>(current_policy_);
    if (try_parse_policy(msg->policy_switch, parsed_policy) &&
        parsed_policy != static_cast<Policy_e>(current_policy_)) {
        current_policy_ = parsed_policy;
        need_transition = true;
    }

    if (need_transition) {
        reset_action_transition();
    }
}

void PosControlNode::cmd_vel_callback(
    const geometry_msgs::msg::Twist::SharedPtr msg) {
    target_velocity_ = *msg;
}

void PosControlNode::update_pos_cmd() {
    std::lock_guard<std::mutex> lk(set_pos_mutex);

    rclcpp::Time t = this->now();  // 当前时间
    double time_from_start = (t - action_start_time_).seconds();
    double t_sec = t.seconds();

    // 设置轨迹
    robot_interfaces::msg::JointCmd msg;
    bool is_rl_mode = false;

    if (simple_controller_.handles(current_state_)) {
        SimpleActionOutput out = simple_controller_.compute(
            current_state_,
            static_cast<Policy_e>(current_policy_),
            pos_cur_,
            pos_start_,
            pos_des_cur_,
            pd_param_current_,
            time_from_start);
        msg.ctrl_mode = out.ctrl_mode;
        pos_des_cur_ = out.pos_des;
        pd_param_current_ = out.pd;
    } else {
        switch (current_state_) {
            case RL_MOVE:
                is_rl_mode = true;
                for (int i = 0; i < 12; i++)
                    pos_des_cur_[i] = pos_cur_[i];
                break;
            case JUMP: {
                msg.ctrl_mode = ENABLE_MODE;
                auto pos_des_ = action_controller_.compute_action_cmd(
                    ActionType::JUMP_ADD, pos_start_, time_from_start);
                for (int i = 0; i < 12; ++i) {
                    pos_des_cur_[i] = pos_des_[i];
                }
                double pd_param[6];
                action_controller_.get_current_pd(ActionType::JUMP_ADD, pd_param);
                for (int i = 0; i < 6; ++i) {
                    pd_param_current_[i] = pd_param[i];
                }
                break;
            }
            case STRIDE: {
                msg.ctrl_mode = ENABLE_MODE;
                auto pos_des_ = action_controller_.compute_action_cmd(
                    ActionType::STRIDE_WALKING, pos_start_, time_from_start);
                for (int i = 0; i < 12; ++i) {
                    pos_des_cur_[i] = pos_des_[i];
                }
                double pd_param[6];
                action_controller_.get_current_pd(ActionType::STRIDE_WALKING, pd_param);
                for (int i = 0; i < 6; ++i) {
                    pd_param_current_[i] = pd_param[i];
                }
                break;
            }
            case SMALL_JUMP: {
                msg.ctrl_mode = ENABLE_MODE;
                auto pos_des_ = action_controller_.compute_action_cmd(
                    ActionType::SMALL_JUMP, pos_start_, time_from_start);
                for (int i = 0; i < 12; ++i) {
                    pos_des_cur_[i] = pos_des_[i];
                }
                double pd_param[6];
                action_controller_.get_current_pd(ActionType::SMALL_JUMP, pd_param);
                for (int i = 0; i < 6; ++i) {
                    pd_param_current_[i] = pd_param[i];
                }
                break;
            }
            case KNEEL_CRAWL: {
                msg.ctrl_mode = ENABLE_MODE;
                pd_param_current_ = pd_param_default_;
                pos_des_cur_ = kneel_controller_.compute(
                    pos_start_, pos_des_cur_, t_sec, time_from_start,
                    target_velocity_.linear.x);
                break;
            }
            default:
                break;
        }
    }

    if (!is_rl_mode) {
        for (int l = 0; l < 4; l++) {
            for (int j = 0; j < 3; j++) {
                msg.pos_des[3 * l + j] = pos_des_cur_[3 * l + j];
            }
            msg.kp[3 * l + 0] = pd_param_current_[0];
            msg.kp[3 * l + 1] = pd_param_current_[1];
            msg.kp[3 * l + 2] = pd_param_current_[2];
            msg.kd[3 * l + 0] = pd_param_current_[3];
            msg.kd[3 * l + 1] = pd_param_current_[4];
            msg.kd[3 * l + 2] = pd_param_current_[5];
        }
        joint_cmd_pub_->publish(msg);
    }
}

bool PosControlNode::try_parse_state(int raw_state, State_e& parsed_state) const {
    if (raw_state < STOP || raw_state > KNEEL_CRAWL) {
        RCLCPP_WARN(this->get_logger(), "Ignore invalid state command: %d", raw_state);
        return false;
    }
    parsed_state = static_cast<State_e>(raw_state);
    return true;
}

bool PosControlNode::try_parse_policy(int raw_policy, Policy_e& parsed_policy) const {
    if (raw_policy < TROT || raw_policy > KNEEL_CRAWL_POLICY) {
        RCLCPP_WARN(this->get_logger(), "Ignore invalid policy command: %d", raw_policy);
        return false;
    }
    parsed_policy = static_cast<Policy_e>(raw_policy);
    return true;
}

void PosControlNode::reset_action_transition() {
    rclcpp::Time now = this->now();
    action_start_time_ = now;
    for (int i = 0; i < 12; i++) {
        pos_start_[i] = pos_des_cur_[i];
    }
    // 重置所有动作状态
    action_controller_.reset_action(ActionType::JUMP_ADD);
    action_controller_.reset_action(ActionType::STRIDE_WALKING);
    action_controller_.reset_action(ActionType::SMALL_JUMP);
    kneel_controller_.reset(now.seconds());
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PosControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
