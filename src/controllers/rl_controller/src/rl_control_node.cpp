#include "rl_control_node.h"

#include <algorithm>
#include <chrono>

// HIMLoco black_dog 训练默认角：FL, FR, RL, RR × (hip, thigh, calf)
static const std::vector<double> DEFAULT_ANGLES_TROT = {
    0.0, -0.845, 1.497,
    0.0, -0.845, 1.497,
    0.0, -0.910, 1.469,
    0.0, -0.910, 1.469};

static const std::vector<double> DEFAULT_ANGLES_CREEP = {
    0.3, -0.4, 0.6, 0.3, -0.4, 0.6, 0.3, -0.4, 0.6, 0.3, -0.4, 0.6};

static const std::vector<double> DEFAULT_ANGLES_UPSTAIR = {
    0.1, -0.8, 1.4, 0.1, -0.8, 1.4, 0.1, -0.8, 1.4, 0.1, -0.8, 1.4};

static const std::vector<double> DEFAULT_ANGLES_KNEEL_CRAWL = {
    -0.0, -1.1, 0.8, -0.0, -1.1, 0.8, -0.0, -1.1, 0.8, -0.0, -1.1, 0.8};

RLControlNode::RLControlNode() : Node("rl_control_node") {
    state_sub_ = this->create_subscription<robot_interfaces::msg::State>(
        "/quad/test_estm_state", 10,
        std::bind(&RLControlNode::state_callback, this, std::placeholders::_1));
    encoder_sub_ = this->create_subscription<robot_interfaces::msg::Encoder>(
        "/quad/encoder", 10,
        std::bind(&RLControlNode::encoder_callback, this, std::placeholders::_1));
    high_cmd_sub_ =
        this->create_subscription<robot_interfaces::msg::HighCommands>(
            "/quad/high_command", 10,
            std::bind(&RLControlNode::high_command_callback, this,
                      std::placeholders::_1));
    action_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
        "/quad/quad_output", 10,
        std::bind(&RLControlNode::rl_action_callback, this,
                  std::placeholders::_1));

    obs_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
        "/quad/obs_data", 10);
    joint_cmd_pub_ = this->create_publisher<robot_interfaces::msg::JointCmd>(
        "/quad/joint_cmd", 10);
    policy_select_pub_ = this->create_publisher<std_msgs::msg::Int8>(
        "/quad/policy_select", 10);

    std::fill(last_action_.begin(), last_action_.end(), 0.0);
    current_state_ = STOP;
    current_policy_ = TROT;

    load_parameters();

    // 不预填充：等攒满 obs_history_length_ 帧真实观测后再开始发布
    // （预填充 0 会让策略前几帧看到虚假历史）

    const double rate = this->get_parameter("control_rate_hz").as_double();
    timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / rate),
        std::bind(&RLControlNode::update_rl_obs, this));

    RCLCPP_INFO(this->get_logger(),
                "rl_controller ready: %.0f Hz, history=%d, input_dim=%d, "
                "action_scale=%.2f, hip_reduction=%.2f",
                rate, obs_history_length_, obs_history_length_ * 45,
                control_.action_scale, control_.hip_reduction);
}

void RLControlNode::load_parameters() {
    this->declare_parameter<double>("control_rate_hz", 50.0);
    this->declare_parameter<int>("obs_history_length", 6);
    this->declare_parameter<double>("clip_observations", 100.0);
    this->declare_parameter<double>("clip_actions", 100.0);
    this->declare_parameter<double>("obs_scale_lin_vel", 2.0);
    this->declare_parameter<double>("obs_scale_ang_vel", 0.25);
    this->declare_parameter<double>("obs_scale_dof_pos", 1.0);
    this->declare_parameter<double>("obs_scale_dof_vel", 0.05);
    this->declare_parameter<double>("action_scale", 0.25);
    this->declare_parameter<double>("hip_reduction", 1.0);

    this->declare_parameter<double>("kp_hip", 0.02);
    this->declare_parameter<double>("kp_thigh", 0.02);
    this->declare_parameter<double>("kp_calf", 0.02);
    this->declare_parameter<double>("kd_hip", 3.0);
    this->declare_parameter<double>("kd_thigh", 3.0);
    this->declare_parameter<double>("kd_calf", 3.0);

    this->declare_parameter("default_angles_trot", DEFAULT_ANGLES_TROT);
    this->declare_parameter("default_angles_creep", DEFAULT_ANGLES_CREEP);
    this->declare_parameter("default_angles_upstair", DEFAULT_ANGLES_UPSTAIR);
    this->declare_parameter("default_angles_kneel_crawl",
                            DEFAULT_ANGLES_KNEEL_CRAWL);

    obs_history_length_ = this->get_parameter("obs_history_length").as_int();
    normalization_.clip_observations =
        this->get_parameter("clip_observations").as_double();
    normalization_.clip_actions =
        this->get_parameter("clip_actions").as_double();
    normalization_.obs_scales.lin_vel =
        this->get_parameter("obs_scale_lin_vel").as_double();
    normalization_.obs_scales.ang_vel =
        this->get_parameter("obs_scale_ang_vel").as_double();
    normalization_.obs_scales.dof_pos =
        this->get_parameter("obs_scale_dof_pos").as_double();
    normalization_.obs_scales.dof_vel =
        this->get_parameter("obs_scale_dof_vel").as_double();
    control_.action_scale = this->get_parameter("action_scale").as_double();
    control_.hip_reduction = this->get_parameter("hip_reduction").as_double();

    default_angles_trot_ =
        this->get_parameter("default_angles_trot").as_double_array();
    default_angles_creep_ =
        this->get_parameter("default_angles_creep").as_double_array();
    default_angles_upstair_ =
        this->get_parameter("default_angles_upstair").as_double_array();
    default_angles_kneel_crawl_ =
        this->get_parameter("default_angles_kneel_crawl").as_double_array();
    default_dof_angles_ = default_angles_trot_;
}

void RLControlNode::state_callback(
    const robot_interfaces::msg::State::SharedPtr msg) {
    sensor_.imu = msg->imu_world;
}

void RLControlNode::encoder_callback(
    const robot_interfaces::msg::Encoder::SharedPtr msg) {
    sensor_.encoder = *msg;
}

void RLControlNode::high_command_callback(
    const robot_interfaces::msg::HighCommands::SharedPtr msg) {
    current_state_ = static_cast<State_e>(msg->command);
    if (msg->policy_switch != current_policy_) {
        current_policy_ = static_cast<Policy_e>(msg->policy_switch);
        if (current_policy_ == TROT) {
            default_dof_angles_ = default_angles_trot_;
        } else if (current_policy_ == CREEP) {
            default_dof_angles_ = default_angles_creep_;
        } else if (current_policy_ == UPSTAIR) {
            default_dof_angles_ = default_angles_upstair_;
        } else if (current_policy_ == KNEEL_CRAWL_POLICY) {
            default_dof_angles_ = default_angles_kneel_crawl_;
        }

        std_msgs::msg::Int8 policy_msg;
        policy_msg.data = static_cast<int8_t>(current_policy_);
        policy_select_pub_->publish(policy_msg);
    }
    joy_.lin_x = msg->lin_x;
    joy_.lin_y = msg->lin_y;
    joy_.ang_yaw = msg->ang_yaw;
}

void RLControlNode::rl_action_callback(
    const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    std::lock_guard<std::mutex> lk(set_pos_mutex);
    if (current_state_ != RL_MOVE) {
        return;
    }
    if (msg->data.size() < 12) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "action size %zu < 12, ignored", msg->data.size());
        return;
    }

    robot_interfaces::msg::JointCmd pub_msg;
    pub_msg.ctrl_mode = ENABLE_MODE;
    std::array<double, 12> current_action;

    const double kp_hip = this->get_parameter("kp_hip").as_double();
    const double kp_thigh = this->get_parameter("kp_thigh").as_double();
    const double kp_calf = this->get_parameter("kp_calf").as_double();
    const double kd_hip = this->get_parameter("kd_hip").as_double();
    const double kd_thigh = this->get_parameter("kd_thigh").as_double();
    const double kd_calf = this->get_parameter("kd_calf").as_double();
    for (int leg = 0; leg < 4; ++leg) {
        pub_msg.kp[0 + leg * 3] = kp_hip;
        pub_msg.kp[1 + leg * 3] = kp_thigh;
        pub_msg.kp[2 + leg * 3] = kp_calf;
        pub_msg.kd[0 + leg * 3] = kd_hip;
        pub_msg.kd[1 + leg * 3] = kd_thigh;
        pub_msg.kd[2 + leg * 3] = kd_calf;
    }

    for (int i = 0; i < 12; ++i) {
        current_action[i] = std::clamp((double)msg->data[i],
                                       -normalization_.clip_actions,
                                       normalization_.clip_actions);
        last_action_[i] = current_action[i];
    }
    for (int i = 0; i < 12; ++i) {
        double action_scaled = last_action_[i] * control_.action_scale;
        if (i % 3 == 0) {  // 髋关节
            action_scaled *= control_.hip_reduction;
        }
        pub_msg.pos_des[i] = action_scaled + default_dof_angles_[i];
    }

    joint_cmd_pub_->publish(pub_msg);
}

Vec3 RLControlNode::quatRotateInverse(const Vec3& v, float x, float y, float z,
                                      float w) {
    Vec3 r{-x, -y, -z};
    Vec3 t;
    t.x = 2.0f * (r.y * v.z - r.z * v.y);
    t.y = 2.0f * (r.z * v.x - r.x * v.z);
    t.z = 2.0f * (r.x * v.y - r.y * v.x);

    Vec3 out;
    out.x = v.x + w * t.x + (r.y * t.z - r.z * t.y);
    out.y = v.y + w * t.y + (r.z * t.x - r.x * t.z);
    out.z = v.z + w * t.z + (r.x * t.y - r.y * t.x);
    return out;
}

void RLControlNode::update_rl_obs() {
    std::array<double, 45> obs;

    cmd_.x = joy_.lin_x;
    cmd_.y = joy_.lin_y;
    cmd_.dyaw = joy_.ang_yaw;

    // 0-2: 控制指令
    obs[0] = cmd_.x * normalization_.obs_scales.lin_vel;
    obs[1] = cmd_.y * normalization_.obs_scales.lin_vel;
    obs[2] = cmd_.dyaw * normalization_.obs_scales.ang_vel;

    // 3-5: 机体角速度
    obs[3] = sensor_.imu.ang_vel[0] * normalization_.obs_scales.ang_vel;
    obs[4] = sensor_.imu.ang_vel[1] * normalization_.obs_scales.ang_vel;
    obs[5] = sensor_.imu.ang_vel[2] * normalization_.obs_scales.ang_vel;

    // 6-8: 重力在机体系投影
    Vec3 g_world = {0.0f, 0.0f, -1.0f};
    Vec3 g_body = quatRotateInverse(g_world, sensor_.imu.x, sensor_.imu.y,
                                    sensor_.imu.z, sensor_.imu.w);
    obs[6] = g_body.x;
    obs[7] = g_body.y;
    obs[8] = g_body.z;

    // 9-20: 相对默认角度的关节位置
    for (int i = 0; i < 12; ++i) {
        obs[9 + i] = (sensor_.encoder.qpos[i] - default_dof_angles_[i]) *
                     normalization_.obs_scales.dof_pos;
    }
    // 21-32: 关节速度
    for (int i = 0; i < 12; ++i) {
        obs[21 + i] =
            sensor_.encoder.qvel[i] * normalization_.obs_scales.dof_vel;
    }
    // 33-44: 上一步 action
    std::copy(last_action_.begin(), last_action_.end(), obs.begin() + 33);

    obs_queue_.push_front(obs);
    if (obs_queue_.size() > (size_t)obs_history_length_) {
        obs_queue_.pop_back();
    }

    if (obs_queue_.size() == (size_t)obs_history_length_) {
        std_msgs::msg::Float32MultiArray obs_msg;
        obs_msg.data.reserve(obs_history_length_ * 45);
        for (const auto& frame : obs_queue_) {
            for (double val : frame) {
                obs_msg.data.push_back(static_cast<float>(val));
            }
        }
        obs_pub_->publish(obs_msg);
    }
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RLControlNode>());
    rclcpp::shutdown();
    return 0;
}
