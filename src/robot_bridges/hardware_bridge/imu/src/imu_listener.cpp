#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/state.hpp"

void topic_callback(const robot_interfaces::msg::State::SharedPtr msg) {
    static int i = 0;
    if (i++ % 100) {
        return;
    }
    RCLCPP_INFO(rclcpp::get_logger("imu_listener"),
                "\n"
                "orientation [rad]:\n"
                "  x: %.18f\n"
                "  y: %.18f\n"
                "  z: %.18f\n"
                "  w: %.18f\n"
                "angular_velocity [rad/s]:\n"
                "  x: %.18f\n"
                "  y: %.18f\n"
                "  z: %.18f",
                msg->imu_world.x, msg->imu_world.y, msg->imu_world.z,
                msg->imu_world.w, msg->imu_world.ang_vel[0],
                msg->imu_world.ang_vel[1], msg->imu_world.ang_vel[2]);
}

int main(int argc, const char* argv[]) {
    rclcpp::init(argc, argv);
    {
        auto node = std::make_shared<rclcpp::Node>("imu_listener");
        auto imu_sub =
            node->create_subscription<robot_interfaces::msg::State>(
                "/quad/test_estm_state", 10, topic_callback);
        rclcpp::spin(node);
    }
    rclcpp::shutdown();

    return 0;
}
