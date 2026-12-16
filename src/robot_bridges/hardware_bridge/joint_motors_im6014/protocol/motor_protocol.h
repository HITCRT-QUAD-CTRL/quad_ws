#ifndef JOINT_MOTORS_IM6014_MOTOR_PROTOCOL_H
#define JOINT_MOTORS_IM6014_MOTOR_PROTOCOL_H

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace joint_motors_im6014 {

constexpr size_t CONTROL_PACKET_SIZE = 20;
constexpr size_t FEEDBACK_PACKET_SIZE = 26;
constexpr uint8_t CONTROL_HEADER0 = 0xFE;
constexpr uint8_t CONTROL_HEADER1 = 0xEE;
constexpr uint8_t FEEDBACK_HEADER0 = 0xFC;
constexpr uint8_t FEEDBACK_HEADER1 = 0xEE;

// 正常工作模式：失能、FOC 使能。
constexpr uint8_t MOTOR_MODE_DISABLE = 0;
constexpr uint8_t MOTOR_MODE_ENABLE = 1;

// 清除故障和复位共用模式字段，厂商示例中分别写入 6 和 7。
constexpr uint8_t CLEAR_FAULT_COMMAND_MODE = 6;
constexpr uint8_t RESET_COMMAND_MODE = 7;

using ControlPacket = std::array<uint8_t, CONTROL_PACKET_SIZE>;

/**
 * @brief 电机反馈数据（已换算为输出端物理量）
 */
struct MotorFeedback {
    uint8_t motor_id = 0;
    uint8_t mode = 0;
    uint8_t timeout = 0;
    int8_t temp_driver = 0;
    uint8_t temp_winding = 0;
    float voltage = 0.0f;
    float torque = 0.0f;
    float speed = 0.0f;
    float position = 0.0f;
    uint32_t error_code = 0;
    uint8_t warning_code = 0;
};

/**
 * @brief IM6014 协议编解码
 *
 * 负责完整数据包的构建、包头和 CRC 校验、物理量单位换算。
 */
class MotorProtocol {
   public:
    MotorProtocol() = default;

    /** @brief 构建包含包头和 CRC 的 20 字节控制包 */
    ControlPacket buildControlPacket(uint8_t motor_id, uint8_t mode,
                                     bool timeout, float torque, float speed,
                                     float position, float kp, float kd) const;

    /** @brief 构建包含包头和 CRC 的清除故障包 */
    ControlPacket buildClearPacket(uint8_t motor_id) const;

    /** @brief 构建包含包头和 CRC 的复位包 */
    ControlPacket buildResetPacket(uint8_t motor_id) const;

    /**
     * @brief 校验并解析完整的 26 字节反馈包
     * @return 长度、包头或 CRC 错误时返回空
     */
    std::optional<MotorFeedback> parseFeedbackPacket(
        const std::vector<uint8_t>& data) const;

    /** @brief 把故障码转换为可读描述 */
    static std::string getErrorDescription(uint32_t error_code);

    /** @brief 把警告码转换为可读描述 */
    static std::string getWarningDescription(uint8_t warning_code);

   private:
    /** @brief 计算协议使用的 CRC32 */
    static uint32_t calculateCRC32(const uint8_t* data, size_t len);

    /** @brief 限制浮点数范围 */
    static float clamp(float value, float min_val, float max_val);

    /** @brief 限制到 int16 范围 */
    static int16_t clampToInt16(int32_t value);

    /** @brief 限制到 int32 范围 */
    static int32_t clampToInt32(int64_t value);

    static constexpr double PROTOCOL_RATIO = 38.0 / 3.0;
    static constexpr double PI = 3.14159265358979323846;
};

}  // namespace joint_motors_im6014

#endif  // JOINT_MOTORS_IM6014_MOTOR_PROTOCOL_H
