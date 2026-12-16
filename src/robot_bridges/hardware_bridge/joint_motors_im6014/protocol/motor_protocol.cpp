#include "motor_protocol.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace joint_motors_im6014 {
namespace {

/**
 * @brief 生成 CRC32 查表
 */
constexpr std::array<uint32_t, 256> makeCrc32Table() {
    std::array<uint32_t, 256> table{};
    for (uint32_t i = 0; i < table.size(); ++i) {
        uint32_t value = i << 24;
        for (int bit = 0; bit < 8; ++bit) {
            if (value & 0x80000000u) {
                value = (value << 1) ^ 0x04C11DB7u;
            } else {
                value <<= 1;
            }
        }
        table[i] = value;
    }
    return table;
}

constexpr std::array<uint32_t, 256> CRC32_TABLE = makeCrc32Table();

// 按小端写入 16 位整数。
void putU16(uint8_t* dst, uint16_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFFu);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
}

// 按小端写入 32 位整数。
void putU32(uint8_t* dst, uint32_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFFu);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFFu);
}

// 按小端读取 16 位整数。
uint16_t getU16(const uint8_t* src) {
    return static_cast<uint16_t>(src[0]) |
           (static_cast<uint16_t>(src[1]) << 8);
}

// 按小端读取 32 位整数。
uint32_t getU32(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

}  // namespace

// 限制物理量范围、换算整数并生成完整控制包。
ControlPacket MotorProtocol::buildControlPacket(
    uint8_t motor_id, uint8_t mode, bool timeout, float torque, float speed,
    float position, float kp, float kd) const {
    motor_id = std::min<uint8_t>(motor_id, 15u);
    mode = std::min<uint8_t>(mode, 7u);
    const uint8_t timeout_bit = timeout ? 1u : 0u;

    kp = clamp(kp, 0.0f, 410.725243f);
    kd = clamp(kd, 0.0f, 102.681311f);
    torque = clamp(torque, -162.133333f, 162.128385f);
    speed = clamp(speed, -253.972964f, 253.965213f);
    position = clamp(position, -32508.539391f, 32508.539376f);

    const uint8_t mode_byte = static_cast<uint8_t>(
        (motor_id & 0x0Fu) | ((mode & 0x07u) << 4) | (timeout_bit << 7));

    const int16_t k_pos_val = clampToInt16(static_cast<int32_t>(
        std::round(kp / (PROTOCOL_RATIO * PROTOCOL_RATIO) * 12800.0)));
    const int16_t k_spd_val = clampToInt16(static_cast<int32_t>(
        std::round(kd / (PROTOCOL_RATIO * PROTOCOL_RATIO) * 51200.0)));
    const int32_t pos_des_val = clampToInt32(static_cast<int64_t>(
        std::round(position * PROTOCOL_RATIO * 32768.0 / PI / 2.0)));
    const int16_t spd_des_val = clampToInt16(static_cast<int32_t>(
        std::round(speed * PROTOCOL_RATIO * 64.0 / PI / 2.0)));
    const int16_t tor_des_val = clampToInt16(static_cast<int32_t>(
        std::round(torque / PROTOCOL_RATIO * 2560.0)));

    ControlPacket packet{};
    packet[0] = CONTROL_HEADER0;
    packet[1] = CONTROL_HEADER1;
    packet[2] = mode_byte;
    packet[3] = 0x00;

    putU16(&packet[4], static_cast<uint16_t>(tor_des_val));
    putU16(&packet[6], static_cast<uint16_t>(spd_des_val));
    putU32(&packet[8], static_cast<uint32_t>(pos_des_val));
    putU16(&packet[12], static_cast<uint16_t>(k_pos_val));
    putU16(&packet[14], static_cast<uint16_t>(k_spd_val));

    const uint32_t crc = calculateCRC32(packet.data(), 16);
    putU32(&packet[16], crc);
    return packet;
}

// 生成清除故障包：模式字段写厂商命令值 6，扭矩字段为 -256。
ControlPacket MotorProtocol::buildClearPacket(uint8_t motor_id) const {
    motor_id = std::min<uint8_t>(motor_id, 15u);

    ControlPacket packet{};
    packet[0] = CONTROL_HEADER0;
    packet[1] = CONTROL_HEADER1;
    packet[2] = static_cast<uint8_t>((motor_id & 0x0Fu) |
                                     (CLEAR_FAULT_COMMAND_MODE << 4));
    packet[3] = 0x00;
    putU16(&packet[4], static_cast<uint16_t>(static_cast<int16_t>(-256)));

    const uint32_t crc = calculateCRC32(packet.data(), 16);
    putU32(&packet[16], crc);
    return packet;
}

// 生成复位包：模式字段写厂商命令值 7。
ControlPacket MotorProtocol::buildResetPacket(uint8_t motor_id) const {
    motor_id = std::min<uint8_t>(motor_id, 15u);

    ControlPacket packet{};
    packet[0] = CONTROL_HEADER0;
    packet[1] = CONTROL_HEADER1;
    packet[2] = static_cast<uint8_t>((motor_id & 0x0Fu) |
                                     (RESET_COMMAND_MODE << 4));
    packet[3] = 0x00;

    const uint32_t crc = calculateCRC32(packet.data(), 16);
    putU32(&packet[16], crc);
    return packet;
}

// 检查包头和 CRC 后解析反馈字段并换算单位。
std::optional<MotorFeedback> MotorProtocol::parseFeedbackPacket(
    const std::vector<uint8_t>& data) const {
    if (data.size() != FEEDBACK_PACKET_SIZE) {
        return std::nullopt;
    }
    if (data[0] != FEEDBACK_HEADER0 || data[1] != FEEDBACK_HEADER1) {
        return std::nullopt;
    }

    const uint32_t crc_received = getU32(&data[22]);
    const uint32_t crc_computed = calculateCRC32(&data[2], 20);
    if (crc_received != crc_computed) {
        return std::nullopt;
    }

    const uint8_t* raw = data.data();
    MotorFeedback feedback;
    const uint8_t mode_byte = raw[2];
    feedback.motor_id = mode_byte & 0x0Fu;
    feedback.mode = (mode_byte >> 4) & 0x07u;
    feedback.timeout = (mode_byte >> 7) & 0x01u;
    feedback.temp_driver = static_cast<int8_t>(raw[3]);
    feedback.temp_winding = raw[4];
    feedback.voltage = static_cast<float>(raw[5]) / 2.0f;

    const int16_t torque_raw = static_cast<int16_t>(getU16(&raw[6]));
    const int16_t speed_raw = static_cast<int16_t>(getU16(&raw[8]));
    const int32_t pos_raw = static_cast<int32_t>(getU32(&raw[10]));

    feedback.torque =
        static_cast<float>(torque_raw) / 2560.0f * static_cast<float>(PROTOCOL_RATIO);
    feedback.speed = static_cast<float>(
        (static_cast<double>(speed_raw) / 64.0) * 2.0 * PI / PROTOCOL_RATIO);
    feedback.position = static_cast<float>(
        (2.0 * PI * static_cast<double>(pos_raw) / 32768.0) / PROTOCOL_RATIO);

    feedback.error_code = getU32(&raw[14]);
    const uint16_t res_exflag = getU16(&raw[18]);
    feedback.warning_code = static_cast<uint8_t>((res_exflag >> 13) & 0x07u);
    return feedback;
}

// 按厂商算法计算 CRC32。
uint32_t MotorProtocol::calculateCRC32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    size_t i = 0;

    while (i + 3 < len) {
        const uint8_t b0 = data[i + 3];
        const uint8_t b1 = data[i + 2];
        const uint8_t b2 = data[i + 1];
        const uint8_t b3 = data[i];

        crc = CRC32_TABLE[(crc >> 24) ^ b0] ^ ((crc << 8) & 0xFFFFFFFFu);
        crc = CRC32_TABLE[(crc >> 24) ^ b1] ^ ((crc << 8) & 0xFFFFFFFFu);
        crc = CRC32_TABLE[(crc >> 24) ^ b2] ^ ((crc << 8) & 0xFFFFFFFFu);
        crc = CRC32_TABLE[(crc >> 24) ^ b3] ^ ((crc << 8) & 0xFFFFFFFFu);
        i += 4;
    }
    return crc;
}

// 把浮点数限制到指定区间。
float MotorProtocol::clamp(float value, float min_val, float max_val) {
    return std::max(min_val, std::min(max_val, value));
}

// 把整数限制到 int16 范围。
int16_t MotorProtocol::clampToInt16(int32_t value) {
    return static_cast<int16_t>(
        std::max(-32768, std::min(32767, static_cast<int>(value))));
}

// 把整数限制到 int32 范围。
int32_t MotorProtocol::clampToInt32(int64_t value) {
    return static_cast<int32_t>(std::max(
        INT64_C(-2147483648), std::min(INT64_C(2147483647), value)));
}

// 按位拼接故障码对应的英文描述。
std::string MotorProtocol::getErrorDescription(uint32_t error_code) {
    if (error_code == 0) {
        return "Normal";
    }

    std::ostringstream oss;
    if (error_code & 0x00000001) oss << "Overcurrent ";
    if (error_code & 0x00000002) oss << "Transient overvoltage ";
    if (error_code & 0x00000004) oss << "Persistent overvoltage ";
    if (error_code & 0x00000008) oss << "Transient undervoltage ";
    if (error_code & 0x00000010) oss << "Chip overheat ";
    if (error_code & 0x00000020) oss << "MOS overheat/cold ";
    if (error_code & 0x00000040) oss << "MOS temperature abnormal ";
    if (error_code & 0x00000100) oss << "Housing temperature abnormal ";
    if (error_code & 0x00000200) oss << "Winding overheat ";
    if (error_code & 0x00000400) oss << "Rotor encoder1 error ";
    if (error_code & 0x00001000) oss << "Output encoder error ";
    if (error_code & 0x00002000) oss << "Storage data error ";
    if (error_code & 0x00004000) oss << "Abnormal reset ";
    if (error_code & 0x00010000) oss << "Chip verification error ";
    if (error_code & 0x00020000) oss << "Calibration mode ";
    if (error_code & 0x00080000) oss << "Driver version too low ";
    if (error_code & 0x00100000) oss << "Firmware model error ";
    if (error_code & 0x00400000) oss << "Hardware overcurrent ";
    return oss.str();
}

// 按位拼接警告码对应的英文描述。
std::string MotorProtocol::getWarningDescription(uint8_t warning_code) {
    if (warning_code == 0) {
        return "Normal";
    }

    std::ostringstream oss;
    if (warning_code & 0x01) oss << "Low voltage power abnormal ";
    return oss.str();
}

}  // namespace joint_motors_im6014
