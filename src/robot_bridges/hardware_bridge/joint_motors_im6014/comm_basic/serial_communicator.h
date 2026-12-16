#ifndef JOINT_MOTORS_IM6014_SERIAL_COMMUNICATOR_H
#define JOINT_MOTORS_IM6014_SERIAL_COMMUNICATOR_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "serial_port.h"

namespace joint_motors_im6014 {

struct PacketStats {
    uint64_t valid_packets = 0;
    uint64_t rejected_packets = 0;
    uint64_t discarded_bytes = 0;
};

/**
 * @brief 串口通讯：字节收发、数据包缓冲、拆包和粘包处理
 *
 * 对外只提供“发送一个完整包”和“收取完整包”两个主要操作。
 * 包头和 CRC 是否正确由外部传入的检查函数判断。
 */
class SerialCommunicator {
   public:
    using PacketChecker = std::function<bool(const std::vector<uint8_t>&)>;

    /**
     * @brief 配置包头和完整数据包长度
     */
    SerialCommunicator(uint8_t header0, uint8_t header1, size_t packet_size);

    /**
     * @brief 打开串口并配置波特率
     */
    bool open(const std::string& port, int baudrate, double timeout_sec = 0.2,
              std::string* error = nullptr);

    /**
     * @brief 关闭串口并清空接收缓冲
     */
    void close();

    /**
     * @brief 返回串口是否已打开
     */
    bool isOpen() const;

    /**
     * @brief 返回实际生效的波特率
     */
    int actualBaudrate() const;

    /**
     * @brief 将一帧完整数据写入串口
     */
    bool sendPacket(const uint8_t* data, size_t size,
                    std::string* error = nullptr);

    /**
     * @brief 读取当前可用串口数据并取出所有完整且检查通过的数据包
     * @param checkPacket 检查完整数据包是否有效
     * @param error 读取失败或断开时填写错误信息
     */
    std::vector<std::vector<uint8_t>> receivePackets(
        const PacketChecker& checkPacket, std::string* error = nullptr);

    /**
     * @brief 返回累计的有效包和丢弃统计
     */
    PacketStats stats() const;

   private:
    /**
     * @brief 把新字节追加到接收缓冲
     */
    void appendBytes(const uint8_t* data, size_t size);

    /**
     * @brief 从接收缓冲中拆出所有检查通过的数据包
     */
    std::vector<std::vector<uint8_t>> takePackets(
        const PacketChecker& checkPacket);

    SerialPort serial_port_;
    uint8_t header0_ = 0;
    uint8_t header1_ = 0;
    size_t packet_size_ = 0;
    std::vector<uint8_t> receive_buffer_;
    PacketStats stats_{};
};

}  // namespace joint_motors_im6014

#endif  // JOINT_MOTORS_IM6014_SERIAL_COMMUNICATOR_H
