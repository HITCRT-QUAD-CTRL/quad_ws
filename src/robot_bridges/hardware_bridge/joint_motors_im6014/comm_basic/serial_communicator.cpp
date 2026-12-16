#include "serial_communicator.h"

#include <array>

namespace joint_motors_im6014 {

// 保存包头格式和完整数据包长度。
SerialCommunicator::SerialCommunicator(uint8_t header0, uint8_t header1,
                                       size_t packet_size)
    : header0_(header0), header1_(header1), packet_size_(packet_size) {}

// 打开底层串口。
bool SerialCommunicator::open(const std::string& port, int baudrate,
                              double timeout_sec, std::string* error) {
    return serial_port_.open(port, baudrate, timeout_sec, error);
}

// 关闭串口并丢弃未处理的数据。
void SerialCommunicator::close() {
    serial_port_.close();
    receive_buffer_.clear();
}

// 返回串口是否处于打开状态。
bool SerialCommunicator::isOpen() const {
    return serial_port_.isOpen();
}

// 返回驱动实际接受的波特率。
int SerialCommunicator::actualBaudrate() const {
    return serial_port_.actualBaudrate();
}

// 把一帧完整数据交给底层串口发送。
bool SerialCommunicator::sendPacket(const uint8_t* data, size_t size,
                                    std::string* error) {
    return serial_port_.write(data, size, error);
}

// 非阻塞读取串口字节，再从缓冲区取出所有完整数据包。
std::vector<std::vector<uint8_t>> SerialCommunicator::receivePackets(
    const PacketChecker& checkPacket, std::string* error) {
    if (error != nullptr) {
        error->clear();
    }
    if (!serial_port_.isOpen()) {
        if (error != nullptr) {
            *error = "port not open";
        }
        return {};
    }

    std::array<uint8_t, 512> buffer{};
    while (true) {
        size_t bytes_read = 0;
        std::string read_error;
        const auto status =
            serial_port_.read(buffer.data(), buffer.size(), &bytes_read,
                              &read_error);
        if (status == SerialPort::ReadStatus::kOk && bytes_read > 0) {
            appendBytes(buffer.data(), bytes_read);
            continue;
        }
        if (status == SerialPort::ReadStatus::kWouldBlock) {
            break;
        }
        if (error != nullptr) {
            *error = read_error;
        }
        break;
    }

    return takePackets(checkPacket);
}

// 返回累计的有效包和丢弃统计。
PacketStats SerialCommunicator::stats() const {
    return stats_;
}

// 把新收到的字节追加到接收缓冲。
void SerialCommunicator::appendBytes(const uint8_t* data, size_t size) {
    if (data == nullptr || size == 0) {
        return;
    }
    receive_buffer_.insert(receive_buffer_.end(), data, data + size);
}

// 查找包头并拆出完整数据包，处理半包、粘包和错误重同步。
std::vector<std::vector<uint8_t>> SerialCommunicator::takePackets(
    const PacketChecker& checkPacket) {
    std::vector<std::vector<uint8_t>> packets;

    while (!receive_buffer_.empty()) {
        size_t header_pos = receive_buffer_.size();
        for (size_t i = 0; i + 1 < receive_buffer_.size(); ++i) {
            if (receive_buffer_[i] == header0_ &&
                receive_buffer_[i + 1] == header1_) {
                header_pos = i;
                break;
            }
        }

        // 找不到包头时丢弃无效字节，只保留末尾可能是包头首字节的内容。
        if (header_pos == receive_buffer_.size()) {
            const size_t keep = receive_buffer_.back() == header0_ ? 1 : 0;
            const size_t drop = receive_buffer_.size() - keep;
            stats_.discarded_bytes += drop;
            receive_buffer_.erase(
                receive_buffer_.begin(),
                receive_buffer_.begin() + static_cast<long>(drop));
            break;
        }

        if (header_pos > 0) {
            stats_.discarded_bytes += header_pos;
            receive_buffer_.erase(
                receive_buffer_.begin(),
                receive_buffer_.begin() + static_cast<long>(header_pos));
        }

        // 不足一个完整数据包时保留数据，等待下一次读取。
        if (receive_buffer_.size() < packet_size_) {
            break;
        }

        const std::vector<uint8_t> packet(
            receive_buffer_.begin(),
            receive_buffer_.begin() + static_cast<long>(packet_size_));

        // 检查不通过时只丢弃一个字节，再重新寻找包头。
        if (checkPacket && !checkPacket(packet)) {
            ++stats_.rejected_packets;
            ++stats_.discarded_bytes;
            receive_buffer_.erase(receive_buffer_.begin());
            continue;
        }

        ++stats_.valid_packets;
        packets.push_back(packet);
        receive_buffer_.erase(
            receive_buffer_.begin(),
            receive_buffer_.begin() + static_cast<long>(packet_size_));
    }

    return packets;
}

}  // namespace joint_motors_im6014
