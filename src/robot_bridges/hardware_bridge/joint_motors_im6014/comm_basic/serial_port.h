#ifndef JOINT_MOTORS_IM6014_SERIAL_PORT_H
#define JOINT_MOTORS_IM6014_SERIAL_PORT_H

#include <cstddef>
#include <cstdint>
#include <string>

namespace joint_motors_im6014 {

/**
 * @brief 串口字节收发
 *
 * 只负责打开、配置、读写和关闭串口，不识别电机协议，也不创建线程。
 * 一个实例只应由一个线程使用。
 */
class SerialPort {
   public:
    enum class ReadStatus {
        kOk,
        kWouldBlock,
        kDisconnected,
        kError,
    };

    SerialPort() = default;

    /** @brief 析构时自动关闭串口 */
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    /** @brief 打开串口并完成原始模式配置 */
    bool open(const std::string& port, int baudrate, double timeout_sec = 0.2,
              std::string* error = nullptr);

    /** @brief 关闭串口 */
    void close();

    /** @brief 返回串口是否已打开 */
    bool isOpen() const;

    /** @brief 返回配置后回读确认的实际波特率 */
    int actualBaudrate() const;

    /** @brief 将指定字节完整写入串口 */
    bool write(const uint8_t* data, size_t size, std::string* error = nullptr);

    /** @brief 非阻塞读取当前可用字节 */
    ReadStatus read(uint8_t* buffer, size_t capacity, size_t* bytes_read,
                    std::string* error = nullptr);

   private:
    /** @brief 配置波特率、8N1 原始模式和缓冲清理 */
    bool configurePort(int baudrate, double timeout_sec, std::string* error);

    int fd_ = -1;
    int actual_baudrate_ = 0;
};

}  // namespace joint_motors_im6014

#endif  // JOINT_MOTORS_IM6014_SERIAL_PORT_H
