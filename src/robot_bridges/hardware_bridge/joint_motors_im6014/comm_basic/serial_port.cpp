#include "serial_port.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

// Linux <termios.h> 不提供 4000000 / 6000000 等非标准波特率，
// 需要 termios2 + BOTHER。此处自行声明以避免与 <termios.h> 冲突。
struct termios2 {
    tcflag_t c_iflag;
    tcflag_t c_oflag;
    tcflag_t c_cflag;
    tcflag_t c_lflag;
    cc_t c_line;
    cc_t c_cc[19];
    speed_t c_ispeed;
    speed_t c_ospeed;
};

#ifndef BOTHER
#define BOTHER 0010000
#endif

#define TCGETS2_ _IOR('T', 0x2A, struct termios2)
#define TCSETS2_ _IOW('T', 0x2B, struct termios2)

namespace joint_motors_im6014 {

// 析构时自动关闭串口。
SerialPort::~SerialPort() {
    close();
}

// 打开设备并调用串口配置。
bool SerialPort::open(const std::string& port, int baudrate,
                      double timeout_sec, std::string* error) {
    close();

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        if (error != nullptr) {
            *error = "failed to open " + port + ": " + std::strerror(errno);
        }
        return false;
    }

    if (!configurePort(baudrate, timeout_sec, error)) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    return true;
}

// 关闭设备并清除状态。
void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    actual_baudrate_ = 0;
}

// 判断串口是否处于打开状态。
bool SerialPort::isOpen() const {
    return fd_ >= 0;
}

// 返回驱动实际接受的波特率。
int SerialPort::actualBaudrate() const {
    return actual_baudrate_;
}

// 设置原始模式、非标准波特率并回读确认。
bool SerialPort::configurePort(int baudrate, double timeout_sec,
                               std::string* error) {
    termios2 tio{};
    if (ioctl(fd_, TCGETS2_, &tio) < 0) {
        if (error != nullptr) {
            *error = std::string("failed to get port state: ") +
                     std::strerror(errno);
        }
        return false;
    }

    // 原始模式：8N1，无流控，无输入输出加工。
    tio.c_cflag &= ~(CBAUD | CSIZE | PARENB | CSTOPB | CRTSCTS);
    tio.c_cflag |= BOTHER | CS8 | CLOCAL | CREAD;
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_lflag = 0;
    tio.c_line = 0;

    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] =
        static_cast<cc_t>(std::max(1, static_cast<int>(timeout_sec * 10)));

    tio.c_ispeed = static_cast<speed_t>(baudrate);
    tio.c_ospeed = static_cast<speed_t>(baudrate);

    if (ioctl(fd_, TCSETS2_, &tio) < 0) {
        if (error != nullptr) {
            *error = "failed to set baudrate " + std::to_string(baudrate) +
                     ": " + std::strerror(errno);
        }
        return false;
    }

    // 有些驱动会静默钳位到实际支持的波特率，必须回读确认。
    termios2 actual{};
    if (ioctl(fd_, TCGETS2_, &actual) == 0) {
        const auto requested = static_cast<speed_t>(baudrate);
        if (actual.c_ispeed != requested || actual.c_ospeed != requested) {
            if (error != nullptr) {
                *error = "baudrate clamped: requested " +
                         std::to_string(baudrate) + ", actual " +
                         std::to_string(actual.c_ospeed);
            }
            return false;
        }
        actual_baudrate_ = static_cast<int>(actual.c_ospeed);
    } else {
        actual_baudrate_ = baudrate;
    }

    tcflush(fd_, TCIOFLUSH);
    return true;
}

// 循环写入全部字节，发送缓冲满时短暂等待。
bool SerialPort::write(const uint8_t* data, size_t size, std::string* error) {
    if (fd_ < 0) {
        if (error != nullptr) {
            *error = "port not open";
        }
        return false;
    }
    if (data == nullptr || size == 0) {
        return true;
    }

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    size_t written = 0;

    while (written < size) {
        const ssize_t n =
            ::write(fd_, data + written, size - written);
        if (n > 0) {
            written += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            const auto remaining = std::chrono::duration_cast<
                std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now());
            if (remaining.count() <= 0) {
                if (error != nullptr) {
                    *error = "write timeout";
                }
                return false;
            }
            pollfd pfd{};
            pfd.fd = fd_;
            pfd.events = POLLOUT;
            const int ret = ::poll(&pfd, 1, static_cast<int>(remaining.count()));
            if (ret > 0 && (pfd.revents & POLLOUT) != 0) {
                continue;
            }
            if (ret > 0 &&
                (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                if (error != nullptr) {
                    *error = "serial device disconnected";
                }
                return false;
            }
            if (error != nullptr) {
                *error = "write timeout";
            }
            return false;
        }
        if (error != nullptr) {
            *error = std::string("write failed: ") + std::strerror(errno);
        }
        return false;
    }
    return true;
}

// 非阻塞读取一次，并区分无数据、断开和错误。
SerialPort::ReadStatus SerialPort::read(uint8_t* buffer, size_t capacity,
                                        size_t* bytes_read,
                                        std::string* error) {
    if (bytes_read != nullptr) {
        *bytes_read = 0;
    }
    if (fd_ < 0) {
        if (error != nullptr) {
            *error = "port not open";
        }
        return ReadStatus::kDisconnected;
    }
    if (buffer == nullptr || capacity == 0) {
        return ReadStatus::kWouldBlock;
    }

    while (true) {
        const ssize_t n = ::read(fd_, buffer, capacity);
        if (n > 0) {
            if (bytes_read != nullptr) {
                *bytes_read = static_cast<size_t>(n);
            }
            return ReadStatus::kOk;
        }
        if (n == 0) {
            return ReadStatus::kWouldBlock;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return ReadStatus::kWouldBlock;
        }
        if (errno == EIO || errno == ENXIO || errno == EBADF ||
            errno == ENODEV) {
            if (error != nullptr) {
                *error = "serial device disconnected: " +
                         std::string(std::strerror(errno));
            }
            return ReadStatus::kDisconnected;
        }
        if (error != nullptr) {
            *error = std::string("read failed: ") + std::strerror(errno);
        }
        return ReadStatus::kError;
    }
}

}  // namespace joint_motors_im6014
