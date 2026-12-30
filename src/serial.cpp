#include "serial.h"

#include <cerrno>
#include <cstring>
#include <iostream>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

SerialPort::SerialPort() = default;

SerialPort::~SerialPort()
{
    if (fd >= 0)
        ::close(fd);
}

bool SerialPort::open(const std::string& port)
{
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }

    fd = ::open(
        port.c_str(),
        O_RDWR | O_NOCTTY | O_NONBLOCK);

    if (fd < 0) {
        lastError =
            std::string("open serial failed: ") +
            std::strerror(errno);
        return false;
    }

    return true;
}

bool SerialPort::configure(int baudrate)
{
    if (fd < 0) {
        lastError = "serial is not open";
        return false;
    }

    speed_t speed = 0;

    switch (baudrate) {
    case 9600:
        speed = B9600;
        break;
    case 115200:
        speed = B115200;
        break;
    case 230400:
        speed = B230400;
        break;
    default:
        lastError = "unsupported baudrate";
        return false;
    }

    termios options{};

    if (::tcgetattr(fd, &options) < 0) {
        lastError =
            std::string("tcgetattr failed: ") +
            std::strerror(errno);
        return false;
    }

    ::cfmakeraw(&options);

    options.c_cflag |= CLOCAL | CREAD;
    options.c_cflag &= static_cast<tcflag_t>(~CSIZE);
    options.c_cflag |= CS8;
    options.c_cflag &= static_cast<tcflag_t>(~PARENB);
    options.c_cflag &= static_cast<tcflag_t>(~CSTOPB);
    options.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;

    if (::cfsetispeed(&options, speed) < 0 ||
        ::cfsetospeed(&options, speed) < 0) {
        lastError =
            std::string("set baudrate failed: ") +
            std::strerror(errno);
        return false;
    }

    if (::tcsetattr(fd, TCSANOW, &options) < 0) {
        lastError =
            std::string("tcsetattr failed: ") +
            std::strerror(errno);
        return false;
    }

    ::tcflush(fd, TCIFLUSH);

    std::cout << "Serial configured: "
              << baudrate << " 8N1\n";

    return true;
}

bool SerialPort::writeAll(
    const std::uint8_t* data,
    std::size_t len)
{
    std::size_t offset = 0;

    while (offset < len) {
        const ssize_t n = ::write(
            fd,
            data + offset,
            len - offset);

        if (n > 0) {
            offset += static_cast<std::size_t>(n);
            continue;
        }

        if (n == 0) {
            lastError = "serial write returned zero";
            return false;
        }

        if (errno == EINTR)
            continue;

        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLOUT;

            int result = 0;
            do {
                result = ::poll(&pfd, 1, 200);
            } while (result < 0 && errno == EINTR);

            if (result > 0 && (pfd.revents & POLLOUT))
                continue;

            lastError = result == 0
                ? "serial write timeout"
                : "serial poll write failed";
            return false;
        }

        lastError =
            std::string("serial write failed: ") +
            std::strerror(errno);
        return false;
    }

    return true;
}

bool SerialPort::sendRawFrame(
    const std::uint8_t* data,
    std::size_t len)
{
    if (data == nullptr || len == 0) {
        lastError = "invalid frame";
        return false;
    }

    return writeAll(data, len);
}

int SerialPort::waitReadable(int timeoutMs)
{
    if (fd < 0) {
        lastError = "serial is not open";
        return -1;
    }

    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;

    int result = 0;
    do {
        result = ::poll(&pfd, 1, timeoutMs);
    } while (result < 0 && errno == EINTR);

    if (result < 0) {
        lastError =
            std::string("serial poll failed: ") +
            std::strerror(errno);
    }

    return result;
}
