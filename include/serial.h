#ifndef SERIAL_H
#define SERIAL_H

#include <cstddef>
#include <cstdint>
#include <string>

class SerialPort {
public:
    SerialPort();
    ~SerialPort();

    // 禁止拷贝，防止同一个 fd 被重复 close。
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    bool open(const std::string& port);
    bool configure(int baudrate);

    int nativeHandle() const
    {
        return fd;
    }

    bool sendRawFrame(const std::uint8_t* data, std::size_t len);

    // 等待串口可读，timeoutMs 为超时时间（毫秒）。
    // 返回值同 poll：>0 可读，0 超时，<0 出错。
    int waitReadable(int timeoutMs);

    const std::string& getLastError() const
    {
        return lastError;
    }

private:
    bool writeAll(const std::uint8_t* data, std::size_t len);

private:
    int fd = -1;
    std::string lastError;
};

#endif // SERIAL_H
