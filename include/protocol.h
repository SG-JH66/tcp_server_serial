#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace protocol {

// 20 字节帧：帧头(4) + 数据(12) + CRC32(4)
constexpr std::size_t FRAME_SIZE = 20;
constexpr std::size_t FRAME_HEADER_SIZE = 4;
constexpr std::size_t FRAME_CRC_OFFSET = 16;

// 15 字节编码器帧：AA 08 + 数据(8) + CRC32(4) + BB
constexpr std::size_t ENCODER_FRAME_SIZE = 15;
constexpr std::size_t ENCODER_CRC_OFFSET = 10;
constexpr std::size_t ENCODER_CRC_LENGTH = 9;
constexpr std::uint8_t ENCODER_HEADER = 0xAA;
constexpr std::uint8_t ENCODER_LENGTH = 0x08;
constexpr std::uint8_t ENCODER_TAIL = 0xBB;

// 20 字节帧类型
constexpr std::uint8_t TYPE_GENERAL = 0xCC;   // 通用数据
constexpr std::uint8_t TYPE_UPLIMB = 0xCD;    // 上肢数据
constexpr std::uint8_t TYPE_CHASSIS = 0xCE;   // 底盘数据
constexpr std::uint8_t TYPE_GYRO = 0xCF;      // 陀螺仪数据（原“模式”类型，MCU -> Qt）
constexpr std::uint8_t TYPE_PATH = 0xDD;      // 路径数据
constexpr std::uint8_t TYPE_JOYSTICK = 0xAA;  // 摇杆数据

constexpr std::uint8_t TYPE_VISION = 0xC1;
constexpr std::uint8_t TYPE_LIDAR = 0xE1;
constexpr std::uint8_t TYPE_VISION2 = 0xE3;
constexpr std::uint8_t TYPE_VISION3 = 0xE4;
constexpr std::uint8_t TYPE_SELFCHECK1 = 0xEE;
constexpr std::uint8_t TYPE_SELFCHECK2 = 0xEF;

using Frame = std::vector<std::uint8_t>;

std::uint32_t calculateCRC32(const std::uint8_t* data, std::size_t len);

inline std::uint32_t readLE32(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[0])
         | (static_cast<std::uint32_t>(p[1]) << 8)
         | (static_cast<std::uint32_t>(p[2]) << 16)
         | (static_cast<std::uint32_t>(p[3]) << 24);
}

inline void writeLE32(std::uint8_t* p, std::uint32_t value)
{
    p[0] = static_cast<std::uint8_t>(value);
    p[1] = static_cast<std::uint8_t>(value >> 8);
    p[2] = static_cast<std::uint8_t>(value >> 16);
    p[3] = static_cast<std::uint8_t>(value >> 24);
}

// Qt -> MCU 允许下发的指令类型
bool isCommandType(std::uint8_t type);

// 串口 / MCU -> Qt 允许上报的类型
bool isReportType(std::uint8_t type);

// UDP 视觉 / 雷达 / 陀螺仪允许转发的类型
bool isUdpReportType(std::uint8_t type);

// MCU 帧格式 XX 00 00 00 -> Qt 帧格式 00 00 00 XX，并重算 CRC
void convertMcuFrameToQt(std::uint8_t* frame);

// Qt 帧格式 00 00 00 XX -> MCU 帧格式 XX 00 00 00，并重算 CRC
void convertQtFrameToMcu(std::uint8_t* frame);

// 串口字节流解析器：同时识别 15 字节编码器帧和 20 字节数据帧。
// 支持任意拆包 / 粘包，遇到非法字节自动后移 1 字节重新同步。
class SerialStreamParser {
public:
    SerialStreamParser();

    void append(const std::uint8_t* data, std::size_t len);

    // 提取一帧有效数据；数据不足返回 false，下次 append 后可继续解析。
    bool next(Frame& frame);

private:
    void compact();

    std::vector<std::uint8_t> buffer_;
    std::size_t offset_ = 0;
};

} // namespace protocol

#endif // PROTOCOL_H
