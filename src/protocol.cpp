#include "protocol.h"

#include <zlib.h>

namespace protocol {

std::uint32_t calculateCRC32(const std::uint8_t* data, std::size_t len)
{
    uLong crc = ::crc32(0L, Z_NULL, 0);
    crc = ::crc32(
        crc,
        reinterpret_cast<const Bytef*>(data),
        static_cast<uInt>(len));
    return static_cast<std::uint32_t>(crc);
}

bool isCommandType(std::uint8_t type)
{
    switch (type) {
    case TYPE_GENERAL:
    case TYPE_UPLIMB:
    case TYPE_CHASSIS:
    case TYPE_GYRO:
    case TYPE_PATH:
    case TYPE_JOYSTICK:
        return true;
    default:
        return false;
    }
}

bool isReportType(std::uint8_t type)
{
    if (isCommandType(type))
        return true;

    switch (type) {
    case TYPE_VISION:
    case TYPE_LIDAR:
    case TYPE_VISION2:
    case TYPE_VISION3:
    case TYPE_SELFCHECK1:
    case TYPE_SELFCHECK2:
        return true;
    default:
        return false;
    }
}

bool isUdpReportType(std::uint8_t type)
{
    switch (type) {
    case TYPE_VISION:
    case TYPE_GYRO:
    case TYPE_LIDAR:
    case TYPE_VISION2:
    case TYPE_VISION3:
        return true;
    default:
        return false;
    }
}

void convertMcuFrameToQt(std::uint8_t* frame)
{
    const std::uint8_t type = frame[0];
    frame[0] = 0;
    frame[1] = 0;
    frame[2] = 0;
    frame[3] = type;

    writeLE32(
        frame + FRAME_CRC_OFFSET,
        calculateCRC32(frame, FRAME_CRC_OFFSET));
}

void convertQtFrameToMcu(std::uint8_t* frame)
{
    const std::uint8_t type = frame[3];
    frame[0] = type;
    frame[1] = 0;
    frame[2] = 0;
    frame[3] = 0;

    writeLE32(
        frame + FRAME_CRC_OFFSET,
        calculateCRC32(frame, FRAME_CRC_OFFSET));
}

SerialStreamParser::SerialStreamParser()
{
    buffer_.reserve(1024);
}

void SerialStreamParser::append(const std::uint8_t* data, std::size_t len)
{
    if (data == nullptr || len == 0)
        return;

    // 上一次已全部消费时直接复用缓冲区，避免 offset_ 与 size 同步增长。
    if (offset_ == buffer_.size()) {
        buffer_.clear();
        offset_ = 0;
    }

    buffer_.insert(buffer_.end(), data, data + len);
}

bool SerialStreamParser::next(Frame& frame)
{
    for (;;) {
        const std::size_t avail = buffer_.size() - offset_;
        const std::uint8_t* p = buffer_.data() + offset_;

        if (avail == 0)
            break;

        // 编码器帧以 AA 08 开头；而 20 字节摇杆帧以 AA 00 00 00 开头，
        // 必须用第二字节区分，不能看到 0xAA 就当作编码器帧。
        if (p[0] == ENCODER_HEADER) {
            if (avail < 2)
                break;

            if (p[1] == ENCODER_LENGTH) {
                if (avail < ENCODER_FRAME_SIZE)
                    break;

                const std::uint32_t recvCrc =
                    readLE32(p + ENCODER_CRC_OFFSET);
                const std::uint32_t calcCrc =
                    calculateCRC32(p + 1, ENCODER_CRC_LENGTH);

                if (p[ENCODER_FRAME_SIZE - 1] == ENCODER_TAIL &&
                    recvCrc == calcCrc) {
                    frame.assign(p, p + ENCODER_FRAME_SIZE);
                    offset_ += ENCODER_FRAME_SIZE;
                    return true;
                }

                // 非法编码器帧，后移 1 字节重新同步。
                ++offset_;
                continue;
            }
        }

        if (avail < FRAME_HEADER_SIZE)
            break;

        const bool mcuFormat =
            isReportType(p[0]) &&
            p[1] == 0 && p[2] == 0 && p[3] == 0;

        const bool qtFormat =
            p[0] == 0 && p[1] == 0 && p[2] == 0 &&
            isReportType(p[3]);

        if (!mcuFormat && !qtFormat) {
            ++offset_;
            continue;
        }

        if (avail < FRAME_SIZE)
            break;

        const std::uint32_t recvCrc =
            readLE32(p + FRAME_CRC_OFFSET);
        const std::uint32_t calcCrc =
            calculateCRC32(p, FRAME_CRC_OFFSET);

        if (recvCrc != calcCrc) {
            ++offset_;
            continue;
        }

        frame.assign(p, p + FRAME_SIZE);
        if (mcuFormat)
            convertMcuFrameToQt(frame.data());

        offset_ += FRAME_SIZE;
        return true;
    }

    compact();
    return false;
}

void SerialStreamParser::compact()
{
    if (offset_ == 0)
        return;

    if (offset_ == buffer_.size()) {
        buffer_.clear();
        offset_ = 0;
        return;
    }

    // 每消费 1KB 数据才搬移一次未解析尾部，避免逐帧 erase(begin()) 的 O(n) 拷贝。
    if (offset_ >= 1024) {
        buffer_.erase(
            buffer_.begin(),
            buffer_.begin() + static_cast<std::ptrdiff_t>(offset_));
        offset_ = 0;
    }
}

} // namespace protocol
