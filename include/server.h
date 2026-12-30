#ifndef SERVER_H
#define SERVER_H

#include "protocol.h"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <sys/socket.h>
#include <vector>

class Server {
public:
    using Frame = protocol::Frame;

    Server(
        std::atomic<bool>& running,
        std::atomic<bool>& failed);

    ~Server();

    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    bool init(
        unsigned short port,
        int listenBacklog = 8);

    bool initUdp(unsigned short port);

    void run();

    // 串口 RX 线程 / UDP 处理调用：遥测数据入队并立即唤醒网络线程。
    // 队列满时丢弃最旧帧；仅在服务已停止时返回 false。
    bool pushSerialFrame(Frame frame);

    // 串口 TX 线程调用：阻塞等待 Qt 下发的指令帧。
    bool waitCommand(Frame& frame);

    void stop();

private:
    struct Client {
        int fd = -1;

        // TCP 收到 Qt 数据后的缓存。
        std::vector<std::uint8_t> recvBuffer;

        // 等待发给 Qt 的数据。
        std::deque<Frame> sendQueue;

        // 当前帧已经发送了多少字节。
        std::size_t sendOffset = 0;
    };

    bool acceptClient();
    bool readClient();
    bool sendToClient();

    void closeClient();
    void processSerialQueue();
    bool updateClientEvents();

    bool processUdp();

    void wake();
    void drainWake();

private:
    std::atomic<bool>& running;
    std::atomic<bool>& failed;

    int listenFd = -1;
    int epollFd = -1;
    int udpFd = -1;
    int wakeFd = -1;

    Client client;
    std::uint64_t clientTag = 1;

    std::mutex queueMutex;
    std::condition_variable queueCondition;

    std::deque<Frame> serialToTcp;
    std::deque<Frame> tcpToSerial;

    bool queueStopped = false;

    static constexpr std::size_t MAX_QUEUE_SIZE = 256;
};

#endif // SERVER_H
