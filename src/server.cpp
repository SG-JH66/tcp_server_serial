#include "server.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <iostream>

#include <netinet/tcp.h>
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

using namespace protocol;

constexpr std::uint64_t TAG_LISTEN = 1;
constexpr std::uint64_t TAG_UDP = 2;
constexpr std::uint64_t TAG_WAKE = 3;
constexpr std::uint64_t TAG_CLIENT_FLAG = (1ULL << 63);

constexpr int EPOLL_TIMEOUT_MS = 200;
constexpr std::size_t EPOLL_MAX_EVENTS = 8;

} // namespace

Server::Server(
    std::atomic<bool>& running_,
    std::atomic<bool>& failed_)
    : running(running_)
    , failed(failed_)
{
}

Server::~Server()
{
    closeClient();

    if (listenFd >= 0)
        ::close(listenFd);

    if (epollFd >= 0)
        ::close(epollFd);

    if (udpFd >= 0)
        ::close(udpFd);

    if (wakeFd >= 0)
        ::close(wakeFd);
}

bool Server::init(
    unsigned short port,
    int listenBacklog)
{
    listenFd = ::socket(
        AF_INET,
        SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC,
        0);

    if (listenFd < 0) {
        ::perror("socket");
        return false;
    }

    int reuse = 1;
    ::setsockopt(
        listenFd,
        SOL_SOCKET,
        SO_REUSEADDR,
        &reuse,
        sizeof(reuse));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(port);

    if (::bind(
            listenFd,
            reinterpret_cast<sockaddr*>(&address),
            sizeof(address)) < 0) {
        ::perror("bind");
        return false;
    }

    if (::listen(listenFd, listenBacklog) < 0) {
        ::perror("listen");
        return false;
    }

    epollFd = ::epoll_create1(EPOLL_CLOEXEC);
    if (epollFd < 0) {
        ::perror("epoll_create1");
        return false;
    }

    // eventfd 用于串口 RX 线程入队后立即唤醒 epoll 线程，
    // 不再依赖 epoll_wait 的 50ms 超时轮询。
    wakeFd = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wakeFd < 0) {
        ::perror("eventfd");
        return false;
    }

    auto addEpoll = [this](int fd, std::uint32_t events, std::uint64_t tag) {
        epoll_event event{};
        event.events = events;
        event.data.u64 = tag;

        if (::epoll_ctl(epollFd, EPOLL_CTL_ADD, fd, &event) < 0) {
            ::perror("epoll_ctl");
            return false;
        }
        return true;
    };

    if (!addEpoll(wakeFd, EPOLLIN, TAG_WAKE))
        return false;

    if (udpFd >= 0 && !addEpoll(udpFd, EPOLLIN, TAG_UDP))
        return false;

    if (!addEpoll(listenFd, EPOLLIN | EPOLLET, TAG_LISTEN))
        return false;

    return true;
}

bool Server::initUdp(unsigned short port)
{
    udpFd = ::socket(
        AF_INET,
        SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC,
        0);

    if (udpFd < 0) {
        ::perror("UDP socket");
        return false;
    }

    int reuse = 1;
    ::setsockopt(
        udpFd,
        SOL_SOCKET,
        SO_REUSEADDR,
        &reuse,
        sizeof(reuse));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);

    if (::bind(
            udpFd,
            reinterpret_cast<sockaddr*>(&address),
            sizeof(address)) < 0) {
        ::perror("UDP bind");
        ::close(udpFd);
        udpFd = -1;
        return false;
    }

    return true;
}

void Server::stop()
{
    running.store(false);

    {
        std::lock_guard<std::mutex> lock(queueMutex);
        queueStopped = true;
        serialToTcp.clear();
        tcpToSerial.clear();
    }

    queueCondition.notify_all();
    wake();
}

void Server::wake()
{
    if (wakeFd < 0)
        return;

    const std::uint64_t one = 1;
    ssize_t result = 0;
    do {
        result = ::write(wakeFd, &one, sizeof(one));
    } while (result < 0 && errno == EINTR);
}

void Server::drainWake()
{
    if (wakeFd < 0)
        return;

    std::uint64_t value = 0;
    for (;;) {
        const ssize_t result = ::read(wakeFd, &value, sizeof(value));
        if (result >= 0)
            return;
        if (errno != EINTR)
            return;
    }
}

bool Server::pushSerialFrame(Frame frame)
{
    {
        std::lock_guard<std::mutex> lock(queueMutex);

        if (queueStopped)
            return false;

        // 实时遥测优先保留最新数据：队列满时丢最旧帧，不阻塞串口接收线程。
        if (serialToTcp.size() >= MAX_QUEUE_SIZE)
            serialToTcp.pop_front();

        serialToTcp.push_back(std::move(frame));
    }

    wake();
    return true;
}

bool Server::waitCommand(Frame& frame)
{
    std::unique_lock<std::mutex> lock(queueMutex);

    queueCondition.wait(lock, [this] {
        return queueStopped || !tcpToSerial.empty();
    });

    if (queueStopped)
        return false;

    frame = std::move(tcpToSerial.front());
    tcpToSerial.pop_front();
    return true;
}

void Server::closeClient()
{
    if (client.fd >= 0) {
        if (epollFd >= 0) {
            ::epoll_ctl(
                epollFd,
                EPOLL_CTL_DEL,
                client.fd,
                nullptr);
        }

        ::close(client.fd);
        std::cout << "TCP client disconnected\n";
    }

    client = Client{};
}

bool Server::acceptClient()
{
    for (;;) {
        sockaddr_in peer{};
        socklen_t peerLength = sizeof(peer);

        const int newFd = ::accept4(
            listenFd,
            reinterpret_cast<sockaddr*>(&peer),
            &peerLength,
            SOCK_NONBLOCK | SOCK_CLOEXEC);

        if (newFd < 0) {
            if (errno == EINTR || errno == ECONNABORTED)
                continue;

            if (errno == EAGAIN || errno == EWOULDBLOCK)
                return true;

            ::perror("accept4");
            return false;
        }

        // 只保留一个 Qt 客户端，新连接替换旧连接。
        closeClient();

        int noDelay = 1;
        ::setsockopt(
            newFd,
            IPPROTO_TCP,
            TCP_NODELAY,
            &noDelay,
            sizeof(noDelay));

        client = Client{};
        client.fd = newFd;
        ++clientTag;

        epoll_event event{};
        event.events = EPOLLIN | EPOLLRDHUP;
        event.data.u64 = TAG_CLIENT_FLAG | clientTag;

        if (::epoll_ctl(
                epollFd, EPOLL_CTL_ADD, newFd, &event) < 0) {
            ::perror("epoll add client");
            closeClient();
            continue;
        }

        char ip[INET_ADDRSTRLEN]{};
        ::inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip));

        std::cout << "TCP client connected: "
                  << ip << ':' << ntohs(peer.sin_port) << '\n';
    }
}

bool Server::readClient()
{
    if (client.fd < 0)
        return false;

    std::uint8_t buffer[1024];
    bool peerClosed = false;

    for (;;) {
        const ssize_t n = ::recv(
            client.fd,
            buffer,
            sizeof(buffer),
            0);

        if (n > 0) {
            client.recvBuffer.insert(
                client.recvBuffer.end(),
                buffer,
                buffer + n);
        } else if (n == 0) {
            peerClosed = true;
            break;
        } else {
            if (errno == EINTR)
                continue;

            if (errno == EAGAIN || errno == EWOULDBLOCK)
                break;

            return false;
        }
    }

    // 用偏移量扫描，避免每解析一帧就 erase(begin()) 造成整块搬移。
    std::size_t pos = 0;
    bool enqueued = false;

    while (client.recvBuffer.size() - pos >= FRAME_HEADER_SIZE) {
        const std::uint8_t* data = client.recvBuffer.data() + pos;

        // Qt 下发格式：00 00 00 XX
        const bool headerOk =
            data[0] == 0x00 &&
            data[1] == 0x00 &&
            data[2] == 0x00 &&
            isCommandType(data[3]);

        if (!headerOk) {
            ++pos;
            continue;
        }

        if (client.recvBuffer.size() - pos < FRAME_SIZE)
            break;

        const std::uint32_t recvCrc =
            readLE32(data + FRAME_CRC_OFFSET);
        const std::uint32_t calcCrc =
            calculateCRC32(data, FRAME_CRC_OFFSET);

        if (recvCrc != calcCrc) {
            ++pos;
            continue;
        }

        Frame command(data, data + FRAME_SIZE);

        // Qt 格式 00 00 00 XX -> 单片机格式 XX 00 00 00，并重算 CRC。
        convertQtFrameToMcu(command.data());

        {
            std::lock_guard<std::mutex> lock(queueMutex);

            if (queueStopped)
                return false;

            // 指令队列满时丢最旧指令，保留最新指令，避免断开 Qt 连接。
            if (tcpToSerial.size() >= MAX_QUEUE_SIZE)
                tcpToSerial.pop_front();

            tcpToSerial.push_back(std::move(command));
        }

        enqueued = true;
        pos += FRAME_SIZE;
    }

    if (pos > 0) {
        client.recvBuffer.erase(
            client.recvBuffer.begin(),
            client.recvBuffer.begin() + static_cast<std::ptrdiff_t>(pos));
    }

    if (enqueued)
        queueCondition.notify_one();

    return !peerClosed;
}

bool Server::processUdp()
{
    for (;;) {
        std::uint8_t data[256];

        const ssize_t n = ::recvfrom(
            udpFd,
            data,
            sizeof(data),
            0,
            nullptr,
            nullptr);

        if (n < 0) {
            if (errno == EINTR)
                continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                return true;
            return false;
        }

        if (n != static_cast<ssize_t>(FRAME_SIZE))
            continue;

        if (data[0] != 0x00 || data[1] != 0x00 || data[2] != 0x00)
            continue;

        if (!isUdpReportType(data[3]))
            continue;

        const std::uint32_t receivedCrc =
            readLE32(data + FRAME_CRC_OFFSET);
        const std::uint32_t calculatedCrc =
            calculateCRC32(data, FRAME_CRC_OFFSET);

        if (receivedCrc != calculatedCrc)
            continue;

        // UDP 帧已是 Qt 格式，校验通过后直接转发给 Qt。
        Frame frame(data, data + FRAME_SIZE);
        pushSerialFrame(std::move(frame));
    }
}

bool Server::updateClientEvents()
{
    if (client.fd < 0)
        return false;

    epoll_event event{};
    event.events = EPOLLIN | EPOLLRDHUP;

    if (!client.sendQueue.empty())
        event.events |= EPOLLOUT;

    event.data.u64 = TAG_CLIENT_FLAG | clientTag;

    if (::epoll_ctl(
            epollFd, EPOLL_CTL_MOD, client.fd, &event) < 0) {
        ::perror("epoll modify client");
        return false;
    }

    return true;
}

bool Server::sendToClient()
{
    if (client.fd < 0)
        return false;

    while (!client.sendQueue.empty()) {
        Frame& frame = client.sendQueue.front();

        const std::size_t remain =
            frame.size() - client.sendOffset;

        const ssize_t n = ::send(
            client.fd,
            frame.data() + client.sendOffset,
            remain,
            MSG_NOSIGNAL);

        if (n > 0) {
            client.sendOffset += static_cast<std::size_t>(n);

            if (client.sendOffset == frame.size()) {
                client.sendQueue.pop_front();
                client.sendOffset = 0;
            }

            continue;
        }

        if (n < 0 && errno == EINTR)
            continue;

        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            break;

        return false;
    }

    return updateClientEvents();
}

void Server::processSerialQueue()
{
    if (client.fd < 0) {
        // 没有 TCP 客户端时丢弃积压遥测，避免无意义占内存。
        std::lock_guard<std::mutex> lock(queueMutex);
        serialToTcp.clear();
        return;
    }

    bool added = false;

    {
        std::lock_guard<std::mutex> lock(queueMutex);

        while (!serialToTcp.empty()) {
            Frame frame = std::move(serialToTcp.front());
            serialToTcp.pop_front();

            if (client.sendQueue.size() >= MAX_QUEUE_SIZE) {
                if (client.sendOffset == 0) {
                    // 丢弃最旧整帧，保证陀螺仪等实时数据的时效性。
                    client.sendQueue.pop_front();
                } else {
                    // 正在发送的半帧不能丢，否则 TCP 字节流会错位；
                    // 此时丢弃新到的帧。
                    continue;
                }
            }

            client.sendQueue.push_back(std::move(frame));
            added = true;
        }
    }

    if (added && !sendToClient())
        closeClient();
}

void Server::run()
{
    epoll_event events[EPOLL_MAX_EVENTS]{};

    while (running.load()) {
        const int count = ::epoll_wait(
            epollFd,
            events,
            static_cast<int>(EPOLL_MAX_EVENTS),
            EPOLL_TIMEOUT_MS);

        if (count < 0) {
            if (errno == EINTR)
                continue;

            ::perror("epoll_wait");
            failed.store(true);
            stop();
            break;
        }

        for (int i = 0; i < count; ++i) {
            const std::uint64_t tag = events[i].data.u64;
            const std::uint32_t flags = events[i].events;

            if (tag == TAG_LISTEN) {
                if (!acceptClient()) {
                    failed.store(true);
                    stop();
                    break;
                }
                continue;
            }

            if (tag == TAG_UDP) {
                if (!processUdp()) {
                    failed.store(true);
                    stop();
                    break;
                }
                continue;
            }

            if (tag == TAG_WAKE) {
                drainWake();
                continue;
            }

            if (!(tag & TAG_CLIENT_FLAG) ||
                client.fd < 0 ||
                tag != (TAG_CLIENT_FLAG | clientTag)) {
                continue;
            }

            if (flags & EPOLLERR) {
                closeClient();
                continue;
            }

            if (flags & EPOLLIN) {
                if (!readClient()) {
                    closeClient();
                    continue;
                }
            }

            if (flags & (EPOLLHUP | EPOLLRDHUP)) {
                closeClient();
                continue;
            }

            if (flags & EPOLLOUT) {
                if (!sendToClient())
                    closeClient();
            }
        }

        if (!running.load())
            break;

        processSerialQueue();
    }

    closeClient();
}
