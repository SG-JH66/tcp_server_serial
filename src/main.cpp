#include "protocol.h"
#include "serial.h"
#include "server.h"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <poll.h>
#include <thread>
#include <unistd.h>
#include <vector>

static volatile std::sig_atomic_t stopSignal = 0;

static void signalHandler(int)
{
    stopSignal = 1;
}

static void serialRxThreadFunc(
    SerialPort& serial,
    Server& server,
    std::atomic<bool>& running,
    std::atomic<bool>& failed)
{
    protocol::SerialStreamParser parser;
    std::uint8_t temp[512];

    while (running.load()) {
        pollfd pfd{};
        pfd.fd = serial.nativeHandle();
        pfd.events = POLLIN;

        const int result = ::poll(&pfd, 1, 100);

        if (result < 0) {
            if (errno == EINTR)
                continue;

            std::perror("serial poll");
            failed.store(true);
            server.stop();
            break;
        }

        if (result == 0)
            continue;

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::cerr << "serial device error\n";
            failed.store(true);
            server.stop();
            break;
        }

        if (!(pfd.revents & POLLIN))
            continue;

        const ssize_t n = ::read(
            serial.nativeHandle(),
            temp,
            sizeof(temp));

        if (n < 0) {
            if (errno == EINTR ||
                errno == EAGAIN ||
                errno == EWOULDBLOCK) {
                continue;
            }

            std::perror("serial read");
            failed.store(true);
            server.stop();
            break;
        }

        if (n == 0)
            continue;

        parser.append(temp, static_cast<std::size_t>(n));

        Server::Frame frame;
        while (running.load() && parser.next(frame)) {
            if (!server.pushSerialFrame(std::move(frame))) {
                // 仅服务停止时返回 false。
                break;
            }
        }
    }
}

static void serialTxThreadFunc(
    SerialPort& serial,
    Server& server,
    std::atomic<bool>& running)
{
    Server::Frame frame;

    while (running.load() && server.waitCommand(frame)) {
        if (!serial.sendRawFrame(frame.data(), frame.size())) {
            std::cerr
                << "serial write failed: "
                << serial.getLastError()
                << '\n';
        }
    }
}

int main(int argc, char** argv)
{
    const std::string serialPath =
        argc > 1 ? argv[1] : "/dev/ttyACM0";

    const int baudrate =
        argc > 2 ? std::atoi(argv[2]) : 230400;

    const int tcpPort =
        argc > 3 ? std::atoi(argv[3]) : 8899;

    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);
    std::signal(SIGPIPE, SIG_IGN);

    SerialPort serial;

    if (!serial.open(serialPath)) {
        std::cerr
            << "open serial failed: "
            << serial.getLastError()
            << '\n';
        return 1;
    }

    if (!serial.configure(baudrate)) {
        std::cerr
            << "configure serial failed: "
            << serial.getLastError()
            << '\n';
        return 1;
    }

    std::atomic<bool> running{true};
    std::atomic<bool> failed{false};

    Server server(running, failed);

    if (!server.initUdp(50002)) {
        std::cerr << "[WARN] UDP init failed, 视觉/雷达数据将无法接收\n";
    }

    if (!server.init(static_cast<unsigned short>(tcpPort)))
        return 1;

    std::thread tcpThread([&] {
        server.run();
    });

    std::thread rxThread([&] {
        serialRxThreadFunc(serial, server, running, failed);
    });

    std::thread txThread([&] {
        serialTxThreadFunc(serial, server, running);
    });

    std::cout
        << "Gateway started\n"
        << "Serial: " << serialPath << '\n'
        << "Baud: " << baudrate << '\n'
        << "TCP port: " << tcpPort << '\n';

    while (!stopSignal && running.load()) {
        std::this_thread::sleep_for(
            std::chrono::milliseconds(100));
    }

    running.store(false);
    server.stop();

    if (rxThread.joinable())
        rxThread.join();

    if (txThread.joinable())
        txThread.join();

    if (tcpThread.joinable())
        tcpThread.join();

    std::cout << "Gateway stopped\n";

    return failed.load() ? 1 : 0;
}
