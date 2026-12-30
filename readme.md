# TCP / 串口网关

本工程是一个 Linux 下的多线程网关：

- 从串口接收 STM32 发送的陀螺仪、码盘等数据；
- 解析校验后转换为 Qt 上机位协议格式，通过 TCP 发送给 Qt；
- 把 Qt 通过 TCP 下发的控制指令转换为单片机格式，再写入串口；
- 同时接收 UDP 端口上的视觉 / 雷达等 20 字节上报帧并转发给 Qt。

## 目录结构

```
include/protocol.h   协议常量、CRC32、帧格式转换、串口字节流解析器
src/protocol.cpp     协议实现
include/serial.h     串口类封装（open/configure/read/write）
src/serial.cpp       串口实现
include/server.h     TCP/UDP 网络服务、线程安全队列、客户端状态
src/server.cpp       epoll 网络循环与收发处理
src/main.cpp         程序入口与串口 RX/TX 线程
```

## 协议说明

### 1. 串口 -> 网关 -> Qt（陀螺仪 / 遥测 / 码盘）

**20 字节数据帧**（`protocol::FRAME_SIZE = 20`）：

| 偏移 | 长度 | 内容 |
| ---- | ---- | ---- |
| 0..3 | 4 | 帧头 / 类型（MCU 格式 `XX 00 00 00`，Qt 格式 `00 00 00 XX`） |
| 4..15 | 12 | 数据区 |
| 16..19 | 4 | 前 16 字节的 CRC32（小端） |

陀螺仪帧类型为 `0xCF`，MCU 侧发送 20 字节：

```
CF 00 00 00 | float d1 | float d2 | float d3 | CRC32
```

网关校验 CRC 后转换为 Qt 格式并重算 CRC：

```
00 00 00 CF | float d1 | float d2 | float d3 | CRC32(新)
```

**15 字节码盘帧**：`AA 08 + 8 字节数据 + CRC32(第 1..9 字节) + BB`，校验通过后**原样**转发给 Qt。

解析器支持任意拆包、粘包和前置脏数据自动重新同步；`AA 08`（编码器）与 `AA 00 00 00`（0xAA 类型 20 字节帧）通过第二字节区分。

### 2. Qt -> 网关 -> 串口（控制指令）

Qt 发送 20 字节 `00 00 00 XX`，`XX` 为允许的指令类型
（`AA/CC/CD/CE/CF/DD`）。网关校验 CRC 后转换为 MCU 格式
`XX 00 00 00`，重算 CRC 并加入串口发送队列。

### 3. UDP -> 网关 -> Qt（视觉 / 雷达 / 陀螺仪）

UDP 监听 `127.0.0.1:50002`，接收 20 字节 `00 00 00 XX` 帧
（类型允许 `C1/CF/E1/E3/E4`），校验 CRC 后直接转发给 Qt。
若视觉/雷达位于其他主机，需要把 `Server::initUdp` 中的
`INADDR_LOOPBACK` 改为 `INADDR_ANY`。

## 线程模型

- **主线程**：初始化串口/网络，等待退出信号并回收线程。
- **串口 RX 线程**：`poll` 等待串口可读，交给 `SerialStreamParser` 解析成帧，推送至 `serialToTcp` 队列并唤醒网络线程。
- **串口 TX 线程**：阻塞等待 `tcpToSerial` 队列，取出 Qt 指令写入串口。
- **TCP/UDP 网络线程**：`epoll` 监听监听套接字、客户端连接、UDP 套接字和 `eventfd`；把 `serialToTcp` 的帧写入 Qt 的 TCP 发送队列并通过 `send` 发送。



## 构建

```bash
mkdir build && cd build
cmake ..
make-j20
```

## 运行

```bash
./build/tcp_server [串口设备] [波特率] [TCP 端口]
# 默认值：
./build/tcp_server /dev/ttyACM0 230400 8899
```

UDP 端口固定为 `50002`。程序支持 `SIGINT` / `SIGTERM` 退出。
