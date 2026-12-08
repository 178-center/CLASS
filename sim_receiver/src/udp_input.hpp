#ifndef SIM_RECEIVER_UDP_INPUT_HPP
#define SIM_RECEIVER_UDP_INPUT_HPP

#include <cstdint>
#include <map>
#include <netinet/in.h>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "tcp_input.hpp"

namespace sim_receiver {

// UDP 图像流接收端。
//
// 仿真器（DAEDALUS_UDP=1）把一帧 JPEG 切成若干 UDP 报文，每片 1400 字节负载加
// 40 字节头：magic / version / header_len / frame_id / timestamp_us / total_len /
// offset / payload_len / gimbal_yaw / gimbal_pitch。
//
// 这里做三件事：
//   1. 周期性向 host:port 发订阅报文（内容任意，仿真器只认来源地址）；
//   2. 按 frame_id 重组分片；
//   3. 只交付完整帧：缺片的、以及时间戳比已交付帧更旧的直接丢掉。
//      UDP 不重传，视觉端要的是"最新一帧"，靠时间戳判新旧就够了。
class UdpInput {
public:
    explicit UdpInput(std::string host, uint16_t port);
    ~UdpInput();

    UdpInput(const UdpInput&) = delete;
    UdpInput& operator=(const UdpInput&) = delete;

    bool connect();
    bool connected() const;
    // 阻塞等待下一帧完整图像；超时（默认 2 s）返回 false。
    bool readFrame(SimFrame& frame);
    void close();
    void setTimeoutMs(int timeout_ms);
    uint16_t port() const { return port_; }

private:
    struct PendingFrame {
        uint64_t timestamp_us = 0;
        uint32_t total_len = 0;
        uint32_t received = 0;
        std::vector<uint8_t> data;
    };

    void subscribeIfDue();
    void prunePending(uint32_t newest_complete);

    std::string host_;
    uint16_t port_;
    int sock_ = -1;
    struct sockaddr_in target_ {};
    int timeout_ms_ = 2000;
    uint64_t last_subscribe_ms_ = 0;
    uint32_t last_delivered_ = 0;
    uint64_t last_timestamp_us_ = 0;
    bool delivered_any_ = false;
    std::map<uint32_t, PendingFrame> pending_;
};

} // namespace sim_receiver

#endif
