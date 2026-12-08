#include "udp_input.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace sim_receiver {

namespace {

constexpr size_t kHeaderSize = 40;
constexpr size_t kChunkSize = 1400;
constexpr uint32_t kMagic = 0x44414544; // "DAED"
constexpr uint16_t kSupportedVersion = 1;
constexpr uint64_t kSubscribeIntervalMs = 1000;

uint16_t readU16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

uint32_t readU32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

uint64_t readU64(const uint8_t* p) {
    uint64_t value = 0;
    for (int i = 0; i < 8; ++i) {
        value = (value << 8) | p[i];
    }
    return value;
}

float readF32(const uint8_t* p) {
    const uint32_t bits = readU32(p);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return std::isfinite(value) ? value : 0.0f;
}

uint64_t nowMs() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

} // namespace

UdpInput::UdpInput(std::string host, uint16_t port)
    : host_(std::move(host)), port_(port) {}

UdpInput::~UdpInput() {
    close();
}

void UdpInput::setTimeoutMs(int timeout_ms) {
    timeout_ms_ = timeout_ms > 0 ? timeout_ms : 2000;
    if (sock_ >= 0) {
        timeval tv;
        tv.tv_sec = timeout_ms_ / 1000;
        tv.tv_usec = (timeout_ms_ % 1000) * 1000;
        setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    }
}

bool UdpInput::connect() {
    close();

    // 解析目标：只用来 sendto，不用 connect——多网卡主机可能从别的地址回包，
    // connect 会把那部分包直接过滤掉。
    struct addrinfo hints;
    std::memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    struct addrinfo* result = nullptr;
    const std::string service = std::to_string(port_);
    if (getaddrinfo(host_.c_str(), service.c_str(), &hints, &result) != 0) {
        return false;
    }

    sock_ = ::socket(result->ai_family, result->ai_socktype, result->ai_protocol);
    if (sock_ < 0) {
        freeaddrinfo(result);
        return false;
    }
    // 本地只要求"能收"：绑到任意端口即可，仿真器按来源地址回推。
    struct sockaddr_in local;
    std::memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = 0;
    if (::bind(sock_, reinterpret_cast<struct sockaddr*>(&local), sizeof(local)) != 0) {
        std::cerr << "UDP 绑定本地端口失败: " << std::strerror(errno) << std::endl;
        freeaddrinfo(result);
        close();
        return false;
    }
    // 一帧上百个报文是突发，缓冲不够会在内核里丢；尽量放大。
    int buffer = 8 * 1024 * 1024;
    setsockopt(sock_, SOL_SOCKET, SO_RCVBUF, &buffer, sizeof(buffer));

    target_ = *reinterpret_cast<struct sockaddr_in*>(result->ai_addr);
    freeaddrinfo(result);

    setTimeoutMs(timeout_ms_);
    // 立刻订阅一次，别等第一个 1 s 周期。
    const char hello[] = "SUB";
    ::sendto(sock_, hello, sizeof(hello) - 1, 0, reinterpret_cast<struct sockaddr*>(&target_),
             sizeof(target_));
    last_subscribe_ms_ = nowMs();
    pending_.clear();
    delivered_any_ = false;
    return true;
}

bool UdpInput::connected() const {
    return sock_ >= 0;
}

void UdpInput::close() {
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
}

void UdpInput::subscribeIfDue() {
    const uint64_t now = nowMs();
    if (now - last_subscribe_ms_ < kSubscribeIntervalMs) {
        return;
    }
    last_subscribe_ms_ = now;
    const char hello[] = "SUB";
    ::sendto(sock_, hello, sizeof(hello) - 1, 0, reinterpret_cast<struct sockaddr*>(&target_),
             sizeof(target_));
}

void UdpInput::prunePending(uint32_t newest_complete) {
    // 只留最近的几帧：更旧的一定拼不齐了（对应"用时间戳丢旧帧"）。
    for (auto it = pending_.begin(); it != pending_.end();) {
        if (it->first + 2 < newest_complete) {
            it = pending_.erase(it);
        } else {
            ++it;
        }
    }
}

bool UdpInput::readFrame(SimFrame& frame) {
    if (sock_ < 0 && !connect()) {
        return false;
    }

    std::vector<uint8_t> packet(kHeaderSize + kChunkSize + 64);
    while (true) {
        subscribeIfDue();
        struct sockaddr_in from;
        socklen_t from_len = sizeof(from);
        const ssize_t n = ::recvfrom(sock_, packet.data(), packet.size(), 0,
                                     reinterpret_cast<struct sockaddr*>(&from), &from_len);
        if (n < 0) {
            // 超时/EINTR：超时按"流停了"处理，让调用方能退出。
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (static_cast<size_t>(n) < kHeaderSize || readU32(packet.data()) != kMagic) {
            continue;
        }
        const uint16_t version = readU16(packet.data() + 4);
        const uint16_t header_len = readU16(packet.data() + 6);
        if (version != kSupportedVersion || header_len != kHeaderSize) {
            continue;
        }

        const uint8_t* header = packet.data();
        const uint32_t frame_id = readU32(header + 8);
        const uint64_t timestamp_us = readU64(header + 12);
        const uint32_t total_len = readU32(header + 20);
        const uint32_t offset = readU32(header + 24);
        const uint32_t payload_len = readU32(header + 28);
        if (total_len == 0 || total_len > 20u * 1024 * 1024 ||
            payload_len == 0 || static_cast<size_t>(n) < kHeaderSize + payload_len ||
            offset + payload_len > total_len) {
            continue;
        }

        auto& pending = pending_[frame_id];
        if (pending.total_len == 0) {
            pending.total_len = total_len;
            pending.timestamp_us = timestamp_us;
            pending.data.assign(total_len, 0);
        }
        std::memcpy(pending.data.data() + offset, header + kHeaderSize, payload_len);
        pending.received += payload_len;
        if (pending.received < pending.total_len) {
            continue;
        }

        // 拼齐了：比已交付的更新才交付，否则按过期丢弃。
        if (delivered_any_ && timestamp_us <= last_timestamp_us_) {
            pending_.erase(frame_id);
            continue;
        }

        cv::Mat encoded(1, static_cast<int>(total_len), CV_8U, pending.data.data());
        cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
        pending_.erase(frame_id);
        if (decoded.empty()) {
            continue;
        }
        last_timestamp_us_ = timestamp_us;
        last_delivered_ = frame_id;
        delivered_any_ = true;
        prunePending(frame_id);

        frame.bgr = decoded;
        frame.version = 3; // 3 = UDP 分片流（1/2 是 TCP 的两种包头）
        frame.seq = frame_id;
        frame.timestamp_us = timestamp_us;
        frame.gimbal_yaw = readF32(header + 32);
        frame.gimbal_pitch = readF32(header + 36);
        return true;
    }
}

} // namespace sim_receiver
