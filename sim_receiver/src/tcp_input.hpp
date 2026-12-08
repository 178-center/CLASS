#ifndef SIM_RECEIVER_TCP_INPUT_HPP
#define SIM_RECEIVER_TCP_INPUT_HPP

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

namespace sim_receiver {

struct SimFrame {
    cv::Mat bgr;
    /// 包头版本：1 = 旧 32 字节包头，2 = 40 字节包头（含云台姿态）。
    uint32_t version = 0;
    uint64_t seq = 0;
    uint64_t timestamp_us = 0;
    /// 执行之后的真实云台姿态（弧度）。version 1 的流没有这两个字段，恒为 0。
    /// 视觉端用它当 CameraPose，等价实车的 IMU 反馈。
    float gimbal_yaw = 0.0f;
    float gimbal_pitch = 0.0f;
};

class TcpInput {
public:
    explicit TcpInput(std::string host, uint16_t port);
    ~TcpInput();

    TcpInput(const TcpInput&) = delete;
    TcpInput& operator=(const TcpInput&) = delete;
    TcpInput(TcpInput&& other) noexcept;
    TcpInput& operator=(TcpInput&& other) noexcept;

    bool connect();
    bool connected() const;
    bool sendLine(uint16_t command_port, const std::string& line);
    bool readFrame(SimFrame& frame);
    void close();
    const std::string& host() const { return host_; }

private:
    static bool writeAll(int fd, const std::string& data);
    bool connectOnce();
    bool connectCommandOnce();
    void closeImage();
    void closeCommand();
    bool readExact(void* buffer, size_t size);

    std::string host_;
    uint16_t port_;
    int sock_ = -1;
    int command_sock_ = -1;
    uint16_t command_port_ = 7667;
    std::vector<uint8_t> payload_buffer_;
};

} // namespace sim_receiver

#endif
