#ifndef SIM_RECEIVER_VISION_DATE_RECEVIER_HPP
#define SIM_RECEIVER_VISION_DATE_RECEVIER_HPP

#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace sim_receiver {

/// 一帧图像的元数据（包头解析结果）。
struct FrameInfo {
    /// 包头版本：1 = 32 字节（旧），2 = 40 字节（含云台姿态）。
    uint32_t version = 0;
    uint64_t seq = 0;
    uint64_t timestamp_us = 0;
    /// 执行之后的真实云台姿态（弧度），等价实车的 IMU 反馈。
    /// version 1 的流没有这两个字段，恒为 0。
    float gimbal_yaw = 0.0f;
    float gimbal_pitch = 0.0f;
};

class VisionDateRecevier {
public:
    explicit VisionDateRecevier(const std::string& config_path);
    ~VisionDateRecevier();

    VisionDateRecevier(const VisionDateRecevier&) = delete;
    VisionDateRecevier& operator=(const VisionDateRecevier&) = delete;
    VisionDateRecevier(VisionDateRecevier&&) noexcept = default;
    VisionDateRecevier& operator=(VisionDateRecevier&&) noexcept = default;

    void overrideEndpoint(const std::string& host, uint16_t port);
    bool connect();
    bool connected() const;
    bool sendFireCommand();
    bool sendGimbalCommand(double yaw, double pitch);
    bool sendVisionGimbalCommand(int state, double yaw, double pitch);
    bool sendDartServoCommand(double pitch, double yaw, double roll);

    // Returns an empty Mat when the stream is closed or a frame is invalid.
    cv::Mat getFrame();
    // Same as getFrame(), but also reports the frame metadata. `info` may be null.
    cv::Mat getFrame(FrameInfo* info);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

using VisionDateReceiver = VisionDateRecevier;
using VisionDataReceiver = VisionDateRecevier;

} // namespace sim_receiver

#endif
