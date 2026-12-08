#include "sim_receiver/vision_date_recevier.hpp"

#include "tcp_input.hpp"
#include "udp_input.hpp"

#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <utility>

#include <yaml-cpp/yaml.h>

namespace sim_receiver {

class VisionDateRecevier::Impl {
public:
    Impl(std::string host, uint16_t port)
        : input(std::move(host), port) {}

    // 切到 UDP 图像流（指令仍然走 TCP 的 7667）。udp_port 是仿真器的 UDP 推流端口。
    void useUdp(uint16_t udp_port) {
        udp = std::make_unique<UdpInput>(input.host(), udp_port);
    }

    void overrideEndpoint(std::string host, uint16_t port) {
        input.close();
        input = TcpInput(std::move(host), port);
        if (udp) {
            const uint16_t udp_port = udp->port();
            udp = std::make_unique<UdpInput>(input.host(), udp_port);
        }
    }

    bool connect() {
        if (udp && !udp->connect()) {
            return false;
        }
        if (udp) {
            // 图像走 UDP，但指令端口仍是 TCP：顺手连一下，连不上也不影响收图
            // （第一条指令发送时会自动重连）。
            input.connect();
            return true;
        }
        return input.connect();
    }

    bool connected() const {
        return udp ? udp->connected() : input.connected();
    }

    bool sendFireCommand() {
        return input.sendLine(7667, "FIRE\n");
    }

    bool sendGimbalCommand(double yaw, double pitch) {
        if (!std::isfinite(yaw) || !std::isfinite(pitch)) {
            return false;
        }

        char command[96];
        std::snprintf(command, sizeof(command), "GIMBAL %.17g %.17g\n", yaw, pitch);
        return input.sendLine(7667, command);
    }

    bool sendVisionGimbalCommand(int state, double yaw, double pitch) {
        if (state < 0 || state > 2 || !std::isfinite(yaw) || !std::isfinite(pitch)) {
            return false;
        }

        char command[128];
        std::snprintf(command, sizeof(command), "GIMBAL_VISION %d %.17g %.17g\n",
                      state, yaw, pitch);
        return input.sendLine(7667, command);
    }

    bool sendDartServoCommand(double pitch, double yaw, double roll) {
        if (!std::isfinite(pitch) || !std::isfinite(yaw) || !std::isfinite(roll)) {
            return false;
        }

        char command[160];
        std::snprintf(command, sizeof(command), "DART %.17g %.17g %.17g\n", pitch, yaw, roll);
        return input.sendLine(7667, command);
    }

    cv::Mat getFrame() {
        return getFrame(nullptr);
    }

    cv::Mat getFrame(FrameInfo* info) {
        SimFrame frame;
        const bool ok = udp ? udp->readFrame(frame) : input.readFrame(frame);
        if (!ok) {
            return cv::Mat();
        }
        if (info != nullptr) {
            info->version = frame.version;
            info->seq = frame.seq;
            info->timestamp_us = frame.timestamp_us;
            info->gimbal_yaw = frame.gimbal_yaw;
            info->gimbal_pitch = frame.gimbal_pitch;
        }
        return std::move(frame.bgr);
    }

    TcpInput input;
    std::unique_ptr<UdpInput> udp;
};

VisionDateRecevier::VisionDateRecevier(const std::string& config_path)
    : impl_(std::make_unique<Impl>("127.0.0.1", 7666)) {
    try {
        YAML::Node node = YAML::LoadFile(config_path);
        if (node["host"]) {
            overrideEndpoint(node["host"].as<std::string>(), 7666);
        }
        if (node["port"]) {
            overrideEndpoint(node["host"] ? node["host"].as<std::string>() : "127.0.0.1",
                             static_cast<uint16_t>(node["port"].as<int>()));
        }
        // protocol: udp 时图像走 UDP 分片流（`DAEDALUS_UDP=1` 的仿真器），
        // 指令仍然是 TCP 的 7667。udp_port 默认 7669（与仿真器 DAEDALUS_UDP_ADDR 一致）。
        if (node["protocol"] && node["protocol"].as<std::string>() == "udp") {
            const uint16_t udp_port =
                node["udp_port"] ? static_cast<uint16_t>(node["udp_port"].as<int>()) : 7669;
            impl_->useUdp(udp_port);
        }
    } catch (const std::exception& err) {
        std::cerr << "Failed to load simulator config: " << err.what() << std::endl;
    }
}

VisionDateRecevier::~VisionDateRecevier() = default;

void VisionDateRecevier::overrideEndpoint(const std::string& host, uint16_t port) {
    impl_->overrideEndpoint(host, port);
}

bool VisionDateRecevier::connect() {
    return impl_->connect();
}

bool VisionDateRecevier::connected() const {
    return impl_->connected();
}

bool VisionDateRecevier::sendFireCommand() {
    return impl_->sendFireCommand();
}

bool VisionDateRecevier::sendGimbalCommand(double yaw, double pitch) {
    return impl_->sendGimbalCommand(yaw, pitch);
}

bool VisionDateRecevier::sendVisionGimbalCommand(int state, double yaw, double pitch) {
    return impl_->sendVisionGimbalCommand(state, yaw, pitch);
}

bool VisionDateRecevier::sendDartServoCommand(double pitch, double yaw, double roll) {
    return impl_->sendDartServoCommand(pitch, yaw, roll);
}

cv::Mat VisionDateRecevier::getFrame() {
    return impl_->getFrame();
}

cv::Mat VisionDateRecevier::getFrame(FrameInfo* info) {
    return impl_->getFrame(info);
}

} // namespace sim_receiver
