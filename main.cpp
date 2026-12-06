//TODO2:卡尔曼滤波
#include <fmt/format.h>
#include <iostream>
#include <memory>  // For std::shared_ptr
#include <opencv4/opencv2/opencv.hpp>
#include <unordered_map>

#include "../include/img_tools.hpp"
#include "detector.hpp"

using namespace cv;
using namespace auto_aim;
using namespace std;

struct TrackedArmor {
    shared_ptr<Armor> armor;
    KalmanFilter kf;
    Mat measurement;
    bool initialized = false;

  TrackedArmor() : kf(6, 2, 0) {
    float dt = 1;
    // 状态转移矩阵 F：x' = x + vx + 0.5*ax （dt=1）
    kf.transitionMatrix = (Mat_<float>(6, 6) <<
        1, 0, 1, 0, 0.5, 0,
        0, 1, 0, 1, 0, 0.5,
        0, 0, 1, 0, 1, 0,
        0, 0, 0, 1, 0, 1,
        0, 0, 0, 0, 1, 0,
        0, 0, 0, 0, 0, 1);
    // 观测矩阵 H：只测量 x、y
    kf.measurementMatrix = (Mat_<float>(2, 6) <<
        1, 0, 0, 0, 0, 0,
        0, 1, 0, 0, 0, 0);
    // 过程噪声协方差 Q（先给一组，后面调参时改）
    kf.processNoiseCov = (Mat_<float>(6, 6) <<
        0.1, 0, 0, 0, 0, 0,
        0, 0.1, 0, 0, 0, 0,
        0, 0, 1, 0, 0, 0,
        0, 0, 0, 1, 0, 0,
        0, 0, 0, 0, 10, 0,
        0, 0, 0, 0, 0, 10);
    // 观测噪声协方差 R（先 R=4，作业要跟 R=36 对比）
    kf.measurementNoiseCov = (Mat_<float>(2, 2) <<
        4, 0,
        0, 4);
    // 初始估计误差协方差 P
    kf.errorCovPost = Mat::eye(6, 6, CV_32F);
}
//配置卡尔曼滤波器。
// 状态顺序：[x, y, vx, vy, ax, ay]，观测量：[x, y]。
// 使用二维匀加速模型，时间步长 dt = 1。
// 完成状态转移矩阵、观测矩阵、过程噪声协方差、
// 观测噪声协方差和初始估计误差协方差的设置。



    void init(const Point2f & center) {
        if (!initialized) {
            kf.statePost.at<float>(0) = center.x;
            kf.statePost.at<float>(1) = center.y;
            kf.statePost.at<float>(2) = 1; // 初始速度x
            kf.statePost.at<float>(3) = 0; // 初始速度y
            kf.statePost.at<float>(4) = 0; // 初始加速度x
            kf.statePost.at<float>(5) = 0; // 初始加速度y
            initialized = true;
        }
    }

    Point2f predict(int steps = 1) {
    // 保存当前时刻的真实状态（不能破坏它）
    Mat cur_state = kf.statePost.clone();
    Mat cur_cov = kf.errorCovPost.clone();

    // 克隆当前状态向量和协方差矩阵作为起点
    Mat state = cur_state.clone();
    Mat cov = cur_cov.clone();
    for (int i = 0; i < steps; ++i) {
        // 设置卡尔曼滤波器的状态和协方差为当前值
        kf.statePost = state.clone();
        kf.errorCovPost = cov.clone();
        // 执行一步预测
        kf.predict();
        // 更新当前状态和协方差
        state = kf.statePost.clone();
        cov = kf.errorCovPost.clone();
    }

    // 返回最终预测的位置 (x, y)
    Point2f result(state.at<float>(0), state.at<float>(1));

    // 恢复当前帧状态，让后面 update() 的 correct 基于当前帧而不是75帧后
    kf.statePost = cur_state;
    kf.errorCovPost = cur_cov;
    return result;
}
    void update(const Point2f & center) {
        measurement = (Mat_<float>(2, 1) << center.x, center.y);
        kf.correct(measurement);
    }
};

int main() {
    Detector detector;
    list<TrackedArmor> tracked_armors;
    VideoCapture video("../imgs/8radps.avi");

    if (!video.isOpened()) {
        cerr << "Error: Could not open video file." << endl;
        return -1;
    }

    while (true) {
        Mat bgr_img;
        if (!video.read(bgr_img)) {
            cout << "End of video stream or failed to read frame." << endl;
            break;
        }

        // 检测装甲板
        list<Armor> detected_armors = detector.detect(bgr_img);
        if (detected_armors.empty()) {
            continue;  // 如果没有检测到任何装甲板，跳过此帧
        }

        // 创建一个映射以快速查找已跟踪的装甲板
        unordered_map<string, TrackedArmor *> tracked_armor_map;
        for (auto & tracked_armor : tracked_armors) {
            if (
                tracked_armor.armor && static_cast<size_t>(tracked_armor.armor->color) < COLORS.size() &&
                static_cast<size_t>(tracked_armor.armor->name) < ARMOR_NAMES.size()) {  // 边界检查
                string key = fmt::format(
                    "{}{}", COLORS[static_cast<size_t>(tracked_armor.armor->color)],
                    ARMOR_NAMES[static_cast<size_t>(tracked_armor.armor->name)]);
                tracked_armor_map[key] = &tracked_armor;
            }
        }

        // 更新卡尔曼滤波器并处理新检测到的装甲板
        for (auto & detected_armor : detected_armors) {
            if (
                static_cast<size_t>(detected_armor.color) >= COLORS.size() ||
                static_cast<size_t>(detected_armor.name) >= ARMOR_NAMES.size()) {
                continue;  // 忽略无效的装甲板
            }

            string key = fmt::format(
                "{}{}", COLORS[static_cast<size_t>(detected_armor.color)],
                ARMOR_NAMES[static_cast<size_t>(detected_armor.name)]);

            if (tracked_armor_map.find(key) != tracked_armor_map.end()) {
                TrackedArmor * tracked_armor = tracked_armor_map[key];
                if (tracked_armor && tracked_armor->armor) {
                    tracked_armor->update(detected_armor.get_center());
                }
            } else {
                // 对于新的装甲板，添加到跟踪列表
                TrackedArmor new_tracked_armor;
                new_tracked_armor.armor = make_shared<Armor>(detected_armor.left, detected_armor.right);
                if (new_tracked_armor.armor) {
                    new_tracked_armor.init(detected_armor.get_center());
                    tracked_armors.push_back(new_tracked_armor);
                }
            }
        }

        // 清除未匹配的装甲板（可选）
        tracked_armors.remove_if([](const TrackedArmor & ta) { return !ta.initialized || !ta.armor; });

        // 绘制检测到的装甲板信息
        Mat draw_armor = bgr_img.clone();
        for (const auto & detected_armor : detected_armors) {
            tools::draw_points(draw_armor, detected_armor.points);
            tools::draw_text(
                draw_armor,
                fmt::format("{},{}{:.2f} Distance: {:.2f} mm", COLORS[static_cast<size_t>(detected_armor.color)],
                            ARMOR_NAMES[static_cast<size_t>(detected_armor.name)], detected_armor.confidence,
                            detected_armor.distance),
                detected_armor.left.top,
                1,                  
                Scalar(0, 255, 0), 
                2
            );
        }

        // 只绘制最新的预测位置
        if (!tracked_armors.empty()) {
            auto & latest_tracked_armor = tracked_armors.back();  // 获取最后添加的TrackedArmor
            if (latest_tracked_armor.initialized) {
                Point2f predicted_center = latest_tracked_armor.predict(75);
                tools::draw_points(draw_armor, vector<Point2f>{predicted_center}, Scalar(0, 255, 0), 6);  // 绘制预测位置
            }
        }

        imshow("Detected Armors", draw_armor);
        auto key = waitKey(25);
        if (key == 'q') {
            break;
        }
    }

    // 释放资源
    cv::destroyAllWindows();
    video.release();

    return 0;
}