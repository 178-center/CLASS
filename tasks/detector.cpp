//TODO
#include "detector.hpp"

#include <fmt/format.h>

#include "../include/img_tools.hpp"

namespace auto_aim
{

Detector::Detector()
: CAMERA_MATRIX(
    (cv::Mat_<double>(3, 3) << 1.272839738190869e+03, 0, 3.459885430731165e+02, 0,
     1.272339252547457e+03, 2.519683753050819e+02, 0, 0, 1)),
  DISTORTION_COEFF((cv::Mat_<double>(4, 1) << -0.103600289802457, 0.222426187179441, 0, 0))
{
  // 初始化深度学习模型
  net = cv::dnn::readNetFromONNX("../tiny_resnet.onnx");
  if (net.empty()) {
    throw std::runtime_error("Error: Model not loaded.");
  }
}
std::list<Armor> Detector::detect(const cv::Mat & bgr_img)
{
  // 彩色图转灰度图

  // 进行二值化

  // 获取轮廓点

  // 获取灯条
  std::size_t lightbar_id = 0;
  std::list<Lightbar> lightbars;
  for (const auto & contour : contours) {
    auto rotated_rect = cv::minAreaRect(contour);
    auto lightbar = Lightbar(rotated_rect, lightbar_id);

    if (!check_geometry(lightbar)) continue;

    lightbar.color = get_color(bgr_img, contour);
    lightbars.emplace_back(lightbar);
    lightbar_id += 1;
  }

  // 将灯条从左到右排序

  // 获取装甲板
  std::list<Armor> armors;

  for (auto left = lightbars.begin(); left != lightbars.end(); left++) {
    for (auto right = std::next(left); right != lightbars.end(); right++) {
      if (left->color != right->color) continue;

      auto armor = Armor(*left, *right);
      if (!check_geometry(armor)) continue;

      armor.pattern = get_pattern(bgr_img, armor);

      classify(armor);
      if (!check_name(armor)) continue;

      
      cv::Mat rvec, tvec;
      try {
        // 执行 PnP 解算

        // 创建图像副本用于绘制结果

        // 获取装甲板的角点和中心点

        // 在图像上绘制装甲板的角点和距离信息

        // 将处理过的装甲板加入列表

      } catch (const std::exception & e) {
        continue;
      }
    }
  }
  return armors;
}

bool Detector::check_geometry(const Lightbar & lightbar)
{
  //判断灯条是否满足：竖直偏差 < 45°，长宽比 ∈ (1.5, 20)，长度 > 8 像素。
}

bool Detector::check_geometry(const Armor & armor)
{
  // 判断装甲板是否满足：
  // 两灯条中心间距 / 较长灯条长度 ∈ (1, 5)，
  // 较长灯条长度 / 较短灯条长度 < 1.5，
  // 最大矩形夹角误差 < 25°。
}

bool Detector::check_name(const Armor & armor)
{
  // 要求分类置信度大于 0.8，返回是否通过筛选。
  
}

Color Detector::get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour)
{
  // 统计轮廓像素的红、蓝通道总值；蓝色总值更大时返回 blue，否则返回 red。
  
}

cv::Mat Detector::get_pattern(const cv::Mat & bgr_img, const Armor & armor)
{
  // 延长灯条获得装甲板角点
  // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
  auto tl = ;
  auto bl = ;
  auto tr = ;
  auto br = ;
  
  //获取roi区域
  auto roi_left = std::max<int>(std::min(tl.x, bl.x), 0);
  auto roi_top = std::max<int>(std::min(tl.y, tr.y), 0);
  auto roi_right = std::min<int>(std::max(tr.x, br.x), bgr_img.cols);
  auto roi_bottom = std::min<int>(std::max(bl.y, br.y), bgr_img.rows);
  auto roi_tl = cv::Point(roi_left, roi_top);
  auto roi_br = cv::Point(roi_right, roi_bottom);
  auto roi = cv::Rect(roi_tl, roi_br);

  return bgr_img(roi);
}

void Detector::classify(Armor & armor)

{
  cv::dnn::Net net = cv::dnn::readNetFromONNX("../tiny_resnet.onnx");
  cv::Mat gray;
  cv::cvtColor(armor.pattern, gray, cv::COLOR_BGR2GRAY);

  auto input = cv::Mat(32, 32, CV_8UC1, cv::Scalar(0));
  auto x_scale = static_cast<double>(32) / gray.cols;
  auto y_scale = static_cast<double>(32) / gray.rows;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(gray.rows * scale);
  auto w = static_cast<int>(gray.cols * scale);
  auto roi = cv::Rect(0, 0, w, h);
  cv::resize(gray, input(roi), {w, h});

  auto blob = cv::dnn::blobFromImage(input, 1.0 / 255.0, cv::Size(), cv::Scalar());

  net.setInput(blob);
  cv::Mat outputs = net.forward();

  // softmax
  float max = *std::max_element(outputs.begin<float>(), outputs.end<float>());
  cv::exp(outputs - max, outputs);
  float sum = cv::sum(outputs)[0];
  outputs /= sum;

  double confidence;
  cv::Point label_point;
  cv::minMaxLoc(outputs.reshape(1, 1), nullptr, &confidence, nullptr, &label_point);
  int label_id = label_point.x;

  armor.confidence = confidence;
  if (confidence > 0.5 && confidence < 0.8) std::cout << confidence << std::endl;
  armor.name = static_cast<ArmorName>(label_id);
}
void Detector::solve_pnp(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec)
{
  // 定义装甲板的 3D 模型点（单位：毫米）
  std::vector<cv::Point3f> object_points = {
    cv::Point3f(-63, -30, 0),  // 左上
    cv::Point3f(63, -30, 0),   // 右上
    cv::Point3f(63, 30, 0),    // 右下
    cv::Point3f(-63, 30, 0)    // 左下
  };

  // 获取装甲板的 2D 角点


  cv::Mat camera_matrix = this->CAMERA_MATRIX;
  cv::Mat dist_coeffs = this->DISTORTION_COEFF;

  // 执行 PnP 解算
}

double Detector::calculate_distance(const cv::Mat & tvec)
{
  // 计算装甲板中心到相机的距离
  
}

}  // namespace auto_aim