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
{// 彩色图转灰度图
cv::Mat gray;
cv::cvtColor(bgr_img, gray, cv::COLOR_BGR2GRAY);

// 进行二值化（灯条是亮的，用阈值提亮）
cv::Mat binary;
cv::threshold(gray, binary, 200, 255, cv::THRESH_BINARY);

// 获取轮廓点
std::vector<std::vector<cv::Point>> contours;
cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
 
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
lightbars.sort([](const Lightbar & a, const Lightbar & b) { return a.center.x < b.center.x; });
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
        cv::Mat rvec, tvec;
try {
    // 执行 PnP 解算
    solve_pnp(armor, rvec, tvec);
    armor.distance = calculate_distance(tvec);   // 存距离，main.cpp 要画

    // 创建图像副本用于绘制结果
    cv::Mat draw_img = bgr_img.clone();

    // 获取装甲板的角点和中心点
    auto corners = armor.get_corners();
    auto center = armor.get_center();

    // 在图像上绘制装甲板的角点和距离信息
    for (const auto & pt : corners) {
        cv::circle(draw_img, pt, 3, cv::Scalar(0, 0, 255), -1);
    }
    cv::circle(draw_img, center, 4, cv::Scalar(0, 255, 0), -1);
    cv::putText(draw_img, fmt::format("{:.0f}", calculate_distance(tvec)), center + cv::Point2f(10, -10),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

    // 将处理过的装甲板加入列表
    armors.emplace_back(armor);
} catch (const std::exception & e) {
    continue;
}

      } catch (const std::exception & e) {
        continue;
      }
    }
  }
  return armors;
}

bool Detector::check_geometry(const Lightbar & lightbar)
{
    // 竖直偏差 < 45°（angle_error 是弧度）
    if (lightbar.angle_error > 45.0 * CV_PI / 180.0) return false;
    // 长宽比 ∈ (1.5, 20)
    if (!(lightbar.ratio > 1.5 && lightbar.ratio < 20.0)) return false;
    // 长度 > 8 像素
    if (lightbar.length < 8.0) return false;
    return true;
}
  //判断灯条是否满足：竖直偏差 < 45°，长宽比 ∈ (1.5, 20)，长度 > 8 像素。


  bool Detector::check_geometry(const Armor & armor)
{
    // 两灯条中心间距 / 较长灯条长度 ∈ (1, 5)  → armor.ratio
    if (!(armor.ratio > 1.0 && armor.ratio < 5.0)) return false;
    // 较长/较短 < 1.5  → armor.side_ratio
    if (armor.side_ratio > 1.5) return false;
    // 最大矩形夹角误差 < 25°
    if (armor.rectangular_error > 25.0 * CV_PI / 180.0) return false;
    return true;
}//判断装甲板是否满足：
 

bool Detector::check_name(const Armor & armor)
{
  // 要求分类置信度大于 0.8，返回是否通过筛选。
    return armor.confidence > 0.8;

}

Color Detector::get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour)
{ // 先把轮廓画成掩码，取这个区域的 BGR 均值
    cv::Mat mask = cv::Mat::zeros(bgr_img.size(), CV_8UC1);
    std::vector<std::vector<cv::Point>> pts{contour};
    cv::drawContours(mask, pts, -1, cv::Scalar(255), cv::FILLED);
    cv::Scalar mean = cv::mean(bgr_img, mask);
    // BGR: mean[0]=蓝, mean[2]=红；蓝色大返回 blue
    if (mean[0] > mean[2]) return Color::blue;
    return Color::red;
  // 统计轮廓像素的红、蓝通道总值；蓝色总值更大时返回 blue，否则返回 red。
  
}

cv::Mat Detector::get_pattern(const cv::Mat & bgr_img, const Armor & armor)
{
  // 延长灯条获得装甲板角点
  // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
  // 延长灯条获得装甲板角点
auto tl = armor.left.top + (armor.left.top - armor.left.bottom) * 1.125;
auto bl = armor.left.bottom + (armor.left.bottom - armor.left.top) * 1.125;
auto tr = armor.right.top + (armor.right.top - armor.right.bottom) * 1.125;
auto br = armor.right.bottom + (armor.right.bottom - armor.right.top) * 1.125;
  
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
std::vector<cv::Point2f> img_points = {
    armor.left.top,
    armor.right.top,
    armor.right.bottom,
    armor.left.bottom
};

cv::Mat camera_matrix = this->CAMERA_MATRIX;
cv::Mat dist_coeffs = this->DISTORTION_COEFF;

// 执行 PnP 解算
cv::solvePnP(object_points, img_points, camera_matrix, dist_coeffs, rvec, tvec);

}


double Detector::calculate_distance(const cv::Mat & tvec)
{
    return cv::norm(tvec);  // 毫米
}
  // 计算装甲板中心到相机的距离
  


}  // namespace auto_aim