//TODO
#ifndef AUTO_AIM__ARMOR_HPP
#define AUTO_AIM__ARMOR_HPP
#include <cmath>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace auto_aim
{
enum Color
{
  red,
  blue,
  purple
};
const std::vector<std::string> COLORS = {"red", "blue", "purple"};

enum ArmorType
{
  big,
  small
};
const std::vector<std::string> ARMOR_TYPES = {"big", "small"};

enum ArmorName
{
  one,
  two,
  three,
  four,
  five,
  sentry,
  outpost,
  base,
  not_armor
};
const std::vector<std::string> ARMOR_NAMES = {"one",    "two",     "three", "four",     "five",
                                              "sentry", "outpost", "base",  "not_armor"};

enum ArmorPriority
{
  first = 1,
  second,
  third,
  forth,
  fifth
};

struct Lightbar
{
  std::size_t id;
  Color color;
  cv::Point2f center, top, bottom, top2bottom;
  std::vector<cv::Point2f> points;
  double angle, angle_error, length, ratio;

  Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id)
  {
    std::vector<cv::Point2f> corners(4);
    rotated_rect.points(&corners[0]);
    std::sort(corners.begin(), corners.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
      return a.y < b.y;
    });    
    this->id = id;                                   // 1. 给 id 赋值（参数名和成员同名，必须写 this->）
    center = (corners[0] + corners[1] + corners[2] + corners[3]) / 4.0f; // 2. 中心=四角平均
    top = (corners[0] + corners[1]) / 2.0f;          // 3. 按 y 排序后，上面两个角点取中
    bottom = (corners[2] + corners[3]) / 2.0f;       // 4. 下面两个角点取中
    top2bottom = bottom - top;                       // 5. 方向向量：从 top 指向 bottom
    length = cv::norm(top2bottom);                   // 6. 灯条长度（像素）
    angle = std::atan2(top2bottom.y, top2bottom.x);  // 7. 倾角，弧度
    angle_error = std::abs(angle - CV_PI / 2.0);     // 8. 与竖直方向(π/2)的偏差
    double max_side = std::max(rotated_rect.size.width, rotated_rect.size.height);
    double min_side = std::min(rotated_rect.size.width, rotated_rect.size.height);
    ratio = (min_side > 1e-6) ? max_side / min_side : 0.0;  // 9. 长宽比

    
    
    
    // 计算灯条中心、上下端点、方向向量、长度、倾角、竖直偏差和长宽比。角度使用弧度。
    points.emplace_back(top);
    points.emplace_back(bottom);
    

    
  };
};

struct Armor
{
  Color color;
  const Lightbar left, right;
  cv::Point2f center;       // 不是对角线交点，不能作为实际中心！
  cv::Point2f center_norm;  // 归一化坐标
  std::vector<cv::Point2f> points;

  double ratio;              // 两灯条的中点连线与长灯条的长度之比
  double side_ratio;         // 长灯条与短灯条的长度之比
  double rectangular_error;  // 灯条和中点连线所成夹角与π/2的差值

  ArmorType type;
  ArmorName name;
  ArmorPriority priority;
  cv::Mat pattern;
  double confidence;
  bool duplicated;
  cv::Point2f tl, tr, bl, br;
  std::vector<cv::Point2f> get_corners() const { return {tl, tr, br, bl}; }
  double distance;
  cv::Point2f get_center() const { return (tl + tr + br + bl) / 4.0f; }

  double yaw_raw;  // rad

  Armor(const Lightbar & left, const Lightbar & right) : left(left), right(right)
  {
    color = left.color;
    // 由左右灯条计算中心、四角、宽度与较长灯条的长度比、两灯条长度比及矩形夹角误差。
    tl = left.top;      // 1. 四个角：左上=左灯条上端，右上=右灯条上端
    tr = right.top;     //     (一定要和 detector 里 img_points 的点序对上)
    bl = left.bottom;   // 左下=左灯条下端，右下=右灯条下端
    br = right.bottom;

    center = get_center();   // 2. 中心 = 四角平均

    double long_len = std::max(left.length, right.length);   // 3. 较长灯条
    double short_len = std::min(left.length, right.length);  //    较短灯条
    double mid_len = cv::norm(right.center - left.center);   //    两灯条中点连线长

    ratio = (long_len > 1e-6) ? mid_len / long_len : 0.0;       // 4. 中点连线/长灯条长度
    side_ratio = (short_len > 1e-6) ? long_len / short_len : 0.0; // 5. 长/短 灯条长度比

    cv::Point2f mid_dir = right.center - left.center;    // 6. 中点连线方向
    cv::Point2f bar_dir = (left.top2bottom + right.top2bottom) / 2.0; // 灯条平均方向
    double len_bar = cv::norm(bar_dir);
    double cos_ang = (mid_len > 1e-9 && len_bar > 1e-9)
        ? (mid_dir.x * bar_dir.x + mid_dir.y * bar_dir.y) / (mid_len * len_bar) : 0.0;
    cos_ang = std::max(-1.0, std::min(1.0, cos_ang));   // 7. 防 acos 越界
    rectangular_error = std::abs(std::acos(cos_ang) - CV_PI / 2.0); // 与90°差多少
    
    points.emplace_back(left.top);
    points.emplace_back(right.top);
    points.emplace_back(right.bottom);
    points.emplace_back(left.bottom);
    
    
  };
};

}  // namespace auto_aim

#endif  // AUTO_AIM__ARMOR_HPP