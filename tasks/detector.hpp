#ifndef AUTO_AIM__DETECTOR_HPP
#define AUTO_AIM__DETECTOR_HPP

#include <list>
#include <opencv2/opencv.hpp>

#include "armor.hpp"

namespace auto_aim
{
class Detector
{
public:
  Detector();
  std::list<Armor> detect(const cv::Mat & bgr_img);

private:
  cv::Mat CAMERA_MATRIX;
  cv::Mat DISTORTION_COEFF;
  cv::dnn::Net net;
  bool check_geometry(const Lightbar & lightbar);  //灯条匹配条件
  bool check_geometry(const Armor & armor);        //装甲板匹配条件
  bool check_name(const Armor & armor);            //id匹配条件

  Color get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour);
  cv::Mat get_pattern(const cv::Mat & bgr_img, const Armor & armor);

  void classify(Armor & armor);

  void solve_pnp(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec);

  double calculate_distance(const cv::Mat & tvec);
};

}  // namespace auto_aim

#endif
