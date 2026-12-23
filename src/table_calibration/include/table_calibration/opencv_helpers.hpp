#pragma once
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <table_calibration/geometry.hpp>
#include <stdexcept>
#include <vector>
namespace table_calibration {
inline std::vector<cv::Point2f> corrected(const std::vector<cv::Point2f>& raw,
    bool use_k,const cv::Mat& k,const cv::Mat& d) {
  if (!use_k) return raw;
  std::vector<cv::Point2f> result;
  cv::undistortPoints(raw,result,k,d,cv::noArray(),k);
  return result;
}
inline Homography to_array(const cv::Mat &input) {
  if(input.rows!=3||input.cols!=3||!cv::checkRange(input))
    throw std::runtime_error("Invalid homography");
  cv::Mat h; input.convertTo(h,CV_64F);
  if(std::abs(cv::determinant(h))<1e-15) throw std::runtime_error("Singular homography");
  Homography a{}; for(int i=0;i<9;++i) a[i]=h.at<double>(i/3,i%3);
  return a;
}
inline void validate_intrinsics(const cv::Mat& k,const cv::Mat& d) {
  if(k.rows!=3||k.cols!=3||k.type()!=CV_64F||!cv::checkRange(k)||
     k.at<double>(0,0)<=0||k.at<double>(1,1)<=0||
     d.empty()||!cv::checkRange(d)||(d.total()!=4&&d.total()!=5&&d.total()!=8))
    throw std::runtime_error("Invalid K/D; use calibrated plumb_bob or rational_polynomial CameraInfo");
}
}
