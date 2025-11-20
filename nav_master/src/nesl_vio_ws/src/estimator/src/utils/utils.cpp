/*
 * COPYRIGHT AND PERMISSION NOTICE
 * Penn Software MSCKF_VIO
 * Copyright (C) 2017 The Trustees of the University of Pennsylvania
 * All rights reserved.
 */

#include "utils.h"
#include <vector>

namespace msckf_vio {
namespace utils {

Eigen::Isometry3d getTransformEigen(
    const rclcpp::Node* node,
    const std::string &field) {
  Eigen::Isometry3d T;
  cv::Mat c = getTransformCV(node, field);

  T.linear()(0, 0)   = c.at<double>(0, 0);
  T.linear()(0, 1)   = c.at<double>(0, 1);
  T.linear()(0, 2)   = c.at<double>(0, 2);
  T.linear()(1, 0)   = c.at<double>(1, 0);
  T.linear()(1, 1)   = c.at<double>(1, 1);
  T.linear()(1, 2)   = c.at<double>(1, 2);
  T.linear()(2, 0)   = c.at<double>(2, 0);
  T.linear()(2, 1)   = c.at<double>(2, 1);
  T.linear()(2, 2)   = c.at<double>(2, 2);
  T.translation()(0) = c.at<double>(0, 3);
  T.translation()(1) = c.at<double>(1, 3);
  T.translation()(2) = c.at<double>(2, 3);
  return T;
}

cv::Mat getTransformCV(const rclcpp::Node* node,
                       const std::string &field) {
  cv::Mat T;

  try {
    T = getKalibrStyleTransform(node, field);
  } catch (std::runtime_error &e) {
    RCLCPP_DEBUG(node->get_logger(), "Cannot read transform %s in kalibr format, trying old one!", field.c_str());
    try {
      T = getVec16Transform(node, field);
    } catch (std::runtime_error &e) {
      std::string msg = "Cannot read transform " + field + " error: " + e.what();
      RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str());
      throw std::runtime_error(msg);
    }
  }
  return T;
}


cv::Mat getVec16Transform(const rclcpp::Node* node,
                          const std::string &field) {
  std::vector<double> v;
  node->get_parameter(field, v);
  RCLCPP_INFO(node->get_logger(), "Successfully retrieved T_cam_imu: %d");
  for (size_t i = 0; i < v.size(); ++i) {
      RCLCPP_INFO(node->get_logger(), "T_cam_imu[%zu]: %f", i, v[i]);
  }
  if (v.size() != 16) {
    throw std::runtime_error("invalid vec16!");
  }
  cv::Mat T = cv::Mat(v).clone().reshape(1, 4); // one channel 4 rows
  return T;
}


cv::Mat getKalibrStyleTransform(const rclcpp::Node* node,
                                const std::string &field) {
  cv::Mat T = cv::Mat::eye(4, 4, CV_64FC1);
  rclcpp::Parameter param;

  if (!node->get_parameter(field, param)) {
    throw std::runtime_error("cannot find transform " + field);
  }

  if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    throw std::runtime_error("invalid transform " + field + ": wrong parameter type");
  }

  auto lines = param.as_double_array();
  if (lines.size() != 16) {
    throw std::runtime_error("invalid transform " + field + ": expected 16 elements, got " + std::to_string(lines.size()));
  }

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      T.at<double>(i, j) = lines[i * 4 + j];
    }
  }

  return T;


}

} // namespace utils
} // namespace msckf_vio
