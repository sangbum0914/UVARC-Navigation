/**
 * @file stracker.h
 * @author Jaehyung Jung (lastflowers@snu.ac.kr)
 * @brief Feature tracking class for stereo images
 * @date 2021-03-30
 *
 * @copyright Copyright (c) 2020 Jaehyung Jung
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 * 
 * This code is ported from ROS1 to ROS2 by Hanyeol Lee (han2110@snu.ac.kr)
 * 2024. Oct. 
 *
 */


#ifndef STRACKER_H
#define STRACKER_H

// #include <ros/ros.h>
// #include <sensor_msgs/Image.h>
// #include <sensor_msgs/PointCloud.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

// #include <cv_bridge/cv_bridge.h>

#include <geometry_msgs/msg/point.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <cstring>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
// #include <opencv2/xfeatures2d.hpp>
#include <opencv2/imgproc.hpp>
#include <eigen3/Eigen/Dense>

#include <map>
#include <vector>
#include <rclcpp/node_options.hpp>

bool inBorder(const cv::Point2f &pt, int COL, int ROW);
void reduceVector(std::vector<cv::Point2f> &v, std::vector<uchar> status);
void reduceVector(std::vector<int> &v, std::vector<uchar> status);

class sTracker : public rclcpp::Node
{
  private:
      // left camera parameters: fu, fv, cu, cv
      std::vector<double> cam0_intrinsics_;

      // right camera parameters: fu, fv, cu, cv
      std::vector<double> cam1_intrinsics_;

      // left camera distortion coefficients
      // k1, k2, p1, p2
      std::vector<double> cam0_dcf_;

      // right camera distortion coefficients
      std::vector<double> cam1_dcf_;

      // Maximum number of features
      // set in .launch file
      int MAX_CNT_;

      // Minimum distant btw features
      // set in .launch file
      int MIN_DIST_;

      // radtan or equidistant: left and right should be the same
      std::string DISTORTION_MODEL_;

      // rclcpp::Logger logger_; // Logger object


  public:
    // constructor
    explicit sTracker(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    int wsize_; // for drawing
    int w_img_; // width of image
    int h_img_; // height of image
    double cur_time_; // current ts of tracker
    double prev_time_; // previous ts of tracker

    // img0 = left, img1 = right
    cv::Mat cur_img0_, cur_img1_, prev_img0_, prev_img1_;
    std::vector<cv::Point2f> cur_pts0_, cur_pts1_, prev_pts0_, prev_pts1_;
    std::vector<cv::Point2f> right_pts0_;

    // tracked points at left
    std::vector<cv::Point2f> n_pts0_, n_pts1_;

    // mask for corner extraction
    cv::Mat mask_;

    // feature id
    std::vector<int> ids_;
    std::vector<int> track_cnt_;

    // undistorted feature points for publish
    std::vector<cv::Point2f> cur_un_pts0_, cur_un_pts1_;

    // for calculating optical flow based on left
    std::map<int, cv::Point2f> cur_un_pts_map_, prev_un_pts_map_;
    std::vector<cv::Point2f> pts_velocity_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_img;  
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_match0;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_match1;
    // IMU-CAM ex/intrinsic params
    // void LoadParameters(ros::NodeHandle &n);
    void LoadParameters();

    void readStereoImage(const cv::Mat &img0_raw, const cv::Mat &img1_raw,
                        double cur_time);

    void readStereoORBImage(const cv::Mat &img0_raw, const cv::Mat &img1_raw,
                        double cur_time);                     
    // set mask for uniform distribution based on left image
    void setMask();

    // stack tracked features
    void addPoints();

    // update feature ID
    bool updateID(unsigned int i);

    // RANSAC: WHICH = 0:Left, 1:Right
    void rejectWithF(unsigned int WHICH);

    // undistortion wrapper
    void liftProjective(const Eigen::Vector2d& p,
                        Eigen::Vector3d& P, unsigned int WHICH) const;

    // distortion
    void distortion(const Eigen::Vector2d& p_u,
                    Eigen::Vector2d& d_u,
                    const Eigen::Vector4d& dist_coeff) const;
                    
    // feature undistortion
    void undistortedPoints();

    static int n_id;

};

#endif // STRACKER_H
