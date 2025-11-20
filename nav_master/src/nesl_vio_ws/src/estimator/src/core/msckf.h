/**
 * @file msckf.h
 * @author Jaehyung Jung (lastflowers@snu.ac.kr)
 * @brief Multi-state constraint Kalman filter class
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


#ifndef MSCKF_H
#define MSCKF_H

// #include <ros/ros.h>
// #include <sensor_msgs/Imu.h>
// #include <sensor_msgs/PointCloud.h>
// #include <sensor_msgs/NavSatFix.h>
// #include <sensor_msgs/MagneticField.h>
// #include <nav_msgs/Odometry.h>
// #include <nav_msgs/Path.h>
// #include <tf/transform_broadcaster.h>
// #include <sensor_msgs/PointCloud.h>
// #include <sensor_msgs/PointCloud2.h>
// #include <sensor_msgs/point_cloud2_iterator.h>
// #include <boost/math/distributions/chi_squared.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <boost/math/distributions/chi_squared.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include "std_msgs/msg/float64_multi_array.hpp"
#include <cstddef>
#include <typeinfo>

#include "../utils/define.h"
#include "../utils/Attitude.h"
#include "../utils/utils.h"
#include "../utils/NavEarth.h"


// nav_msgs::msg::Path path;

class MSCKF  : public rclcpp::Node
{
private:
  NavState Xi_; // 15-dim IMU-state
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_state;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_points;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_vio_residuals;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_vio_header;

  // 6-dim SLW-state<frame_id, Pose>
  std::map<int, Pose> Xs_;

  int DXI_; // dim. of IMU-state
  int DXS_; // dim. of SLW-state
  int DXA_; // dim. of Additional state
  V3d grv_; // gravity
  Eigen::MatrixXd cov_X_; // system's cov mtx
  M12d Q_; // process noise matrix
  double R_pix_; // meas. noise [pixel^2]
  double R_zupt_; // meas. noise [(m/s)^2]

  M4d Tbc_, Trl_, Tlr_;
  double MAX_DIST_, MIN_DIST_, COST_PROP_;
  double td_;  // cam-imu timeoffset: t_i = t_c + td_
  V3d ecef0_;  // Starting position in ECEF [m]

  struct trackINFO{
    V3d f_c1;
    V3d f_g; // global feature position
    Eigen::MatrixXd residual;
    Eigen::MatrixXd residual_sejong; // sejong equation
  };

  // tracking information for a single feature
  trackINFO track_info_;

  // MSCKF points for drawing
  std::vector<V3d> msckf_points_;

  // Chi squared test table
  static std::map<int, double> chi_squared_test_table_;


  // IMU Euler integration
  NavState propagateIMU_Euler
    (V3d fib_b, V3d wib_b, double dt);

  // cov_X propagate
  Eigen::MatrixXd propagateCovX(V3d fib_b, double dt, double now_imu_t);

  // Validate cov matrix
  // if cov mtx is not positive definite
  // make it as positive definite
  // by modifying its eigenvalues
  Eigen::MatrixXd validateCovMtx(Eigen::MatrixXd P_mtx);

  V3d triangulateTwoViews
    (const std::pair<int,
      std::vector<std::pair<int, V4d>>> &track);

  // Feature triangulation within all SLWs
  // input : single feature track,
  //         initial guess
  // output : true/false meaning
  //          triangulated feature is usable or not
  bool triangulateTrackWithGN
    (const std::pair<int,
    std::vector<std::pair<int, V4d>>> &track,
   V3d f_c0);

  // calculate Measurement Jacobian
  void calculatesMeasJacobian
    (const std::pair<int,
      std::vector<std::pair<int, V4d>>> &track,
     Eigen::MatrixXd &H_x,
     Eigen::MatrixXd &H_f,
     int frame_id_, V3d w_hat);

  void calculateMeasJacobian
    (const std::pair<int,
      std::vector<std::pair<int, V4d>>> &track,
     Eigen::MatrixXd &H_x,
     Eigen::MatrixXd &H_f,
     int frame_id_, V3d w_hat);

  // Chi-squared test before correcting
  bool ChiSquaredTest(double gamma, int dof);

  // Filter update computation
  void MeasurementUpdate(const Eigen::MatrixXd &Ho,
                         const Eigen::VectorXd &ro,
                         int frame_id);

  // Update IMU related state (15-dim)
  void UpdateIMUstate(V15d delx);

  // Update Sliding Window related state (6N-dim)
  void UpdateSLWstate(Eigen::VectorXd delx,
                      int frame_id);

public:
  // Constructor
  explicit MSCKF(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  // Load params - init P0 and Q
  void LoadParameters();

  // Initialize filter states
  void InitializeState(
  std::vector<sensor_msgs::msg::Imu::SharedPtr> &imu_buf,
  std::vector<sensor_msgs::msg::NavSatFix::SharedPtr> &gps_buf,
  std::vector<sensor_msgs::msg::MagneticField::SharedPtr> &mag_buf);

  // INS prediction
  void propagate(const std::shared_ptr<sensor_msgs::msg::Imu> &imu_msg,
                 double dt, double now_imu_t);

  void correct_position(const sensor_msgs::msg::NavSatFix::SharedPtr& gps_msg,
    const int& frame_id);

  // Get filter states
  NavState getNavState();
  
  // Get IMU state covaraince
  M15d getNavCovariance();

  // Register ros publishers
  void registerPub();

  // Publish filter state
  void pubFilterState(const std_msgs::msg::Header &header);

  // Augment SLW state
  void AugmentSLW(int frame_id, const std::shared_ptr<sensor_msgs::msg::Imu> &imu_msg);

  // MSCKF update
  void correct
    (const std::map<int, std::vector<std::pair<int, V4d>>>
      &deadTracks, int frame_id, const sensor_msgs::msg::Imu::SharedPtr& imu_msg);

  // Zero velocity update
  void zupt(int frame_id);

  V3d getGravity();

  inline double getTimeOffset() { return td_; }

  int NUM_INIT_SAMPLES_;

  M3d Rvi_;

  bool use_vision_;
  bool use_gps_;
  int MAX_SLW_; // max sliding-window
  int MIN_SLW_; // min sliding-window
  inline int getNumUpdatePoints() { return msckf_points_.size(); }

};

#endif // MSCKF_H
