/**
 * @file estimator_node.cpp
 * @author Jaehyung Jung (lastflowers@snu.ac.kr)
 * @brief Main node for smsckf_nesl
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

#include <stdio.h>
#include <thread>
#include <mutex>
#include <queue>
#include <condition_variable>
#include <fstream>
#include <tuple>

#include <fstream>

#include "core/msckf.h"
#include "core/mapmanager.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>

std::condition_variable con;
std::queue<sensor_msgs::msg::Imu::SharedPtr> imu_buf;
std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> feature_buf;
std::queue<sensor_msgs::msg::NavSatFix::SharedPtr> gps_buf;

std::vector<sensor_msgs::msg::Imu::SharedPtr> imu_init_buf;
std::vector<sensor_msgs::msg::NavSatFix::SharedPtr> gps_init_buf;
std::vector<sensor_msgs::msg::MagneticField::SharedPtr> mag_init_buf;

std::mutex m_buf;  // imu and feature buffer mutex
std::mutex m_estimator;  // msckf mutex
std::mutex m_fast;  // mutex for fast propagation state
std::mutex m_mag;  // mutex for mag buffer

double last_imu_t = 0;
bool init_filter = false;
MapManager FeatureMap;
int k = 0;
int cnt_img = 0;
bool flag_update = false;
double last_img_t = 0;
double total_time = 0;

// Global vars for fast propagator
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_fast;

V4d fast_q(1.0, 0.0, 0.0, 0.0);
V3d fast_p(0.0, 0.0, 0.0);
V3d fast_v(0.0, 0.0, 0.0);
V3d fast_ba(0.0, 0.0, 0.0);
V3d fast_bg(0.0, 0.0, 0.0);
V3d fast_grv(0.0, 0.0, 9.81);

M15d fast_cov_X_ = M15d::Zero();


double fast_t0 = 0.0;
// bool is_fast = false;
bool is_fast = true;

// R^{Vehicle}_{IMU}
M3d R_vi;

// Tmp: save execution time
std::ofstream info_fout;

void predict_propagator(const sensor_msgs::msg::Imu::SharedPtr imu_msg) {
  V3d f_hat(imu_msg->linear_acceleration.x,
    imu_msg->linear_acceleration.y,
    imu_msg->linear_acceleration.z);
  f_hat -= fast_ba;
  V3d w_hat(imu_msg->angular_velocity.x,
    imu_msg->angular_velocity.y,
    imu_msg->angular_velocity.z);
  w_hat -= fast_bg;
  double t_cur = imu_msg->header.stamp.sec + imu_msg->header.stamp.nanosec * 1e-9;
  double dt = t_cur - fast_t0;
  fast_t0 = t_cur;

  M3d Rgb0 = nesl::quat2dcm(fast_q);
  fast_p = fast_p + fast_v*dt + 0.5*dt*dt*(Rgb0*f_hat + fast_grv);
  fast_v = fast_v + dt*(Rgb0*f_hat + fast_grv);
  V3d theta_hat = w_hat * dt;
  V4d del_quat = nesl::rvec2quat(theta_hat);
  fast_q = nesl::quatMultiply(fast_q, del_quat);
}

void update_propagator(const rclcpp::Node::SharedPtr node_) {
  auto msckf_node = std::dynamic_pointer_cast<MSCKF>(node_);
  NavState Xi = msckf_node->getNavState();
  
  fast_cov_X_ = msckf_node->getNavCovariance();  
  // std::cout << "fast_cov_X_(0,0): " << fast_cov_X_(0, 0) << std::endl;

  fast_q = Xi.T.q;
  fast_p = Xi.T.p;
  fast_v = Xi.v;
  fast_ba = Xi.ba;
  fast_bg = Xi.bg;
  fast_grv = msckf_node->getGravity();

  std::queue<sensor_msgs::msg::Imu::SharedPtr> tmp_imu_buf = imu_buf;
  for (sensor_msgs::msg::Imu::SharedPtr tmp_imu_msg;
       !tmp_imu_buf.empty(); tmp_imu_buf.pop()) {
    predict_propagator(tmp_imu_buf.front());
  }
  is_fast = true;
}

void imu_callback(const sensor_msgs::msg::Imu::SharedPtr imu_msg) {
  // std::cout << "imu callback" << std::endl;
  // RCLCPP_INFO(node->get_logger(), "imu data received");
  if (imu_msg->header.stamp.sec + imu_msg->header.stamp.nanosec * 1e-9 <= last_imu_t) {
    // RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "IMU messages in disorder!");
    return;
  }

  // Rotate from imu to vehicle frame
  V3d f_raw(imu_msg->linear_acceleration.x,
    imu_msg->linear_acceleration.y,
    imu_msg->linear_acceleration.z);
  
  V3d w_raw(imu_msg->angular_velocity.x,
    imu_msg->angular_velocity.y,
    imu_msg->angular_velocity.z);

  V3d f_rot = R_vi * f_raw;
  V3d w_rot = R_vi * w_raw;

  auto imu_rot = std::make_shared<sensor_msgs::msg::Imu>();
  imu_rot->header = imu_msg->header;
  imu_rot->angular_velocity.x = w_rot(0);
  imu_rot->angular_velocity.y = w_rot(1);
  imu_rot->angular_velocity.z = w_rot(2);

  imu_rot->linear_acceleration.x = f_rot(0);
  imu_rot->linear_acceleration.y = f_rot(1);
  imu_rot->linear_acceleration.z = f_rot(2);


  std::lock_guard<std::mutex> lock(m_buf);
  imu_buf.push(imu_rot);
  con.notify_one();

  // Fast propagation
  auto start_time = rclcpp::Clock().now();
  m_fast.lock();
  if (is_fast) {
    // std::cout << "predict called !!!" << std::endl;
    predict_propagator(imu_msg);
    auto fast_odom = std::make_shared<nav_msgs::msg::Odometry>();
    fast_odom->header = imu_msg->header;
    fast_odom->header.frame_id = "world";
    fast_odom->child_frame_id = "IMU";
    fast_odom->pose.pose.position.x = fast_p(0);
    fast_odom->pose.pose.position.y = fast_p(1);
    fast_odom->pose.pose.position.z = fast_p(2);
    fast_odom->pose.pose.orientation.w = fast_q(0);
    fast_odom->pose.pose.orientation.x = fast_q(1);
    fast_odom->pose.pose.orientation.y = fast_q(2);
    fast_odom->pose.pose.orientation.z = fast_q(3); 
    fast_odom->twist.twist.linear.x = fast_v(0);
    fast_odom->twist.twist.linear.y = fast_v(1);
    fast_odom->twist.twist.linear.z = fast_v(2);
    
    // std::cout << "fast_cov_X_(0,0): " << fast_cov_X_(0, 0) << std::endl;

    for (unsigned int i = 0; i < 15; ++i)
      fast_odom->pose.covariance[i] = fast_cov_X_(i, i);
    pub_fast->publish(*fast_odom);
  }
  m_fast.unlock();
  double fast_processing_time = (rclcpp::Clock().now() - start_time).seconds();

  // std::cout << "###########################" << fast_processing_time << std::endl;
}


void feature_callback(const sensor_msgs::msg::PointCloud2::SharedPtr feature_msg) {
//  ROS_INFO("feature called : %d", ++cnt_img);
  m_buf.lock();
  feature_buf.push(feature_msg);
  m_buf.unlock();
  con.notify_one();
}

void gps_callback(const sensor_msgs::msg::NavSatFix::SharedPtr gps_msg) {
    // RCLCPP_INFO(this->get_logger(), "GPS called");
    std::lock_guard<std::mutex> lock(m_buf);
    gps_buf.push(gps_msg);
    con.notify_one();
}

void mag_callback(const sensor_msgs::msg::MagneticField::SharedPtr mag_msg) {
    if (!init_filter) {
        std::lock_guard<std::mutex> lock(m_mag);
        mag_init_buf.push_back(mag_msg);
    }
}

std::vector<
  std::tuple<std::vector<sensor_msgs::msg::Imu::SharedPtr>,
             sensor_msgs::msg::PointCloud2::SharedPtr,
             sensor_msgs::msg::NavSatFix::SharedPtr>> getMeasurements(rclcpp::Node::SharedPtr node_) {
    
    std::vector<
      std::tuple<std::vector<sensor_msgs::msg::Imu::SharedPtr>,
                 sensor_msgs::msg::PointCloud2::SharedPtr,
                 sensor_msgs::msg::NavSatFix::SharedPtr>> measurements;
    auto msckf_node = std::dynamic_pointer_cast<MSCKF>(node_);

  while(true){

    if (imu_buf.empty() || feature_buf.empty()) break;

    if (!(imu_buf.back()->header.stamp.sec + imu_buf.back()->header.stamp.nanosec * 1e-9 >
          feature_buf.front()->header.stamp.sec + feature_buf.front()->header.stamp.nanosec * 1e-9 + msckf_node->getTimeOffset())) break;

    if (!(imu_buf.front()->header.stamp.sec + imu_buf.front()->header.stamp.nanosec * 1e-9 <
          feature_buf.front()->header.stamp.sec + feature_buf.front()->header.stamp.nanosec * 1e-9 + msckf_node->getTimeOffset())) {
        // RCLCPP_WARN(this->get_logger(), "throw img, only happen at the beginning");
        feature_buf.pop();
        continue;
    }

    sensor_msgs::msg::PointCloud2::SharedPtr img_msg = feature_buf.front();
    double ts_img = img_msg->header.stamp.sec + img_msg->header.stamp.nanosec * 1e-9 + msckf_node->getTimeOffset();
    feature_buf.pop();

    // Get IMUs
    std::vector<sensor_msgs::msg::Imu::SharedPtr> IMUs;
    while (imu_buf.front()->header.stamp.sec + imu_buf.front()->header.stamp.nanosec * 1e-9 < ts_img) {
        IMUs.emplace_back(imu_buf.front());
        imu_buf.pop();
    }
    // if (IMUs.empty()) RCLCPP_WARN(this->get_logger(), "no imu btw two images");

    // Get the latest gps message
    sensor_msgs::msg::NavSatFix::SharedPtr gps_msg;
    if (!gps_buf.empty()) {
        while (gps_buf.front()->header.stamp.sec + gps_buf.front()->header.stamp.nanosec * 1e-9 < ts_img) {
            gps_msg = gps_buf.front();
            gps_buf.pop();
            if (gps_buf.empty()) break;
        }
    }


    std::tuple<std::vector<sensor_msgs::msg::Imu::SharedPtr>,
                sensor_msgs::msg::PointCloud2::SharedPtr,
                sensor_msgs::msg::NavSatFix::SharedPtr> temp_tuple
        = std::make_tuple(IMUs, img_msg, gps_msg);
    measurements.emplace_back(temp_tuple);

  }
  return measurements;
}

void process(rclcpp::Node::SharedPtr node_){
  RCLCPP_INFO(node_->get_logger(), "Process function started.");

  while(true){
    std::vector<
      std::tuple<std::vector<sensor_msgs::msg::Imu::SharedPtr>,
                 sensor_msgs::msg::PointCloud2::SharedPtr,
                 sensor_msgs::msg::NavSatFix::SharedPtr>> measurements;

    // Block process thread until measurements are ready.
    // Escape when the below condition is true and con is notified
    // Lambda: [&]{return}: [&] captures all variables by reference.
    // Implemented in VINS-mono HKUST 2018.
    std::unique_lock<std::mutex> lk(m_buf);
    con.wait(lk, [&]
      { return (measurements = getMeasurements(node_)).size() != 0; });
    lk.unlock();

    // Filter main loop
    m_estimator.lock();
    auto msckf_node = std::dynamic_pointer_cast<MSCKF>(node_);

    for (auto& measurement : measurements){
      // Retrieve buffer
      std::vector<sensor_msgs::msg::Imu::SharedPtr> meas_imu = std::get<0>(measurement);
      sensor_msgs::msg::PointCloud2::SharedPtr meas_img = std::get<1>(measurement);
      sensor_msgs::msg::NavSatFix::SharedPtr meas_gps = std::get<2>(measurement);


      // Do filter initialization
      if (!init_filter) {
        imu_init_buf.insert(imu_init_buf.end(), meas_imu.begin(), meas_imu.end());


        if (meas_gps != nullptr) {
          gps_init_buf.push_back(meas_gps);
        }

        // Given a sufficient IMU meas
        if (imu_init_buf.size() > msckf_node->NUM_INIT_SAMPLES_) {

          last_imu_t = meas_imu.back()->header.stamp.sec + meas_imu.back()->header.stamp.nanosec * 1e-9;
          init_filter = true;


          m_mag.lock();
          std::vector<sensor_msgs::msg::MagneticField::SharedPtr> tmp_mag_buf = mag_init_buf;

          m_mag.unlock();
          msckf_node->InitializeState(imu_init_buf, gps_init_buf, tmp_mag_buf);

          imu_init_buf.clear();
          gps_init_buf.clear();
          mag_init_buf.clear();

          last_img_t = meas_img->header.stamp.sec + meas_img->header.stamp.nanosec * 1e-9 + msckf_node->getTimeOffset();
          init_filter = true;
        }
        last_img_t = meas_img->header.stamp.sec + meas_img->header.stamp.nanosec * 1e-9 + msckf_node->getTimeOffset();

      } 
      else {
        auto img_msg = meas_img;

        // INS prediction
        auto start_time = rclcpp::Clock().now();
        for (auto &imu_msg : meas_imu){
          double now_imu_t = imu_msg->header.stamp.sec + imu_msg->header.stamp.nanosec * 1e-9;
          double imu_dt;
          // imu_dt = now_imu_t - last_imu_t;
          if (flag_update){
              flag_update = false;
              imu_dt = now_imu_t - last_img_t;
          }
          else {
              imu_dt = now_imu_t - last_imu_t;
          }
          last_imu_t = now_imu_t;
          msckf_node->propagate(imu_msg, imu_dt, now_imu_t);
          k++;

          // GPS update if available
          if (meas_gps != NULL && msckf_node->use_gps_) {
            if (fabs(meas_gps->header.stamp.sec + meas_gps->header.stamp.nanosec * 1e-9 - now_imu_t) < 0.5*imu_dt) {
              msckf_node->correct_position(meas_gps, FeatureMap.frame_id_);
            }
          }
        }
        double imu_processing_time =
            (rclcpp::Clock().now()-start_time).seconds();
        // Feature Manager
        start_time = rclcpp::Clock().now();
        FeatureMap.AddFeatures(img_msg);
        double feature_processing_time =
            (rclcpp::Clock().now()-start_time).seconds();

        // Find deadTracks & update filter
        start_time = rclcpp::Clock().now();
        // propagate IMU state to img stamp
        double img_t = img_msg->header.stamp.sec + img_msg->header.stamp.nanosec * 1e-9 + msckf_node->getTimeOffset();

        double imu_t = meas_imu.back()->header.stamp.sec + meas_imu.back()->header.stamp.nanosec * 1e-9;
        double gap = img_t - imu_t;
        if (FeatureMap.isStatic_){
          // Xmsckf.zupt(FeatureMap.frame_id_);
        }

        if (FeatureMap.isdeadTracks() && msckf_node->use_vision_){
          flag_update = true;
          msckf_node->propagate(meas_imu.back(),gap, start_time.seconds());
          // filter update
          msckf_node->correct(FeatureMap.deadTracks_,
                         FeatureMap.frame_id_,
                         meas_imu.back());
          FeatureMap.deadTracks_.clear();
        }
        double update_processing_time =
            (rclcpp::Clock().now()-start_time).seconds();
        // Augment sliding-window
        start_time = rclcpp::Clock().now();
        msckf_node->AugmentSLW(FeatureMap.frame_id_, meas_imu.back());
        RCLCPP_INFO(node_->get_logger(), "data seq IMU: %d, IMG: %d", k, FeatureMap.frame_id_++);
        double augment_processing_time =
            (rclcpp::Clock().now()-start_time).seconds();

        //Publish updated state
        start_time = rclcpp::Clock().now();
        std_msgs::msg::Header header = img_msg->header;
        msckf_node->pubFilterState(header);
        double pub_processing_time =
            (rclcpp::Clock().now()-start_time).seconds();

        total_time += imu_processing_time + feature_processing_time
          + update_processing_time + augment_processing_time;
        // std::cout << imu_processing_time << ", " <<
        //             feature_processing_time << ", " <<
        //             update_processing_time << ", " <<
        //             augment_processing_time << ", " <<
        //             pub_processing_time << std::endl;

        // Save execution time
        double time_i = imu_processing_time + feature_processing_time
          + update_processing_time + augment_processing_time;
        // info_fout.precision(6);
        // info_fout << time_i << " " << msckf_node->getNumUpdatePoints() << std::endl;

        last_img_t = img_t;
      }
    }
    // Update fast propagator
    m_buf.lock();
    m_fast.lock();
    if (init_filter) {
      fast_t0 = last_img_t;
      update_propagator(node_);
      // std::cout << "################ Num of IMU buffer AFTER update: " 
      //   << imu_buf.size() << std::endl;
    }
    m_fast.unlock();
    m_buf.unlock();
    m_estimator.unlock();
  }

}

int main(int argc, char **argv)
{
  // info_fout.open("/home/nesl/Desktop/estimator_node_time.txt");
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node_est = std::make_shared<MSCKF>(options);

  R_vi = node_est->Rvi_;
  node_est->registerPub();
  pub_fast = node_est->create_publisher<nav_msgs::msg::Odometry>("/smsckf_nesl/imu_state", rclcpp::QoS(rclcpp::KeepLast(100)));

  FeatureMap.LoadParameters(node_est);

  std::cout << "loop spin---" << std::endl;
  auto sub_imu = node_est->create_subscription<sensor_msgs::msg::Imu>(
    "imu", rclcpp::QoS(rclcpp::KeepLast(2000)), imu_callback);

  auto sub_feature = node_est->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/stracker/feature", rclcpp::QoS(rclcpp::KeepLast(2000)), feature_callback);

  auto sub_gps = node_est->create_subscription<sensor_msgs::msg::NavSatFix>(
    "gps", rclcpp::QoS(rclcpp::KeepLast(2000)), gps_callback);

  auto sub_mag = node_est->create_subscription<sensor_msgs::msg::MagneticField>(
    "mag", rclcpp::QoS(rclcpp::KeepLast(2000)), mag_callback);
  std::thread VIO_thread(process, node_est); 
  rclcpp::spin(node_est);

  // info_fout.close();
  // std::cout << "estimator_node, Total excute time: " << total_time << "[sec]" << std::endl;
  rclcpp::shutdown();
  return 0;
}
