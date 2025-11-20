#ifndef INS_GPS_HPP
#define INS_GPS_HPP

#include <chrono>
#include <fstream>
#include <memory>
#include <queue>
#include <random>
#include <string>
#include <vector>
#include <thread>
#include <condition_variable>
#include <fstream>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/qos.hpp>

#include "tf2_ros/transform_broadcaster.h"

#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

#include <std_msgs/msg/string.hpp>

#include <nav_msgs/msg/path.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>

#include <Eigen/Geometry>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>

#include "ins_gps_viet/math_tools.hpp"
#include "ins_gps_viet/nav_convert.hpp"
#include "ins_gps_viet/variable_define.hpp"

namespace incsl
{

  class InsGps: public rclcpp::Node {
  public:
    InsGps(std::string node_name);
    void ShutdownHandler();

  private:
    std::string imu_topic_name_;
    std::string gps_topic_name_;
    std::string est_save_dir_;

    std::ofstream est_save;
    std::ofstream imu_save;
    std::ofstream gps_save;

    std::mutex mutex_;

    nav_msgs::msg::Path pose_path_;

    std::queue<sensor_msgs::msg::Imu> queue_imu_buff;
    std::queue<sensor_msgs::msg::NavSatFix> queue_gps_buff;

    std::vector<sensor_msgs::msg::Imu> imu_buff;
    std::vector<sensor_msgs::msg::NavSatFix> gps_buff;
    std::vector<std::string> topics;

    bool filter_init = false;

    int ca_wind_;

    int ros2_pub_rate_;

    double velocity_rw_;
    double angular_rw_;
    double accel_bias_rw_;
    double gyro_bias_rw_;
    double P_cov_p_init_;
    double P_cov_v_init_;
    double P_cov_euler_init_;
    double P_cov_ba_init_;
    double P_cov_bg_init_;
    double gps_noise_;

    double imu_current_time;
    double imu_prev_time;
    double gps_current_time;
    double gps_prev_time;

    double dt_imu;
    double dt_gps;

    Vec3d fb_raw, wb_raw, fb_init, wb_init;
    Vec3d gVec;

    Vec4d quaternion;
    Vec3d position, velocity, accel_bias, gyro_bias;

    Mat12d Q;
    Mat3d R_gps;
    MatXd H_gps;
    
    CovarianceMatrix covariance_matrix;

    int ca_count = 1;

    State state;

    double latitude, longitude, altitude;

    Vec2d ll_0;
    double altitude_0;

    rclcpp::TimerBase::SharedPtr callback_timer_process_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::CallbackGroup::SharedPtr pub_callback_group_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pose_path_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gps_NED_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr init_helper_publisher_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_pose_;
    // rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr subscription_gps_;

    void LoadParameters();
    void MsgPublish();
    // void px4ImuCallback(const px4_msgs::msg::SensorCombined &px4_imu);
    void VectorNavImuCallback(const sensor_msgs::msg::Imu &imu);
    void px4GPSCallback(const px4_msgs::msg::SensorGps &px4_gps);
    Vec2d LLH2NED(const double &latitude, const double &longitude, const Vec2d &ll_0);
  };
}

#endif
