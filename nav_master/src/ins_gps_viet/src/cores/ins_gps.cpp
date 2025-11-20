#include "ins_gps_viet/ins_gps.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

namespace incsl
{

InsGps::InsGps(std::string node_name) : rclcpp::Node(node_name)
{
  RCLCPP_INFO(this->get_logger(), "Create a ROS2 Node");

  this->declare_parameter("imu_topic", "");
  this->declare_parameter("gps_topic", "");
  this->declare_parameter("est_save_dir", "");
  this->declare_parameter("ros2_pub_rate", 1);
  this->declare_parameter("velocity_rw", 0.0);
  this->declare_parameter("angular_rw", 0.0);
  this->declare_parameter("accel_bias_rw", 0.0);
  this->declare_parameter("gyro_bias_rw", 0.0);
  this->declare_parameter("P_init_position", 0.0);
  this->declare_parameter("P_init_velocity", 0.0);
  this->declare_parameter("P_init_attitude", 0.0);
  this->declare_parameter("P_init_accel_bias", 0.0);
  this->declare_parameter("P_init_gyro_bias", 0.0);
  this->declare_parameter("gps_noise", 0.0);
  this->declare_parameter("dt_imu", 0.0);
  this->declare_parameter("coarse_alignment_window_size", 1000);

  LoadParameters();

  pub_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  tf_broadcaster_pose_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  const int timer_period_ = 1000 / ros2_pub_rate_;

  timer_ = this->create_wall_timer(std::chrono::milliseconds(timer_period_), std::bind(&InsGps::MsgPublish, this), pub_callback_group_);

  pose_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("/pose_path", 10);
  pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/pose_gps", 10);
  gps_publisher_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/gps_raw", 10);
  gps_NED_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/gps_raw_ned", 10);

  init_helper_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/init_helper", 10);


  rclcpp::QoS custom_qos(10);
  custom_qos.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  custom_qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

  // subscription_ = this->create_subscription<px4_msgs::msg::SensorCombined>(imu_topic_name_, custom_qos, std::bind(&InsGps::px4ImuCallback, this, _1));
  subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic_name_, 10, std::bind(&InsGps::VectorNavImuCallback, this, _1));
  subscription_gps_ = this->create_subscription<px4_msgs::msg::SensorGps>(gps_topic_name_, custom_qos, std::bind(&InsGps::px4GPSCallback, this, _1));

  est_save.open(est_save_dir_);
} // InsGps

void InsGps::LoadParameters()
{
  // read from launch file
  RCLCPP_INFO(this->get_logger(), "Loading Parameters....");

  this->get_parameter("imu_topic", imu_topic_name_);
  this->get_parameter("gps_topic", gps_topic_name_);
  this->get_parameter("est_save_dir", est_save_dir_);
  this->get_parameter("ros2_pub_rate", ros2_pub_rate_);
  this->get_parameter("velocity_rw", velocity_rw_);
  this->get_parameter("angular_rw", angular_rw_);
  this->get_parameter("accel_bias_rw", accel_bias_rw_);
  this->get_parameter("gyro_bias_rw", gyro_bias_rw_);
  this->get_parameter("P_init_position", P_cov_p_init_);
  this->get_parameter("P_init_velocity", P_cov_v_init_);
  this->get_parameter("P_init_attitude_Z", P_cov_euler_init_);
  this->get_parameter("P_init_accel_bias", P_cov_ba_init_);
  this->get_parameter("P_init_gyro_bias", P_cov_bg_init_);
  this->get_parameter("gps_noise", gps_noise_);
  this->get_parameter("coarse_alignment_window_size", ca_wind_);

  // Print
  RCLCPP_INFO_ONCE(this->get_logger(), "IMU Topic : %s", imu_topic_name_.c_str());
  RCLCPP_INFO_ONCE(this->get_logger(), "GPS Topic : %s", gps_topic_name_.c_str());

  RCLCPP_INFO_ONCE(this->get_logger(), "Estimation will be saved in %s", est_save_dir_.c_str());

  RCLCPP_INFO_ONCE(this->get_logger(), "IMU velocity random walk: %f", velocity_rw_);
  RCLCPP_INFO_ONCE(this->get_logger(), "IMU angular random walk : %f", angular_rw_);
  RCLCPP_INFO_ONCE(this->get_logger(), "IMU accelerometer bias random walk : %f", accel_bias_rw_);
  RCLCPP_INFO_ONCE(this->get_logger(), "IMU gyroscope bias random walk : %e", gyro_bias_rw_);
  RCLCPP_INFO_ONCE(this->get_logger(), "P covariance initial position : %e", P_cov_p_init_);
  RCLCPP_INFO_ONCE(this->get_logger(), "P covariance initial velocity : %e", P_cov_v_init_);
  RCLCPP_INFO_ONCE(this->get_logger(), "P covariance initial attitude : %e", P_cov_euler_init_);
  RCLCPP_INFO_ONCE(this->get_logger(), "P covariance initial accel bias : %f", P_cov_ba_init_);
  RCLCPP_INFO_ONCE(this->get_logger(), "P covariance initial gyro bias : %e", P_cov_bg_init_);
  RCLCPP_INFO_ONCE(this->get_logger(), "R covariance gps noise : %e", gps_noise_);

  gVec << 0.0, 0.0, 9.81;

  Q = Mat12d::Zero();
  Q.block<3, 3>(0, 0) = velocity_rw_ * velocity_rw_ * Mat3d::Identity();
  Q.block<3, 3>(3, 3) = angular_rw_ * angular_rw_ * Mat3d::Identity();
  Q.block<3, 3>(6, 6) = accel_bias_rw_ * accel_bias_rw_ * Mat3d::Identity();
  Q.block<3, 3>(9, 9) = gyro_bias_rw_ * gyro_bias_rw_ * Mat3d::Identity();

  covariance_matrix.priori = Mat15d::Zero();

  covariance_matrix.posteriori                     = Mat15d::Zero();
  covariance_matrix.posteriori.block<3, 3>(0, 0)   = P_cov_p_init_ * P_cov_p_init_ * Mat3d::Identity();
  covariance_matrix.posteriori.block<3, 3>(3, 3)   = P_cov_v_init_ * P_cov_v_init_ * Mat3d::Identity();
  covariance_matrix.posteriori.block<3, 3>(6, 6)   = P_cov_euler_init_ * P_cov_euler_init_ * Mat3d::Identity();
  covariance_matrix.posteriori.block<3, 3>(9, 9)   = P_cov_ba_init_ * P_cov_ba_init_ * Mat3d::Identity();
  covariance_matrix.posteriori.block<3, 3>(12, 12) = P_cov_bg_init_ * P_cov_bg_init_ * Mat3d::Identity();

  R_gps = Mat3d::Zero();
  R_gps = gps_noise_ * gps_noise_ * Mat3d::Identity();

  H_gps = MatXd::Zero(3, 15);
  H_gps.block<3, 3>(0, 0) = Mat3d::Identity();

  RCLCPP_WARN_ONCE(this->get_logger(), "Waiting for GPS msg!");
  RCLCPP_WARN_ONCE(this->get_logger(), "Waiting for IMU msg!");
}

void InsGps::VectorNavImuCallback(const sensor_msgs::msg::Imu &imu)
{
  RCLCPP_INFO_ONCE(this->get_logger(), "IMU Data Received");

  imu_current_time = imu.header.stamp.sec + imu.header.stamp.nanosec * 1e-9;
  dt_imu = imu_current_time - imu_prev_time;
  imu_prev_time = imu_current_time;

  fb_raw << imu.linear_acceleration.x,
            imu.linear_acceleration.y,
            imu.linear_acceleration.z;

  wb_raw << imu.angular_velocity.x,
            imu.angular_velocity.y,
            imu.angular_velocity.z;

  if (ca_count <= ca_wind_ && !filter_init){
    fb_init += fb_raw;
    wb_init += wb_raw;
    ca_count += 1;
  } else if (!filter_init) {
    const Vec3d fb_init_mean = fb_init / ca_wind_; 
    const Vec3d wb_init_mean = wb_init / ca_wind_; 

    const double phi_0 = std::atan2(-fb_init_mean(1), -fb_init_mean(2));
    const double theta_0 = std::atan2(fb_init_mean(0), std::sqrt(fb_init_mean(1) * fb_init_mean(1) + fb_init_mean(2) * fb_init_mean(2)));
    const double psi_0 = 0.0;

    Vec3d euler_0(phi_0, theta_0, psi_0);
    Mat3d dcm_0 = euler2dcm(euler_0);

    gyro_bias = wb_init_mean;
    accel_bias = fb_init_mean + dcm_0.transpose() * gVec;

    Vec4d quaternion_0 = euler2quat(euler_0);
    quaternion = quaternion_0;

    position << 0.0, 0.0, 0.0;
    velocity << 0.0, 0.0, 0.0;

    state.position = position;
    state.velocity = velocity;
    state.quaternion = quaternion;
    state.accel_bias = accel_bias;
    state.gyro_bias = gyro_bias;



    geometry_msgs::msg::PoseStamped init_value;

    init_value.pose.position.x = state.gyro_bias(0, 0);
    init_value.pose.position.y = state.gyro_bias(1, 0);
    init_value.pose.position.z = state.gyro_bias(2, 0);

    init_value.pose.orientation.w = state.quaternion(0, 0);
    init_value.pose.orientation.x = state.quaternion(1, 0);
    init_value.pose.orientation.y = state.quaternion(2, 0);
    init_value.pose.orientation.z = state.quaternion(3, 0);

    init_helper_publisher_->publish(init_value);

    filter_init = true;
    RCLCPP_INFO_ONCE(this->get_logger(), "Coarse alignment: using %d IMU samples", ca_count);
    RCLCPP_INFO_ONCE(this->get_logger(),
                     "Coarse alignment: initial Euler angle [roll, pitch, yaw] is [%.2f, %.2f, %.2f] [deg]",
                     euler_0(0, 0) * R2D, euler_0(1, 0) * R2D, euler_0(2, 0) * R2D);
    RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: initial position [X, Y, Z] is [%.2f, %.2f, %.2f] [m]",
                     position(0, 0), position(1, 0), position(2, 0));
    RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: initial velocity [X, Y, Z] is [%.2f, %.2f, %.2f] [m/s]",
                     velocity(0, 0), velocity(1, 0), velocity(2, 0));
    RCLCPP_INFO_ONCE(this->get_logger(),
                     "Initialization: initial accelerometer bias [X, Y, Z] is [%.2f, %.2f, %.2f] (m/s^2)",
                     accel_bias(0, 0), accel_bias(1, 0), accel_bias(2, 0));
    RCLCPP_INFO_ONCE( this->get_logger(), "Initialization: initial gyroscope bias [X, Y, Z] is [%.2f, %.2f, %.2f] [deg/s]",
      gyro_bias(0, 0) * R2D, gyro_bias(1, 0) * R2D, gyro_bias(2, 0) * R2D);
    RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: IMU dt is %f [sec]", dt_imu);
    RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: GPS dt is %f [sec]", dt_gps);
    RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: GPS altitude level %f", altitude_0);

  }

  if (filter_init) {
    Vec3d f_b = fb_raw - state.accel_bias;
    Vec3d w_b = wb_raw - state.gyro_bias;

    // Simpson Integration - fourth order runge kutta
    const Vec4d zero_omega(0.0, w_b(0, 0), w_b(1, 0), w_b(2, 0));

    Vec4d prevQuaternion = state.quaternion;

    const Vec4d k_1(0.5 * calculateLeftOmega(prevQuaternion) * zero_omega);
    const Vec4d k_2(0.5 * calculateLeftOmega(prevQuaternion + k_1 * dt_imu / 2) * zero_omega);
    const Vec4d k_3(0.5 * calculateLeftOmega(prevQuaternion + k_2 * dt_imu / 2) * zero_omega);
    const Vec4d k_4(0.5 * calculateLeftOmega(prevQuaternion + k_3 * dt_imu) * zero_omega);

    state.quaternion = prevQuaternion + (k_1 + 2 * k_2 + 2 * k_3 + k_4) * dt_imu / 6;
    state.quaternion = quatNormalize(state.quaternion);

    Vec4d quatConjugate(state.quaternion(0), -state.quaternion(1), -state.quaternion(2), -state.quaternion(3));

    Vec4d simpson_quaternion = quatMultiplication(prevQuaternion, quatConjugate);
    const Mat3d simpson_Rbn = quat2dcm(simpson_quaternion);
    Mat3d prev_Rbn = quat2dcm(prevQuaternion);

    const Vec3d a_ = (f_b + 4.0 * (f_b + 0.5 * (simpson_Rbn - Mat3d::Identity()) * f_b) +
      (f_b + (simpson_Rbn - Mat3d::Identity()) * f_b)) *
      dt_imu / 6.0;

    const Vec3d prevVelocity = state.velocity;
    state.velocity           = state.velocity + prev_Rbn * a_ + gVec * dt_imu;

    const Vec3d v_ = (f_b + 4.0 * (f_b + 0.25 * (simpson_Rbn - Mat3d::Identity()) * f_b) +
      (f_b + 0.5 * (simpson_Rbn - Mat3d::Identity()) * f_b)) *
      dt_imu / 12.0;

    const Vec3d foo = (4.0 * v_ + a_) * dt_imu / 6.0;
    const Vec3d p_  = prevVelocity * dt_imu + prev_Rbn * foo + 0.5 * gVec * dt_imu * dt_imu;
    state.position  = state.position + p_;

    Mat15d F = Mat15d::Zero();
    MatXd  G = MatXd::Zero(15, 12);
    Vec3d  fn;
    Mat3d  Rbn;

    Rbn = quat2dcm(state.quaternion);
    fn = Rbn * f_b;

    F.block<3, 3>(0, 3)  = Mat3d::Identity();
    F.block<3, 3>(3, 6)  = skewMatrix(fn);
    F.block<3, 3>(3, 9)  = -Rbn;
    F.block<3, 3>(6, 12) = Rbn;

    G.block<3, 3>(3, 0)  = Rbn;
    G.block<3, 3>(6, 3)  = -Rbn;
    G.block<3, 3>(9, 6)  = Mat3d::Identity();
    G.block<3, 3>(12, 9) = Mat3d::Identity();

    Mat12d Q_            = Q;
    Q_.block<6, 6>(0, 0) = Q.block<6, 6>(0, 0) * dt_imu;
    Q_.block<6, 6>(6, 6) = Q.block<6, 6>(6, 6) / dt_imu;

    Mat15d Phi                   = Mat15d::Identity() + F * dt_imu + 0.5 * dt_imu * dt_imu * F * F;
    covariance_matrix.priori     = Phi * covariance_matrix.posteriori * Phi.transpose() + G * Q_ * G.transpose();
    covariance_matrix.priori     = EnsurePSD(covariance_matrix.priori);
    covariance_matrix.posteriori = covariance_matrix.priori;
  }
}


// void InsGps::px4ImuCallback(const px4_msgs::msg::SensorCombined &px4_imu)
// {
//   RCLCPP_INFO_ONCE(this->get_logger(), "IMU Data Received");
//
//   imu_current_time = px4_imu.timestamp * 1e-6;
//   dt_imu = imu_current_time - imu_prev_time;
//   imu_prev_time = imu_current_time;
//
//   fb_raw << px4_imu.accelerometer_m_s2[0],
//     px4_imu.accelerometer_m_s2[1],
//     px4_imu.accelerometer_m_s2[2];
//
//   wb_raw << px4_imu.gyro_rad[0],
//     px4_imu.gyro_rad[1],
//     px4_imu.gyro_rad[2];
//
//   if (ca_count <= ca_wind_ && !filter_init){
//     fb_init += fb_raw;
//     wb_init += wb_raw;
//     ca_count += 1;
//   } else if (!filter_init) {
//     const Vec3d fb_init_mean = fb_init / ca_wind_; 
//     const Vec3d wb_init_mean = wb_init / ca_wind_; 
//
//     const double phi_0 = std::atan2(-fb_init_mean(1), -fb_init_mean(2));
//     const double theta_0 = std::atan2(fb_init_mean(0), std::sqrt(fb_init_mean(1) * fb_init_mean(1) + fb_init_mean(2) * fb_init_mean(2)));
//     const double psi_0 = 0.0;
//
//     Vec3d euler_0(phi_0, theta_0, psi_0);
//     Mat3d dcm_0 = euler2dcm(euler_0);
//
//     gyro_bias = wb_init_mean;
//     accel_bias = fb_init_mean + dcm_0.transpose() * gVec;
//
//     Vec4d quaternion_0 = euler2quat(euler_0);
//     quaternion = quaternion_0;
//
//     position << 0.0, 0.0, 0.0;
//     velocity << 0.0, 0.0, 0.0;
//
//     state.position = position;
//     state.velocity = velocity;
//     state.quaternion = quaternion;
//     state.accel_bias = accel_bias;
//     state.gyro_bias = gyro_bias;
//
//     filter_init = true;
//     RCLCPP_INFO_ONCE(this->get_logger(), "Coarse alignment: using %d IMU samples", ca_count);
//     RCLCPP_INFO_ONCE(this->get_logger(),
//                      "Coarse alignment: initial Euler angle [roll, pitch, yaw] is [%.2f, %.2f, %.2f] [deg]",
//                      euler_0(0, 0) * R2D, euler_0(1, 0) * R2D, euler_0(2, 0) * R2D);
//     RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: initial position [X, Y, Z] is [%.2f, %.2f, %.2f] [m]",
//                      position(0, 0), position(1, 0), position(2, 0));
//     RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: initial velocity [X, Y, Z] is [%.2f, %.2f, %.2f] [m/s]",
//                      velocity(0, 0), velocity(1, 0), velocity(2, 0));
//     RCLCPP_INFO_ONCE(this->get_logger(),
//                      "Initialization: initial accelerometer bias [X, Y, Z] is [%.2f, %.2f, %.2f] (m/s^2)",
//                      accel_bias(0, 0), accel_bias(1, 0), accel_bias(2, 0));
//     RCLCPP_INFO_ONCE( this->get_logger(), "Initialization: initial gyroscope bias [X, Y, Z] is [%.2f, %.2f, %.2f] [deg/s]",
//       gyro_bias(0, 0) * R2D, gyro_bias(1, 0) * R2D, gyro_bias(2, 0) * R2D);
//     RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: IMU dt is %f [sec]", dt_imu);
//     RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: GPS dt is %f [sec]", dt_gps);
//     RCLCPP_INFO_ONCE(this->get_logger(), "Initialization: GPS altitude start level %f", altitude_0);
//
//   }
//
//   if (filter_init) {
//     Vec3d f_b = fb_raw - state.accel_bias;
//     Vec3d w_b = wb_raw - state.gyro_bias;
//
//     // Simpson Integration - fourth order runge kutta
//     const Vec4d zero_omega(0.0, w_b(0, 0), w_b(1, 0), w_b(2, 0));
//
//     Vec4d prevQuaternion = state.quaternion;
//
//     const Vec4d k_1(0.5 * calculateLeftOmega(prevQuaternion) * zero_omega);
//     const Vec4d k_2(0.5 * calculateLeftOmega(prevQuaternion + k_1 * dt_imu / 2) * zero_omega);
//     const Vec4d k_3(0.5 * calculateLeftOmega(prevQuaternion + k_2 * dt_imu / 2) * zero_omega);
//     const Vec4d k_4(0.5 * calculateLeftOmega(prevQuaternion + k_3 * dt_imu) * zero_omega);
//
//     state.quaternion = prevQuaternion + (k_1 + 2 * k_2 + 2 * k_3 + k_4) * dt_imu / 6;
//     state.quaternion = quatNormalize(state.quaternion);
//
//     Vec4d quatConjugate(state.quaternion(0), -state.quaternion(1), -state.quaternion(2), -state.quaternion(3));
//
//     Vec4d simpson_quaternion = quatMultiplication(prevQuaternion, quatConjugate);
//     const Mat3d simpson_Rbn = quat2dcm(simpson_quaternion);
//     Mat3d prev_Rbn = quat2dcm(prevQuaternion);
//
//     const Vec3d a_ = (f_b + 4.0 * (f_b + 0.5 * (simpson_Rbn - Mat3d::Identity()) * f_b) +
//       (f_b + (simpson_Rbn - Mat3d::Identity()) * f_b)) *
//       dt_imu / 6.0;
//
//     const Vec3d prevVelocity = state.velocity;
//     state.velocity           = state.velocity + prev_Rbn * a_ + gVec * dt_imu;
//
//     const Vec3d v_ = (f_b + 4.0 * (f_b + 0.25 * (simpson_Rbn - Mat3d::Identity()) * f_b) +
//       (f_b + 0.5 * (simpson_Rbn - Mat3d::Identity()) * f_b)) *
//       dt_imu / 12.0;
//
//     const Vec3d foo = (4.0 * v_ + a_) * dt_imu / 6.0;
//     const Vec3d p_  = prevVelocity * dt_imu + prev_Rbn * foo + 0.5 * gVec * dt_imu * dt_imu;
//     state.position  = state.position + p_;
//
//     Mat15d F = Mat15d::Zero();
//     MatXd  G = MatXd::Zero(15, 12);
//     Vec3d  fn;
//     Mat3d  Rbn;
//
//     Rbn = quat2dcm(state.quaternion);
//     fn = Rbn * f_b;
//
//     F.block<3, 3>(0, 3)  = Mat3d::Identity();
//     F.block<3, 3>(3, 6)  = skewMatrix(fn);
//     F.block<3, 3>(3, 9)  = -Rbn;
//     F.block<3, 3>(6, 12) = Rbn;
//
//     G.block<3, 3>(3, 0)  = Rbn;
//     G.block<3, 3>(6, 3)  = -Rbn;
//     G.block<3, 3>(9, 6)  = Mat3d::Identity();
//     G.block<3, 3>(12, 9) = Mat3d::Identity();
//
//     Mat12d Q_            = Q;
//     Q_.block<6, 6>(0, 0) = Q.block<6, 6>(0, 0) * dt_imu;
//     Q_.block<6, 6>(6, 6) = Q.block<6, 6>(6, 6) / dt_imu;
//
//     Mat15d Phi                   = Mat15d::Identity() + F * dt_imu + 0.5 * dt_imu * dt_imu * F * F;
//     covariance_matrix.priori     = Phi * covariance_matrix.posteriori * Phi.transpose() + G * Q_ * G.transpose();
//     covariance_matrix.priori     = EnsurePSD(covariance_matrix.priori);
//     covariance_matrix.posteriori = covariance_matrix.priori;
//   }
// }

void InsGps::px4GPSCallback(const px4_msgs::msg::SensorGps &px4_gps)
{
  RCLCPP_INFO_ONCE(this->get_logger(), "GPS Data Received");

  gps_current_time = px4_gps.timestamp * 1e-6;
  dt_gps = gps_current_time - gps_prev_time;
  gps_prev_time = gps_current_time;

  latitude = px4_gps.latitude_deg;
  longitude = px4_gps.longitude_deg;
  altitude = -px4_gps.altitude_msl_m - altitude_0;

  sensor_msgs::msg::NavSatFix t_gps_msg;
  rclcpp::Time gps_time(px4_gps.timestamp / 1000);

  t_gps_msg.header.stamp = gps_time;

  t_gps_msg.latitude = px4_gps.latitude_deg;
  t_gps_msg.longitude = px4_gps.longitude_deg;
  t_gps_msg.altitude = px4_gps.altitude_msl_m;

  gps_publisher_->publish(t_gps_msg);

  if (filter_init) {
    Vec2d gps_ned_xy = LLH2NED(latitude, longitude, ll_0);
    const Vec3d gps_ned(gps_ned_xy(0), gps_ned_xy(1), altitude);

    geometry_msgs::msg::PoseStamped gps_NED_pub;

    gps_NED_pub.pose.position.x = gps_ned(0, 0);
    gps_NED_pub.pose.position.y = gps_ned(1, 0);
    gps_NED_pub.pose.position.z = gps_ned(2, 0);

    gps_NED_pub.header.stamp = gps_time;
    gps_NED_pub.header.frame_id = "world";
    gps_NED_publisher_->publish(gps_NED_pub);

    const Mat3d S = H_gps * covariance_matrix.priori * H_gps.transpose() + R_gps;

    const MatXd K = covariance_matrix.priori * H_gps.transpose() * S.inverse();

    Vec15d error_state_ = Vec15d::Zero(15, 1);

    error_state_ = K * (state.position - gps_ned);

    covariance_matrix.posteriori = (Mat15d::Identity() - K * H_gps) * covariance_matrix.priori *
      (Mat15d::Identity() - K * H_gps).transpose() + K * R_gps * K.transpose();

    covariance_matrix.posteriori = EnsurePSD(covariance_matrix.posteriori);

    Vec3d error_state_position     = error_state_.segment(0, 3);
    Vec3d error_state_velocity     = error_state_.segment(3, 3);
    Vec3d error_state_misalignment = error_state_.segment(6, 3);
    Vec3d error_state_accel_bias   = error_state_.segment(9, 3);
    Vec3d error_state_gyro_bias    = error_state_.segment(12, 3);

    state.position   -= error_state_position;
    state.velocity   -= error_state_velocity;
    state.accel_bias -= error_state_accel_bias;
    state.gyro_bias  -= error_state_gyro_bias;

    Vec4d error_quaternion;
    error_quaternion << 1.0,
      0.5 * error_state_misalignment(0, 0),
      0.5 * error_state_misalignment(1, 0),
      0.5 * error_state_misalignment(2, 0);

    state.quaternion = quatMultiplication(error_quaternion, state.quaternion);

  } else {
    altitude_0 = -px4_gps.altitude_msl_m;
    ll_0 << latitude, longitude; 
    RCLCPP_INFO_ONCE(this->get_logger(), "Reject GPS data due to initialization process");
  }
}

void InsGps::MsgPublish() {
  if (filter_init) {

    rclcpp::Time stamp_now_;

    stamp_now_ = this->get_clock()->now();

    geometry_msgs::msg::TransformStamped pose_transform_;
    pose_transform_.header.stamp = stamp_now_;
    pose_transform_.header.frame_id = "world";
    pose_transform_.child_frame_id = "incsl";

    pose_transform_.transform.translation.x = state.position(0, 0);
    pose_transform_.transform.translation.y = state.position(1, 0);
    pose_transform_.transform.translation.z = state.position(2, 0);

    pose_transform_.transform.rotation.w = state.quaternion(0, 0);
    pose_transform_.transform.rotation.x = state.quaternion(1, 0);
    pose_transform_.transform.rotation.y = state.quaternion(2, 0);
    pose_transform_.transform.rotation.z = state.quaternion(3, 0);

    tf_broadcaster_pose_->sendTransform(pose_transform_);

    geometry_msgs::msg::PoseStamped pose_;

    pose_.pose.position.x = state.position(0, 0);
    pose_.pose.position.y = state.position(1, 0);
    pose_.pose.position.z = state.position(2, 0);

    pose_.pose.orientation.w = state.quaternion(0, 0);
    pose_.pose.orientation.x = state.quaternion(1, 0);
    pose_.pose.orientation.y = state.quaternion(2, 0);
    pose_.pose.orientation.z = state.quaternion(3, 0);

    pose_.header.stamp = stamp_now_;
    pose_.header.frame_id = "world";
    pose_publisher_->publish(pose_);

    pose_path_.header.stamp = stamp_now_;
    pose_path_.header.frame_id = "world";
    pose_path_.poses.push_back(pose_);

    pose_path_publisher_->publish(pose_path_);
  } // if
} // void MsgPublish

void InsGps::ShutdownHandler()
{
  est_save.close();

  RCLCPP_INFO_ONCE(this->get_logger(), "Final Position [X, Y, Z] is [%.2f, %.2f, %.2f] (m)", state.position(0, 0),
                   state.position(1, 0), state.position(2, 0));
  RCLCPP_INFO_ONCE(this->get_logger(), "Final Velocity [X, Y, Z] is [%.2f, %.2f, %.2f] (m/s)", state.velocity(0, 0),
                   state.velocity(1, 0), state.velocity(2, 0));
  const Vec3d foo_euler = quat2euler(state.quaternion);
  RCLCPP_INFO_ONCE(this->get_logger(), "Final Euler [X, Y, Z] is [%.2f, %.2f, %.2f] (deg)", foo_euler(0, 0) * R2D,
                   foo_euler(1, 0) * R2D, foo_euler(2, 0) * R2D);
  RCLCPP_INFO_ONCE(this->get_logger(), "Final distance error w.r.t the origin is %.2f (m)",
                   std::sqrt(state.position(0, 0) * state.position(0, 0) +
                             state.position(1, 0) * state.position(1, 0) +
                             state.position(2, 0) * state.position(2, 0)));
  RCLCPP_INFO_ONCE(this->get_logger(), "Final Accel Bias [X, Y, Z] is [%.2f, %.2f, %.2f] (m/s^2)",
                   state.accel_bias(0, 0), state.accel_bias(1, 0), state.accel_bias(2, 0));                          
  RCLCPP_INFO_ONCE(this->get_logger(), "Final Gyro Bias [X, Y, Z] is [%.2f, %.2f, %.2f] (deg/s)",
                   state.gyro_bias(0, 0) * R2D, state.gyro_bias(1, 0) * R2D, state.gyro_bias(2, 0) * R2D);

  rclcpp::shutdown();
}

Vec2d InsGps::LLH2NED(const double &latitude, const double &longitude, const Vec2d &ll_0) {
  const double sin_lat = std::sin(ll_0(0) * D2R);
  const double sin_long = std::sin(ll_0(1) * D2R);
  const double cos_lat = std::cos(ll_0(0) * D2R);
  const double cos_long = std::cos(ll_0(1) * D2R);

  Mat3d trans_mat;
  trans_mat << -sin_lat * cos_long, -sin_long, -cos_lat * cos_long,
    -sin_lat * sin_long, cos_long, -cos_lat * sin_long,
    cos_lat, 0.0, -sin_lat;

  const double re = 6367444.65712259;

  const double sin_lat_ = std::sin(latitude * D2R);
  const double sin_long_ = std::sin(longitude * D2R);
  const double cos_lat_ = std::cos(latitude * D2R);
  const double cos_long_ = std::cos(longitude * D2R);

  const Vec3d foo_(cos_lat_ * cos_long_, cos_lat_* sin_long_, sin_lat_); 
  const Vec3d ecef = re * foo_;

  const Vec3d ned = trans_mat.transpose() * ecef;

  Vec2d foo;
  foo << ned(0), ned(1);
  return foo;
}
}
