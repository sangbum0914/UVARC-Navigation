/**
 * @file msckf.cpp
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

#include "msckf.h"
#include <fstream>
#include <iostream>

nav_msgs::msg::Path path;

// static member variables
std::map<int, double> MSCKF::chi_squared_test_table_;

// from smsckf - Sun et al.
using namespace msckf_vio;

MSCKF::MSCKF(const rclcpp::NodeOptions & options) 
    : Node("estimator_node", options)
{
  DXI_ = 15; // dim of IMU-state
  DXA_ = 1;  // dim of calibration state
  DXS_ = 6;  // dim of SLW-state
  
  LoadParameters();
}

void MSCKF::LoadParameters(){
  // MSCKF params
  MIN_SLW_ = this->declare_parameter<int>("MinSLW", 3);
  MAX_SLW_ = this->declare_parameter<int>("MaxSLW", 10);

  // P0
  double p_att, p_pos, p_vel, p_ba, p_bg;
  p_att = this->declare_parameter<double>("P0/attitude", 1e-8);
  p_pos = this->declare_parameter<double>("P0/position", 1e-10);
  p_vel = this->declare_parameter<double>("P0/velocity", 1e-5);
  p_ba = this->declare_parameter<double>("P0/ba", 2e-1);
  p_bg = this->declare_parameter<double>("P0/bg", 1e-2);

  // Q - process noise
  double q_att, q_vel, q_ba, q_bg;
  q_att = this->declare_parameter<double>("Q/attitude", 1e-3);
  q_vel = this->declare_parameter<double>("Q/velocity", 2e-3);
  q_ba = this->declare_parameter<double>("Q/ba", 2e-4);
  q_bg = this->declare_parameter<double>("Q/bg", 7e-6);
  NUM_INIT_SAMPLES_ = this->declare_parameter<int>("num_init_samples", 500);

  // R - meas. noise
  double R;
  double R_zupt;
  R = this->declare_parameter<double>("R_std", 8.0);
  R_zupt = this->declare_parameter<double>("R_zupt", 0.01);

  // normalize R by focal length
  // load focal length from yaml file
  std::vector<double> cam0_intrinsics;

  // ------------------------------------------------- calibration param -------------------------------------------------------------------
  // 22 evarc exp
  // cam0_intrinsics.push_back(530.4403956737283);
  // cam0_intrinsics.push_back(530.3287832730098);
  // cam0_intrinsics.push_back(462.66218617966206);
  // cam0_intrinsics.push_back(306.84784986700754);

  // // 24 evarc exp
  // cam0_intrinsics.push_back(400.46870296680584);
  // cam0_intrinsics.push_back(399.8280438194989);
  // cam0_intrinsics.push_back(318.23823800536445);
  // cam0_intrinsics.push_back(207.79499381185335);

  // sejong module ( OAK )
  cam0_intrinsics.push_back(290.49076700976525);
  cam0_intrinsics.push_back(289.9287872852799);
  cam0_intrinsics.push_back(320.77901233205034);
  cam0_intrinsics.push_back(197.07804158286876);
  
  // this->get_parameter("cam0/intrinsics", cam0_intrinsics);

  R /= 0.5*(cam0_intrinsics[0] + cam0_intrinsics[1]);
  // Load cam-imu time-offset
  td_ = this->declare_parameter<double>("cam0/timeshift_cam_imu", 0.0);
  
  // Chi-squared test confidence
  double chi;
  chi = this->declare_parameter<double>("chi", 0.95);

  // Feature triangulation parameters
  MAX_DIST_ = this->declare_parameter<double>("MaxDist", 40.0);
  MIN_DIST_ = this->declare_parameter<double>("MinDist", 1.0);
  COST_PROP_ = this->declare_parameter<double>("CostProp", 5.0);

  // Sensor option
  use_vision_ = this->declare_parameter<bool>("use_vision", true);
  use_gps_ = this->declare_parameter<bool>("use_gps", false);

  // R^{vehicle}_{IMU}
  double roll_iv, pitch_iv, yaw_iv;
  roll_iv = this->declare_parameter<double>("roll_imu_vehicle", 0.0);
  pitch_iv = this->declare_parameter<double>("pitch_imu_vehicle", 0.0);
  yaw_iv = this->declare_parameter<double>("yaw_imu_vehicle", 0.0);
  V3d euler_iv(D2R*roll_iv, D2R*pitch_iv, D2R*yaw_iv);
  Rvi_ = nesl::euler2dcm(euler_iv);

  // ------------------------------------------------- calibration param -------------------------------------------------------------------
  td_ = 0.006301879788184744;

  // Print
  RCLCPP_INFO(this->get_logger(), "MSCKF parameters.MinSLW: %d", MIN_SLW_);
  RCLCPP_INFO(this->get_logger(), "MSCKF parameters.MaxSLW: %d", MAX_SLW_);
  RCLCPP_INFO(this->get_logger(), "Meas. parameters.R (std_dev): %f [pixel/f]", R);
  RCLCPP_INFO(this->get_logger(), "Chi-squared test confidence: %f", chi);

  RCLCPP_INFO(this->get_logger(), "IMU parameters.P0.attitude (std_dev): %f", p_att);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.P0.position (std_dev): %f", p_pos);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.P0.velocity (std_dev): %f", p_vel);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.P0.ba (std_dev): %f", p_ba);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.P0.bg (std_dev): %f", p_bg);

  RCLCPP_INFO(this->get_logger(), "IMU parameters.Q.attitude (std_dev): %f", q_att);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.Q.velocity (std_dev): %f", q_vel);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.Q.ba (std_dev): %f", q_ba);
  RCLCPP_INFO(this->get_logger(), "IMU parameters.Q.bg(std_dev): %f", q_bg);

  RCLCPP_INFO(this->get_logger(), "Triangulation parameters.MaxDist: %f", MAX_DIST_);
  RCLCPP_INFO(this->get_logger(), "Triangulation parameters.MinDist: %f", MIN_DIST_);
  RCLCPP_INFO(this->get_logger(), "Triangulation parameters.Cost_Prop: %f", COST_PROP_);

  RCLCPP_INFO(this->get_logger(), "Predefined CAM-IMU time-offset: %f", td_);

  cov_X_ = Eigen::MatrixXd::Zero(DXI_ + DXA_, DXI_ + DXA_);
  cov_X_.block<3,3>(0,0) = pow(p_att,2)*M3d::Identity();
  if (use_gps_) {
    cov_X_(2,2) = 0.0873*0.0873;  // 5 [deg]
  }
  cov_X_.block<3,3>(3,3) = pow(p_pos,2)*M3d::Identity();
  cov_X_.block<3,3>(6,6) = pow(p_vel,2)*M3d::Identity();
  cov_X_.block<3,3>(9,9) = pow(p_ba,2)*M3d::Identity();
  cov_X_.block<3,3>(12,12) = pow(p_bg,2)*M3d::Identity();
  cov_X_(15, 15) = pow(0.01, 2);  // 10 ms

  Q_ = M12d::Zero();
  Q_.block<3,3>(0,0) = pow(q_vel,2)*M3d::Identity();
  Q_.block<3,3>(3,3) = pow(q_att,2)*M3d::Identity();
  Q_.block<3,3>(6,6) = pow(q_ba,2)*M3d::Identity();
  Q_.block<3,3>(9,9) = pow(q_bg,2)*M3d::Identity();

  R_pix_ = pow(R,2);
  R_zupt_ = pow(R_zupt,2);


  // ------------------------------------------------- calibration param -------------------------------------------------------------------

  M4d Tcb = M4d::Zero();

  // Tcb.block<3,3>(0,0) = T_cam_imu.linear() * Rvi_.transpose();;
  // Tcb.block<3,1>(0,3) = T_cam_imu.translation();
  // Tcb(3,3) = 1.0;

  // 22 uvarc exp
  // Tcb << 0.0038292368707644187, 0.999992628518473, 0.00028258398046981936, 0.008830446726013356,
  //       -0.016446358759522772, -0.00021957036923825335, 0.999864725386594, 0.006345481841628312,
  //        0.9998574169493086, -0.0038333663497495674, 0.016445396738539397, -0.16069451703424842,
  //        0.0, 0.0, 0.0, 1.0;

  // // 24 uvarc exp 
  // Tcb << -0.0019518106951043057, 0.9998955954877388, 0.0143174215287043, -0.01626556841177563,
  //       -0.006100714724256773, -0.01432908860071555, 0.9998787218956736, 0.030600265811494255,
  //        0.9999794856470123, 0.0018642274788697177, 0.00612804545049353, -0.1653594195420214,
  //        0.0, 0.0, 0.0, 1.0;

  // 24 uvarc exp 
  // Tcb << -0.008704980513089655, 0.9998687055229083, 0.013667297838650283, -0.08425280270558991,
  //         -0.015352767761003916, -0.0137998428030629, 0.9997869057257588, 0.0330705561112504,
  //         0.9998442457884844, 0.008493294681947705, 0.015470879390073244, -0.1638973017996373,
  //         0.0, 0.0, 0.0, 1.0;

  // // For depthai_in_imu
  //   Tcb << 0.0003942697045864945, 0.999996862390818, -0.0024738148516038182, 0.08614172040038978,
  //         0.999939405707807, -0.00042145991891091313, -0.011000331097514117, 0.01822018985249722,
  //         -0.011001339196581016, -0.002469327855251698, -0.9999364344576237, -0.01068063245434167,
  //         0.0, 0.0, 0.0, 1.0;

  // Sejong sensor mudule ( OAK - VN100T )
    Tcb << 0.03910741357833625, 0.9992268721524442, -0.004033382160920196, -0.048954752692757855,
          -0.006775784608143376, 0.004301561322138159, 0.9999677921378949, -0.057627911407298164,
           0.9992120390318349, -0.0390788246833878, 0.006938768998031197, -0.03685976474106083,
           0.0, 0.0, 0.0, 1.0;

  Tbc_ = Tcb.inverse();

  // 22 uvarc exp
  M4d T_rl = M4d::Zero();
  // T_rl << 0.9999074240958722, 0.012633875544322444, -0.005052566346959648, -0.19308315093246461,
  //         -0.01257687084081046, 0.999858636304126, 0.011159288862172033, 0.002517342466782484,
  //         0.005192837164155013, -0.011094710306555846, 0.9999249681078087, 0.0008353447089511838,
  //         0.0, 0.0, 0.0, 1.0;

  // // 24 uvarc exp
  // T_rl << 0.9999880810992754, 0.0012814618856797249, -0.004711211608711353, -0.07505734895677146,
  //         -0.0013720936761144728, 0.9998130887083738, -0.019284838769428735, -1.038026001832221e-05,
  //         0.004685618244209949, 0.019291073139005126, 0.9998029303211771, 0.0004797088711696288,
  //         0.0, 0.0, 0.0, 1.0;

  // // Sejong sensor mudule ( OAK - VN100T )
  T_rl << 0.9998171704822648, -0.013716106922718395, 0.013322688156833946, -0.07423737937813285,
          0.013589697576890469, 0.9998622123474672, 0.0095329134790383, -0.00028384630217755813,
          -0.01345160691547089, -0.009350119278101714, 0.9998658057663932, -0.0003688771450589011,
          0.0, 0.0, 0.0, 1.0;

  Trl_ = T_rl;
  Tlr_ = T_rl.inverse();

  // Initialize chi squared test table with
  // given confidence <from SMSCKF, Sun et al.>
  for (int i=1; i<100; i++){
    boost::math::chi_squared chi_squared_dist(i);
    double temp_chi = 1.0 - chi;
    chi_squared_test_table_[i] =
        boost::math::quantile(chi_squared_dist, chi);
  }

  RCLCPP_INFO(this->get_logger(), "MSCKF load complete");

}

void MSCKF::InitializeState(
  std::vector<sensor_msgs::msg::Imu::SharedPtr> &imu_buf,
  std::vector<sensor_msgs::msg::NavSatFix::SharedPtr> &gps_buf,
  std::vector<sensor_msgs::msg::MagneticField::SharedPtr> &mag_buf) {

  // Coarse alignment with IMU window
  V3d f_mean = V3d::Zero();
  V3d w_mean = V3d::Zero();
  for (unsigned int i = 0; i < imu_buf.size(); i++) {
    V3d f_i(imu_buf[i]->linear_acceleration.x,
      imu_buf[i]->linear_acceleration.y,
      imu_buf[i]->linear_acceleration.z);
    V3d w_i(imu_buf[i]->angular_velocity.x,
      imu_buf[i]->angular_velocity.y,
      imu_buf[i]->angular_velocity.z);
    f_mean += f_i;
    w_mean += w_i;
    // std::cout << f_i << ", ";
  }
  // std::cout << std::endl;
  f_mean /= imu_buf.size();
  w_mean /= imu_buf.size();

  double roll0 = std::atan2(-f_mean(1), -f_mean(2));
  double pitch0 = std::atan(f_mean(0) /
    std::sqrt(f_mean(1)*f_mean(1) + f_mean(2)*f_mean(2)));

  // Heading initialization
  // TODO: heading coordinate frame should be checked !
  V3d mag_mean = V3d::Zero();
  for (unsigned int i = 0; i < mag_buf.size(); i++) {
    V3d mag_i(mag_buf[i]->magnetic_field.x,
      mag_buf[i]->magnetic_field.y,
      mag_buf[i]->magnetic_field.z);
    mag_mean += mag_i;
  }
  mag_mean /= mag_buf.size();
  double heading0 = 0;
  if (!mag_buf.empty() && use_gps_) {
    // Magnetic North to Geodetic North
    // @ SNU, 2021. 10. 01
    heading0 = -atan2(mag_mean(1), mag_mean(0)) + D2R*13.7;
  }

  Pose init_pose;
  V3d euler0(roll0, pitch0, heading0);
  init_pose.p << 0.0, 0.0, 0.0;
  init_pose.q = nesl::euler2quat(euler0);
  init_pose.R = nesl::quat2dcm(init_pose.q);
  Xi_.T = init_pose;
  Xi_.v << 0.0, 0.0, 0.0;
  Xi_.ba << 0.0, 0.0, 0.0;
  Xi_.bg = w_mean;  // when stationary at begining
  Xi_.time_stamp = 0.0;
  grv_ << 0.0, 0.0, 9.81;  // referenced at ned frame

  // Initialize the first ecef position
  V3d dllh_mean = V3d::Zero();
  for (unsigned int i = 0; i < gps_buf.size(); i++) {
    V3d llh_i(gps_buf[i]->latitude,
      gps_buf[i]->longitude, gps_buf[i]->altitude);
    dllh_mean += llh_i;
  }
  dllh_mean /= gps_buf.size();
  V3d llh_mean(D2R*dllh_mean(0), D2R*dllh_mean(1), dllh_mean(2));
  if (!gps_buf.empty() && use_gps_) {
    ecef0_ = NAV::llh2xyz(llh_mean);
  }
  else {
    ecef0_ = V3d::Zero();
  }

  // Print the results
  std::cout << "Mean fm: " << f_mean(0) << ", " << f_mean(1) << ", " 
    << f_mean(2) << std::endl;

  std::cout << "Initial Llh [deg, deg, m]: " << dllh_mean(0) << ", "
    << dllh_mean(1) << ", " << dllh_mean(2) << " with "
    << gps_buf.size() << std::endl;

  std::cout << "Initial roll, pith, heading [deg]: " << R2D*roll0 << ", " 
    << R2D*pitch0 << ", " << R2D*heading0 << std::endl;

  std::cout << "Initial gyro bias [rad/s]: " << w_mean(0) << ", "
    << w_mean(1) << ", " << w_mean(2) << std::endl;

  // RCLCPP_INFO(this->get_logger(), "State initialization completed !");
}

void MSCKF::propagate(const std::shared_ptr<sensor_msgs::msg::Imu> &imu_msg,
                      double dt, double now_imu_t){
  // Nominal propagation - Euler integration
  // retrieve IMU measurements
  double ax = imu_msg->linear_acceleration.x;
  double ay = imu_msg->linear_acceleration.y;
  double az = imu_msg->linear_acceleration.z;
  V3d fib_b;
  fib_b << ax, ay, az;
  fib_b -=  Xi_.ba;

  double wx = imu_msg->angular_velocity.x;
  double wy = imu_msg->angular_velocity.y;
  double wz = imu_msg->angular_velocity.z;
  V3d wib_b;
  wib_b << wx, wy, wz;
  wib_b -= Xi_.bg;

  // IMU-state propagation
  if (dt > 0){
      NavState Xi_new =
          propagateIMU_Euler(fib_b, wib_b, dt);
      Eigen::MatrixXd cov_new =
          propagateCovX(fib_b, dt, now_imu_t);
      Xi_ = Xi_new;
      cov_X_ = cov_new;
  }

}

Eigen::MatrixXd MSCKF::propagateCovX(V3d fib_b, double dt, double now_imu_t){
  M15d F = M15d::Zero();
  F.block<3,3>(0,12) = -Xi_.T.R;
  V3d Rfx;
  Rfx = Xi_.T.R*fib_b;
  F.block<3,3>(6,0) = -nesl::Vec2SkewMat(Rfx);
  F.block<3,3>(6,9) = -Xi_.T.R;
  F.block<3,3>(3,6) = M3d::Identity();

  Eigen::Matrix<double, 15, 12> G =
      Eigen::Matrix<double, 15, 12>::Zero();
  G.block<3,3>(0,3) = -Xi_.T.R;
  G.block<3,3>(6,0) = -Xi_.T.R;
  G.block<3,3>(9,6) = M3d::Identity();
  G.block<3,3>(12,9) = M3d::Identity();
  

  // For fault detection research team
  // // F matrix txt file write 
  //   std::string filename = "F_matrix.txt";  // 세미콜론 추가
  //   std::ofstream file(filename, std::ios::app);  // append 모드로 파일 열기
  //   if (!file.is_open()) {
  //       std::cerr << "Failed to open file: " << filename << std::endl;
  //   }
  // 
  // file << std::fixed << std::setprecision(10);
  // file << "time : " << now_imu_t << std::endl;
  // for (int i = 0; i < F.rows(); ++i) {
  //   for (int j = 0; j < F.cols(); ++j) {
  //       file << F(i, j);
  //       if (j < F.cols() - 1) {
  //           file << " ";  // 열 사이에 공백 추가
  //       }
  //   }
  //   file << std::endl;  // 각 행의 끝에 줄 바꿈 추가
  // }
  // file.close();

  M15d Phi;
  Phi = M15d::Identity() + F*dt + 0.5*F*F*pow(dt,2);

  M15d cov_Xi_pred;
  M15d cov_Xi = cov_X_.block<15,15>(0,0);

  cov_Xi_pred = Phi*cov_Xi*Phi.transpose()
      + (Phi*G*Q_*G.transpose()*Phi.transpose()
         + G*Q_*G.transpose())*dt*0.5;

  Eigen::MatrixXd cov_pred = cov_X_;
  cov_pred.block<15, 15>(0, 0) = cov_Xi_pred;
  cov_pred(15, 15) += 1e-8;  // t_d random walk
  if (cov_X_.rows() == DXI_ + DXA_){
    return cov_pred;
  }
  else{
    // cov mtx propagation with SLW
    Eigen::MatrixXd cov_IS;
    Eigen::MatrixXd cov_diag;
    Eigen::MatrixXd cov_SLW;

    int Nslw = Xs_.size();
    cov_SLW = cov_X_.bottomRightCorner(6*Nslw+DXA_, 6*Nslw+DXA_);
    cov_IS = cov_X_.topRightCorner(DXI_, 6*Nslw+DXA_);
    cov_diag = Phi*cov_IS;

    // Initialize size of cov_new
    Eigen::MatrixXd cov_new(DXI_ + DXA_ + 6*Nslw, 
      DXI_ + DXA_ + 6*Nslw);
    cov_new << cov_Xi_pred, cov_diag,
        cov_diag.transpose(), cov_SLW;
    return cov_new;
  }
}

NavState MSCKF::propagateIMU_Euler
  (V3d fib_b, V3d wib_b, double dt){
  // Attitude update
  V3d theta = wib_b*dt;
  V4d del_quat = nesl::rvec2quat(theta);
  V4d q_gb = nesl::quatMultiply(Xi_.T.q, del_quat);

  // Acceleration transform
  M3d Cgb1 = nesl::quat2dcm(Xi_.T.q);
  M3d Cgb2 = nesl::quat2dcm(q_gb);
  M3d C12 = Cgb1.transpose()*Cgb2;

  V3d s = 0.5*(fib_b + C12*fib_b)*dt;
  V3d y = 0.5*s*dt;
  V3d g = grv_;

  // State update
  V3d p = Xi_.T.p + Xi_.v*dt + 0.5*g*pow(dt,2) + Cgb1*y;
  V3d v = Xi_.v + Cgb1*s + g*dt;
  V4d q = q_gb;
  V3d ba = Xi_.ba;
  V3d bg = Xi_.bg;

  Pose pos;
  pos.p = p;
  pos.q = q;
  pos.R = nesl::quat2dcm(q);
  pos.v = v;
  NavState state_updated;
  state_updated.T = pos;
  state_updated.v = v;
  state_updated.ba = ba;
  state_updated.bg = bg;

  return state_updated;
}

void MSCKF::correct_position(
  const sensor_msgs::msg::NavSatFix::SharedPtr& gps_msg,
  const int& frame_id) {

  // Obtain measurements
  V3d llh_i(D2R*gps_msg->latitude, D2R*gps_msg->longitude,
    gps_msg->altitude);

  // Transform geodetic to local coordinate
  V3d ecef_i = NAV::llh2xyz(llh_i);
  V3d ned_i = NAV::xyz2ned(ecef_i, ecef0_);
  double std_p = 2;  // [m]
  double std_h = 8;  // [m]

  // filter update implementation
  int Nstate = cov_X_.cols();
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3,Nstate);
  H.block<3,3>(0,3) = M3d::Identity();
  M3d R = M3d::Identity();
  R(0,0) = std_p*std_p;
  R(1,1) = std_p*std_p;
  R(2,2) = std_h*std_h;
  Eigen::MatrixXd S = H*cov_X_*H.transpose()+R;
  Eigen::MatrixXd K_t = S.ldlt().solve(H*cov_X_);
  Eigen::MatrixXd K = K_t.transpose();
  Eigen::MatrixXd I_KH =
      Eigen::MatrixXd::Identity(K.rows(),H.cols()) - K*H;
  Eigen::MatrixXd cov_new = I_KH*cov_X_*I_KH.transpose() +
      K*R*K.transpose();
  V3d r = ned_i - Xi_.T.p;
  Eigen::VectorXd delx_hat = K*r;

  // filter update
  cov_X_ = cov_new;

  // IMU/SLW-state update
  UpdateIMUstate(delx_hat.segment<15>(0));
  td_ += delx_hat(15);
  UpdateSLWstate(
    delx_hat.segment(DXI_+DXA_, DXS_*Xs_.size()), frame_id);
  // RCLCPP_INFO(this->get_logger(), "GPS position update with NED position meas [%.2f  %.2f  %.2f]",
  //           gps_msg->latitude, gps_msg->longitude, gps_msg->altitude);
}

void MSCKF::AugmentSLW(int frame_id, const std::shared_ptr<sensor_msgs::msg::Imu> &imu_msg){
  int Nslw = Xs_.size();
  int Nmsckf = DXI_ + DXA_ + DXS_*Nslw;

  // Extract IMU meas.
  V3d w_hat;
  double wx = imu_msg->angular_velocity.x;
  double wy = imu_msg->angular_velocity.y;
  double wz = imu_msg->angular_velocity.z;
  w_hat << wx, wy, wz;
  w_hat -= Xi_.bg;

  // Augmented state Jacobian
  Eigen::MatrixXd J_aug;
  J_aug = Eigen::MatrixXd::Zero(DXS_, Nmsckf);
  // SLW-pose Jacobian block
  J_aug.block<3,3>(0,0) = M3d::Identity();
  J_aug.block<3,3>(3,3) = M3d::Identity();
  // Calibration Jacobian block
  J_aug.block<3,1>(0,15) = Xi_.T.R*w_hat;
  J_aug.block<3,1>(3,15) = Xi_.v; 

  Eigen::MatrixXd cov_Aug(Nmsckf+DXS_, Nmsckf+DXS_);
  cov_Aug << cov_X_, cov_X_*J_aug.transpose(),
          J_aug*cov_X_, J_aug*cov_X_*J_aug.transpose();

  // Calculate augmented cov mtx.
  // and state augmentation.
  // if MaxSLW is not reached
  // only occurs at beginning
  if (Nslw < MAX_SLW_){
    Xs_.emplace(std::make_pair(frame_id, Xi_.T));
    cov_X_ = cov_Aug;
  }
  // when SLW is full (FIFO)
  else {
    Xs_.erase(frame_id - MAX_SLW_);
    Xs_.emplace(std::make_pair(frame_id, Xi_.T));
    Eigen::MatrixXd reduced_cov;
    reduced_cov = Eigen::MatrixXd::Zero(Nmsckf, Nmsckf);
    reduced_cov << cov_Aug.topLeftCorner(DXI_ + DXA_, DXI_ + DXA_),
            cov_Aug.topRightCorner(DXI_ + DXA_, DXS_*Nslw),
            cov_Aug.bottomLeftCorner(DXS_*Nslw, DXI_ + DXA_),
            cov_Aug.bottomRightCorner(DXS_*Nslw, DXS_*Nslw);
    cov_X_ = reduced_cov;
  }

}

Eigen::MatrixXd MSCKF::validateCovMtx
(Eigen::MatrixXd P_mtx){

  Eigen::MatrixXd P_out;
  // force to make symmetric
  P_out = 0.5 * (P_mtx + P_mtx.transpose());
  Eigen::LLT<Eigen::MatrixXd> lltOfP(P_out);

  if (lltOfP.info() == Eigen::NumericalIssue){
    // RCLCPP_WARN(this->get_logger(), "System Cov Mtx is not Positive Definite !");
    Eigen::SelfAdjointEigenSolver<MatrixXd> sv(P_out);
    Eigen::MatrixXd D = sv.eigenvalues().asDiagonal();
    Eigen::MatrixXd V = sv.eigenvectors();

    for (int i = 0; i < D.rows(); i++){
      if (D(i,i) < 2.2204e-16) D(i,i) = 1e-12;
    }
    P_out = V*D*V.transpose();
  }

  return P_out;
}


NavState MSCKF::getNavState(){
  return Xi_;
}

M15d MSCKF::getNavCovariance(){
  return cov_X_;
}

void MSCKF::registerPub() {
  pub_state = this->create_publisher<nav_msgs::msg::Odometry>(
    "/estimator_node/odom", rclcpp::QoS(rclcpp::KeepLast(100))
  );
  pub_path = this->create_publisher<nav_msgs::msg::Path>(
    "/estimator_node/path", rclcpp::QoS(rclcpp::KeepLast(100))
  );
  pub_points = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/estimator_node/points", rclcpp::QoS(rclcpp::KeepLast(100))
  );    
  pub_vio_residuals = this->create_publisher<std_msgs::msg::Float64MultiArray>(
    "/residuals_vio", rclcpp::QoS(rclcpp::KeepLast(100))
  );
  pub_vio_header = this->create_publisher<std_msgs::msg::Header>(
      "/residuals_vio_header", rclcpp::QoS(rclcpp::KeepLast(10))
  );
}


void MSCKF::pubFilterState(const std_msgs::msg::Header &header){
  // publish odometry
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->header = header;
  odometry->header.frame_id = "world";
  odometry->child_frame_id = "IMU";
  odometry->pose.pose.position.x = Xi_.T.p(0,0);
  odometry->pose.pose.position.y = Xi_.T.p(1,0);
  odometry->pose.pose.position.z = Xi_.T.p(2,0);
  odometry->pose.pose.orientation.w = Xi_.T.q(0,0);
  odometry->pose.pose.orientation.x = Xi_.T.q(1,0);
  odometry->pose.pose.orientation.y = Xi_.T.q(2,0);
  odometry->pose.pose.orientation.z = Xi_.T.q(3,0);

  V3d v_body = Xi_.T.R.transpose() * Xi_.v;
  odometry->twist.twist.linear.x = v_body(0,0);
  odometry->twist.twist.linear.y = v_body(1,0);
  odometry->twist.twist.linear.z = v_body(2,0);

  M16d Cov_imu = M16d::Zero();
  // x = [q p v b_a b_g td]';
  Cov_imu = cov_X_.block<16,16>(0,0);
  for (unsigned int i = 0; i < 16; ++i)
    odometry->pose.covariance[i] = Cov_imu(i, i);
  for (unsigned int i = 0; i < 3; ++i)
    odometry->pose.covariance[16 + i] = Xi_.v(i);
  for (unsigned int i = 0; i < 3; ++i)
    odometry->pose.covariance[19 + i] = Xi_.ba(i);
  for (unsigned int i = 0; i < 3; ++i)
    odometry->pose.covariance[22 + i] = Xi_.bg(i);
  odometry->pose.covariance[25] = td_;
  for (unsigned int i = 0; i < 10; ++i)
    odometry->pose.covariance[26 + i] = 0.0;

  pub_state->publish(*odometry);

  // publish path
  geometry_msgs::msg::PoseStamped pose_stamped;
  pose_stamped.header = header;
  pose_stamped.header.frame_id = "world";
  pose_stamped.pose = odometry->pose.pose;
  path.header = header;
  path.header.frame_id = "world";
  path.poses.push_back(pose_stamped);
  pub_path->publish(path);

    // publish msckf points
    if (msckf_points_.size() > 0) {
      auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
      cloud->header = header;
      cloud->header.frame_id = "world";
      cloud->width = 3 * msckf_points_.size();
      cloud->height = 1;
      cloud->is_bigendian = false;
      cloud->is_dense = false;


      sensor_msgs::msg::PointField x_field;
      x_field.name = "x";
      x_field.offset = 0;
      x_field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      x_field.count = 1;

      sensor_msgs::msg::PointField y_field;
      y_field.name = "y";
      y_field.offset = 4; 
      y_field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      y_field.count = 1;

      sensor_msgs::msg::PointField z_field;
      z_field.name = "z";
      z_field.offset = 8; 
      z_field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      z_field.count = 1;

      cloud->fields.push_back(x_field);
      cloud->fields.push_back(y_field);
      cloud->fields.push_back(z_field);
      cloud->point_step = 12; 
      cloud->row_step = cloud->point_step * cloud->width;
      cloud->data.resize(cloud->row_step * cloud->height);

      auto data_ptr = reinterpret_cast<float*>(&cloud->data[0]);

      size_t index = 0;
      for (const auto &pt : msckf_points_) {
        data_ptr[index++] = pt(0); // x
        data_ptr[index++] = pt(1); // y
        data_ptr[index++] = pt(2); // z
      }

      pub_points->publish(*cloud);
    }

  // std::cout << "Header Information:" << std::endl;
  // std::cout << "  Frame ID: " << header.frame_id << std::endl;
  // std::cout << "  Sequence Number: " << header.stamp.sec << "." << header.stamp.nanosec << std::endl;

  std_msgs::msg::Header header_msg;
  header_msg = header;   
  pub_vio_header->publish(header);  

  auto residuals = std_msgs::msg::Float64MultiArray();

  residuals.data.resize(track_info_.residual_sejong.size());
  
  for (int i = 0; i < track_info_.residual_sejong.size(); ++i) {
      residuals.data[i] = track_info_.residual_sejong(i); 
  }

  pub_vio_residuals->publish(residuals);
}

void MSCKF::correct
  (const std::map<int, std::vector<std::pair<int, V4d>>>
    &deadTracks, int frame_id, const sensor_msgs::msg::Imu::SharedPtr& imu_msg){
  // Extract IMU meas
  V3d w_hat;
  double wx = imu_msg->angular_velocity.x;
  double wy = imu_msg->angular_velocity.y;
  double wz = imu_msg->angular_velocity.z;
  w_hat << wx, wy, wz;
  w_hat -= Xi_.bg;

  // Initialize big matrix
  Eigen::MatrixXd Ho = Eigen::MatrixXd::Zero
      (4*deadTracks.size()*MAX_SLW_,
       DXI_ + DXA_ + DXS_*Xs_.size());
  Eigen::VectorXd ro = Eigen::VectorXd::Zero
      (4*deadTracks.size()*MAX_SLW_);
  int stack_cnt = 0;

  auto start_time = rclcpp::Clock().now();
  msckf_points_.clear();
  for (auto &track : deadTracks){
//    feature_id : track.first
//    0th_view : track.second[0].first
//    0th_pt : track.second[0].second
    // two-view triangulation

    V3d f_c0;
    f_c0 = triangulateTwoViews(track);
    // multi-view triangulation
    if(triangulateTrackWithGN(track,f_c0)){
      // Compute Jacobians for a deadTrack
      Eigen::MatrixXd Hx_j;
      Eigen::MatrixXd Hf_j;
      Eigen::VectorXd r_j = track_info_.residual;
      // for stereo-update

      Eigen::MatrixXd R_j = R_pix_*
          Eigen::MatrixXd::Identity
          (4*track.second.size(),4*track.second.size());
      calculatesMeasJacobian(track, Hx_j, Hf_j, frame_id, w_hat);
      // for mono-update
    //  Eigen::MatrixXd R_j = R_pix*
    //      Eigen::MatrixXd::Identity
    //      (2*track.second.size(),2*track.second.size());
    //  calculateMeasJacobian(track, Hx_j, Hf_j, frame_id, w_hat);

      // Nullspace projection
      Eigen::JacobiSVD<Eigen::MatrixXd>
          svd(Hf_j, ComputeFullU | ComputeThinV);
      Eigen::MatrixXd A =
          svd.matrixU().rightCols(Hf_j.rows()-3);
      Eigen::MatrixXd Ho_j = A.transpose()*Hx_j;
      Eigen::VectorXd ro_j = A.transpose()*r_j;
      Eigen::MatrixXd Ro_j = A.transpose()*R_j*A;
      double gamma = ro_j.transpose()*
          (Ho_j*cov_X_*Ho_j.transpose()+Ro_j).ldlt().solve(ro_j);
      int dof = ro_j.size();

      // pass chi-squared test
      if(ChiSquaredTest(gamma, dof)){
        // stack Jacobian for update
        Ho.block(stack_cnt, 0, Ho_j.rows(), Ho_j.cols())
            = Ho_j;
        ro.segment(stack_cnt, ro_j.rows()) = ro_j;
        stack_cnt += Ho_j.rows();
        msckf_points_.push_back(track_info_.f_g);
      }

    }
  }
  start_time = rclcpp::Clock().now();
  // Resize Jacobian and residual for less execution time
  // uvarc 2024 revised original 400 --> 1000
  if (stack_cnt > 1000) {
     stack_cnt = 1000;
  }

  Ho.conservativeResize(stack_cnt, Ho.cols());
  ro.conservativeResize(stack_cnt);

  MeasurementUpdate(Ho, ro, frame_id);
  double update_processing_time =
      (rclcpp::Clock().now()-start_time).seconds();  

}

void MSCKF::MeasurementUpdate(const Eigen::MatrixXd &Ho,
                              const Eigen::VectorXd &ro,
                              int frame_id){


  // For fault detection research team
  // sejong residual
  
  // track_info_.residual_sejong = (Ho.transpose() * Ho).inverse() * Ho.transpose() * ro;
  // // std::cout << "Ho : " << Ho(1,1) << std::endl;
  // Eigen::MatrixXd residual_sejong_Xi(15, 1);  // 15x1 크기의 벡터 초기화

  // for (int i = 0; i < 15; ++i) {
  //     residual_sejong_Xi(i, 0) = track_info_.residual_sejong(i);  // 각 원소를 복사
  //     }  
  
  // std::cout << "residual sejong : " << residual_sejong_Xi << std::endl;
  // std::cout << "residual sejong : " << track_info_.residual_sejong << std::endl;

  if (Ho.rows() == 0 || ro.rows() == 0 ) return;

  Eigen::MatrixXd Th;
  Eigen::VectorXd rn;
  Eigen::MatrixXd Rn;

  if (Ho.rows() > Ho.cols()){
  // QR decomposition
  Eigen::HouseholderQR<Eigen::MatrixXd> qr_helper(Ho);
  Eigen::MatrixXd Q = qr_helper.householderQ();
  Eigen::MatrixXd Q1 = Q.leftCols(DXI_ + DXA_ + DXS_*Xs_.size());
  Th = Q1.transpose()*Ho;
  rn = Q1.transpose()*ro;
  }
  else{
    Th = Ho;
    rn = ro;
  }

  Rn = R_pix_*Eigen::MatrixXd::Identity
      (Th.rows(),Th.rows());

    Eigen::MatrixXd Th_prior;
  Th_prior = (Th * Th.transpose());
  // Insert very small values in Th.
  double epsilon = 1e-10; // 매우 작은 값

  for (int i = 0; i < Th_prior.rows(); ++i) {
      Th_prior(i, i) += epsilon; // 대각 성분에 epsilon 추가
  }



  track_info_.residual_sejong = Th.transpose() * (Th * Th.transpose()).inverse()  * rn;
  // // track_info_.residual_sejong = Th.transpose() * rn;
  // // track_info_.residual_sejong = Th.transpose() * Th_prior.inverse()  * rn;
  // // std::cout << "Ho : " << Ho(1,1) << std::endl;
  Eigen::MatrixXd residual_sejong_Xi(15, 1);  // 15x1 크기의 벡터 초기화

  for (int i = 0; i < 15; ++i) {
      residual_sejong_Xi(i, 0) = track_info_.residual_sejong(i);  // 각 원소를 복사
      }  
  
  // For fault detection research team
  // Eigen::MatrixXd Th_sejong = Th.transpose() * (Th * Th.transpose()).inverse();

  // // 결과의 크기 출력
  // std::cout << "Th : " << Th * Th.transpose() << std::endl << std::endl << std::endl << std::endl;
  // std::cout << "Th : " << Th.transpose() << std::endl;
  // std::cout << "Th_sejong : " << Th_sejong << std::endl;
  // std::cout << "rn : " << rn << std::endl;
  // std::cout << "Th_sejong col size : " << Th_sejong.cols() << std::endl;
  // std::cout << "rn size : " << rn.size() << std::endl;
  // std::cout << "residual sejong : " << residual_sejong_Xi << std::endl;


  // Compute Kalman gain
  // const Eigen::MatrixXd &P = cov_X_;
  Eigen::MatrixXd Sn = Th*cov_X_*Th.transpose() + Rn;
  Eigen::MatrixXd Kn_transpose = Sn.ldlt().solve(Th*cov_X_);
  Eigen::MatrixXd Kn = Kn_transpose.transpose();
  Eigen::VectorXd delx_hat = Kn*rn;
  Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity
      (delx_hat.rows(), delx_hat.rows()) - Kn*Th;
  Eigen::MatrixXd P_hat = I_KH*cov_X_*I_KH.transpose() +
      Kn*Rn*Kn.transpose();
  P_hat = validateCovMtx(P_hat);
  cov_X_ = P_hat;

  // IMU/SLW-state update
  UpdateIMUstate(delx_hat.segment<15>(0));
  td_ += delx_hat(15);
  // std::cout << "time offset: " << td_ << ", std_dev: " << sqrt(cov_X_(15,15)) << std::endl;
  UpdateSLWstate(delx_hat.segment(DXI_ + DXA_, DXS_*Xs_.size()), frame_id);
  std::cout << "==========================================================================" << std::endl;
  std::cout << "Filter update using " << ro.size() << " measurements" << std::endl;
  std::cout << "==========================================================================" << std::endl;

}

void MSCKF::UpdateSLWstate(Eigen::VectorXd delx,
                           int frame_id){
  for (int i=0; i<Xs_.size(); i++){
    int slw_idx = frame_id - Xs_.size() + i;
    V6d del_slw = delx.segment<6>(DXS_*i);
    V3d del_r = del_slw.segment<3>(0);
    V4d del_q = nesl::rvec2quat(del_r);
    V3d del_p = del_slw.segment<3>(3);

    auto old_slw = Xs_.find(slw_idx);
    Pose old_pose = old_slw->second;
    Pose new_pose;
    new_pose.q =
        nesl::quatMultiply(del_q, old_pose.q);
    new_pose.R = nesl::quat2dcm(new_pose.q);
    new_pose.p = old_pose.p + del_p;
    new_pose.v = old_pose.v;

    Xs_.at(slw_idx) = new_pose;
  }
}

void MSCKF::UpdateIMUstate(V15d delx){
  V3d delr = delx.segment<3>(0);
  V4d delq = nesl::rvec2quat(delr);
  V3d delp = delx.segment<3>(3);
  V3d delv = delx.segment<3>(6);
  V3d delba = delx.segment<3>(9);
  V3d delbg = delx.segment<3>(12);

  Xi_.T.q = nesl::quatMultiply(delq, Xi_.T.q);
  Xi_.T.R = nesl::quat2dcm(Xi_.T.q);
  Xi_.T.p += delp;
  Xi_.v += delv;
  Xi_.ba += delba;
  Xi_.bg += delbg;
}

bool MSCKF::ChiSquaredTest(double gamma, int dof){
  if (chi_squared_test_table_[dof] > gamma){
    return true;
  }
  else{
    std::cout << "[chi_square] Failed to pass Chi-squared test !!" << std::endl;
    // ROS_WARN("Failed to pass Chi-squared test !");
    return false;
    // return true;
  }
}

void MSCKF::calculateMeasJacobian
  (const std::pair<int,
    std::vector<std::pair<int, V4d>>> &track,
   Eigen::MatrixXd &H_x,
   Eigen::MatrixXd &H_f,
   int frame_id, V3d w_hat){

  // Matrix size initialization
  int Ntrack = track.second.size();
  int Nslw = Xs_.size();
  H_x = Eigen::MatrixXd::Zero(2*Ntrack, DXI_ + DXA_ + DXS_*Nslw);
  H_f = Eigen::MatrixXd::Zero(2*Ntrack, 3);

  for (int i=0; i<Ntrack; i++){
    int slw_id = track.second[i].first;
    auto slw = Xs_.find(slw_id);
    Pose pose_slw = slw->second;
    M4d Tgb_i;
    Tgb_i << pose_slw.R, pose_slw.p, 0.0, 0.0, 0.0, 1.0;
    M4d Tgc_i = Tgb_i*Tbc_;
    V4d hpf_c;
    V4d hpg_c;
    hpg_c << track_info_.f_g, 1.0;
    hpf_c = Tgc_i.inverse()*hpg_c;
    V3d pf_c = hpf_c.block<3,1>(0,0);
    double X = pf_c(0);
    double Y = pf_c(1);
    double Z = pf_c(2);

    Eigen::Matrix<double,2,3> J_pi;
    J_pi << 1.0/Z, 0.0, -X/pow(Z,2),
            0.0, 1.0/Z, -Y/pow(Z,2);
    Eigen::Matrix<double,2,3> Hfi_j =
        J_pi*(Tgc_i.block<3,3>(0,0)).transpose();

    H_f.block<2,3>(2*i,0) =Hfi_j;

    // slw index btw 1~MaxSLW
    int slw_idx = Nslw-(frame_id-slw_id);
    V3d temp = track_info_.f_g - Tgb_i.block<3,1>(0,3);
    H_x.block<2,3>(2*i, DXI_ + DXA_ + DXS_*slw_idx) =
        Hfi_j*nesl::Vec2SkewMat(temp);
    H_x.block<2,3>(2*i, DXI_+DXA_+(DXS_*slw_idx)+3) = -Hfi_j;

    // Calibration-related Jacobian
    V2d H_c;
    V3d w_g = Tgb_i.block<3,3>(0,0)*w_hat;
    V3d M = -(nesl::Vec2SkewMat(w_g)*temp - pose_slw.v);
    H_c << J_pi*(Tgc_i.block<3,3>(0,0)).transpose()*M;
    H_x.block<2,1>(2*i, DXI_) = H_c;
  }
}

void MSCKF::calculatesMeasJacobian
  (const std::pair<int,
    std::vector<std::pair<int, V4d>>> &track,
   Eigen::MatrixXd &H_x,
   Eigen::MatrixXd &H_f,
   int frame_id, V3d w_hat){

  // Matrix size initialization
  int Ntrack = track.second.size();
  int Nslw = Xs_.size();
  H_x = Eigen::MatrixXd::Zero(4*Ntrack, DXI_ + DXA_ + DXS_*Nslw);
  H_f = Eigen::MatrixXd::Zero(4*Ntrack, 3);
  for (int i=0; i<Ntrack; i++){
    int slw_id = track.second[i].first;
    auto slw = Xs_.find(slw_id);
    Pose pose_slw = slw->second;
    M4d Tgb_i;
    Tgb_i << pose_slw.R, pose_slw.p, 0.0, 0.0, 0.0, 1.0;
    M4d Tgcl_i = Tgb_i*Tbc_;
    V4d hpf_cl;
    V4d hpg_c;
    M4d Tgcr_i = Tgcl_i*Tlr_;
    V4d hpf_cr;
    hpg_c << track_info_.f_g, 1.0;
    hpf_cl = Tgcl_i.inverse()*hpg_c;
    hpf_cr = Tgcr_i.inverse()*hpg_c;
    V3d pf_cl = hpf_cl.block<3,1>(0,0);
    V3d pf_cr = hpf_cr.block<3,1>(0,0);
    double Xl = pf_cl(0);
    double Yl = pf_cl(1);
    double Zl = pf_cl(2);
    double Xr = pf_cr(0);
    double Yr = pf_cr(1);
    double Zr = pf_cr(2);

    Eigen::Matrix<double,2,3> Jl_pi, Jr_pi;
    Jl_pi << 1.0/Zl, 0.0, -Xl/pow(Zl,2),
             0.0, 1.0/Zl, -Yl/pow(Zl,2);
    Jr_pi << 1.0/Zr, 0.0, -Xr/pow(Zr,2),
             0.0, 1.0/Zr, -Yr/pow(Zr,2);

    // feature-related Jacobian
    Eigen::Matrix<double,4,3> Hfi_j;
    Hfi_j.block<2,3>(0,0) =
        Jl_pi*(Tgcl_i.block<3,3>(0,0)).transpose();
    Hfi_j.block<2,3>(2,0) =
        Jr_pi*Trl_.block<3,3>(0,0)*(Tgcl_i.block<3,3>(0,0)).transpose();
    H_f.block<4,3>(4*i,0) = Hfi_j;


    // pose-related Jacobian
    // slw index btw 1~MaxSLW
    int slw_idx = Nslw-(frame_id-slw_id);
    // std::cout << "frame_id:" << frame_id << "slw_id: " << slw_id << std::endl;
    V3d temp = track_info_.f_g - Tgb_i.block<3,1>(0,3);

    H_x.block<4,3>(4*i, DXI_ + DXA_ + DXS_*slw_idx) =
        Hfi_j*nesl::Vec2SkewMat(temp);
    H_x.block<4,3>(4*i, DXI_+DXA_+(DXS_*slw_idx)+3) = -Hfi_j;

    // Calibration-related Jacobian
    V4d H_c;
    V3d w_g = Tgb_i.block<3,3>(0,0)*w_hat;
    V3d M = -(nesl::Vec2SkewMat(w_g)*temp - pose_slw.v);
    H_c << Jl_pi*(Tgcl_i.block<3,3>(0,0)).transpose()*M,
           Jr_pi*(Tgcr_i.block<3,3>(0,0)).transpose()*M;
    H_x.block<4,1>(4*i, DXI_) = H_c;
  }

}

V3d MSCKF::triangulateTwoViews
  (const std::pair<int,std::vector<std::pair<int, V4d>>>
    &track){
  // Search for corresponding SLW poses
  // for first and last view
  int first_id = track.second.front().first;
  int last_id = track.second.back().first;
  auto first_SLW = Xs_.find(first_id);
  auto last_SLW = Xs_.find(last_id);
  Pose T1 = first_SLW->second; // first imu
  Pose T2 = last_SLW->second; // last imu

  // Relative pose
  M4d T_gb1;  M4d T_gb2;
  T_gb1 << T1.R, T1.p, 0.0, 0.0, 0.0, 1.0;
  T_gb2 << T2.R, T2.p, 0.0, 0.0, 0.0, 1.0;

  M4d T_gc1; // first left image
  M4d T_gc2; // last right image
  T_gc1 = T_gb1*Tbc_;
  T_gc2 = T_gb2*Tbc_*Tlr_;

  
  // T12 = T^{c1}_{c2}
  M4d T12 = T_gc1.inverse()*T_gc2;
  M3d R12 = T12.block<3,3>(0,0);
  V3d t12 = T12.block<3,1>(0,3);

  V3d p;
  p << track.second.front().second.head<2>(),
          1.0;
  V3d q;
  q << track.second.back().second.tail<2>(),
          1.0;

  p = p/p.norm();  q = q/q.norm();

  Eigen::Matrix<double, 3,2> A;
  A << p, -R12*q;
  // solve least-squares problem
  V2d lambda = (A.transpose()*A).ldlt().
      solve(A.transpose()*t12);
  V3d f_c0 = lambda(0)*p;

  return f_c0;
}

bool MSCKF::triangulateTrackWithGN
(const std::pair<int,std::vector<std::pair<int, V4d>>>
 &track, V3d f_c0){
  // Multi-view triangulation
  int Ntracks = track.second.size();
  V3d xHat;
  xHat << f_c0(0)/f_c0(2),
          f_c0(1)/f_c0(2),
          1.0/f_c0(2);
  int maxIter = 10;
  double Cprev =
      std::numeric_limits<double>::infinity();

  int first_id = track.second.front().first;
  auto first_SLW = Xs_.find(first_id);
  Pose T1 = first_SLW->second;
  M4d T_gb1;
  T_gb1 << T1.R, T1.p, 0.0, 0.0, 0.0, 1.0;
  M4d T_gc1 = T_gb1*Tbc_;
  double Cnew;
  Eigen::MatrixXd b =
      Eigen::MatrixXd::Zero(4*Ntracks,1);

  // Optimization loop
  for (int i=0; i<maxIter; i++){
    // optimization cost
    double cost = 0.0;

    Eigen::MatrixXd A =
        Eigen::MatrixXd::Zero(4*Ntracks,3);

    // stack Jacobian and residuals
    for (int j=0; j<Ntracks; j++){
      // find j-th view pose
      int j_id = track.second[j].first;
      auto j_SLW = Xs_.find(j_id);
      Pose Tj = j_SLW->second;
      M4d T_gbj;
      T_gbj << Tj.R, Tj.p, 0.0, 0.0, 0.0, 1.0;
      M4d T_gclj = T_gbj*Tbc_;

      // cal. relative pose
      M4d T_lj1 = T_gclj.inverse()*T_gc1; // T^{clj}_{cl1}
      M4d T_rj1 = Trl_*T_lj1; // T^{crj}_{cl1}
      V4d hl, hr;
      hl << xHat(0), xHat(1), 1.0, xHat(2);
      hl = T_lj1*hl;
      hr << xHat(0), xHat(1), 1.0, xHat(2);
      hr = T_rj1*hr;
      // cal. residual
      V4d zHat;
      zHat << hl(0)/hl(2), hl(1)/hl(2),
              hr(0)/hr(2), hr(1)/hr(2);
      V4d z;
      z = track.second[j].second.head<4>();
      b.block<4,1>(4*j,0) = z-zHat;
      cost += (z-zHat).squaredNorm();

      // Jacobian
      // for left features
      Eigen::Matrix<double,2,3> dzl_dg;
      dzl_dg << 1/hl(2), 0.0, -hl(0)/pow(hl(2),2),
                0.0, 1/hl(2), -hl(1)/pow(hl(2),2);
      M3d dgl_dx;
      dgl_dx << T_lj1.block<3,2>(0,0), T_lj1.block<3,1>(0,3);
      // for right features
      Eigen::Matrix<double,2,3> dzr_dg;
      dzr_dg << 1/hr(2), 0.0, -hr(0)/pow(hr(2),2),
                0.0, 1/hr(2), -hr(1)/pow(hr(2),2);
      M3d dgr_dx;
      dgr_dx << T_rj1.block<3,2>(0,0), T_rj1.block<3,1>(0,3);

      Eigen::Matrix<double, 4,3> Aj;
      Aj << dzl_dg*dgl_dx, dzr_dg*dgr_dx;
      A.block<4,3>(4*j,0) = Aj;
    }
    Cnew = (0.5/R_pix_)*cost;
    M3d AtA = (1/R_pix_)*A.transpose()*A;
    M3d AtA_diag = M3d::Zero();
    AtA_diag(0,0) = AtA(0,0);
    AtA_diag(1,1) = AtA(1,1);
    AtA_diag(2,2) = AtA(2,2);

    V3d dx = (AtA + (1e-3)*AtA_diag).ldlt().
        solve((1/R_pix_)*A.transpose()*b);
    xHat += dx;
    double Cderiv = std::fabs((Cnew-Cprev)/Cnew);
    Cprev = Cnew;
    if (Cderiv < 1e-6) break;
  }
  V3d f_c1;
  f_c1 << xHat(0)/xHat(2),
          xHat(1)/xHat(2),
          1.0/xHat(2);
  track_info_.f_c1 = f_c1;

  // global featue position
  track_info_.f_g = T_gc1.block<3,3>(0,0)*f_c1
        + T_gc1.block<3,1>(0,3);

  // residuals at each SLW
  track_info_.residual = b;
  // for mono-update
//  Eigen::MatrixXd b2 =
//      Eigen::MatrixXd::Zero(2*Ntracks,1);
//  for (int i=0; i<Ntracks; i++){
//      b2.block<2,1>(2*i,0) = b.block<2,1>(4*i,0);
//  }
//  track_info_.residual = b2;
  if (1/xHat(2) > MAX_DIST_ ||
      1/xHat(2) < MIN_DIST_ ||
      Cnew > 2.0*Ntracks*COST_PROP_){
    // ROS_WARN("Bad Triangulation : throw !");
    // std::cout << "Bad Triangulation : throw !" << std::endl;
    return false;
  }
  else return true;

}

void MSCKF::zupt(int frame_id){
  // zero velocity update
  int Nstate = cov_X_.cols();
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3,Nstate);
  H.block<3,3>(0,6) = M3d::Identity();
  M3d R = R_zupt_*M3d::Identity();
  Eigen::MatrixXd S = H*cov_X_*H.transpose()+R;
  Eigen::MatrixXd K_t = S.ldlt().solve(H*cov_X_);
  Eigen::MatrixXd K = K_t.transpose();
  Eigen::MatrixXd I_KH =
      Eigen::MatrixXd::Identity(K.rows(),H.cols()) -
      K*H;
  Eigen::MatrixXd cov_new = I_KH*cov_X_*I_KH.transpose() +
      K*R*K.transpose();
  V3d r = -Xi_.v;
  Eigen::VectorXd delx_hat = K*r;
  cov_new = validateCovMtx(cov_new);

  // filter update
  cov_X_ = cov_new;

  // IMU/SLW-state update
  UpdateIMUstate(delx_hat.segment<15>(0));
  td_ += delx_hat(15);
  UpdateSLWstate
      (delx_hat.segment(DXI_+DXA_, DXS_*Xs_.size()), frame_id);
  // RCLCPP_INFO(node_->get_logger(), "Zero velocity updated... !");
}

V3d MSCKF::getGravity() {
  return grv_;
}
