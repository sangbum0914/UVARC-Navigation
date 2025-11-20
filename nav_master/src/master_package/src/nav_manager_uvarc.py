#!/usr/bin/env python3

"""
@file nav_manager_uvarc.py
@author Hanyeol Lee (han2110@snu.ac.kr)
@brief Master node for managing the navigation nodes
@date 2024-10-28
@copyright Copyright (c) 2024 Hanyeol Lee
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import subprocess
import os
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Pose, Point, Quaternion, Twist
from nav_msgs.msg import Path
import numpy as np
import utils
import math
from sensor_msgs.msg import Imu, PointCloud2
import struct



# scenario [GPS/INS -> VIO -> GPS/INS -> LIO], return position
class NavManager(Node):
    def __init__(self):
        super().__init__('nav_manager')
        self.fast_lio_running = True
        self.vio_subscription = self.create_subscription(Odometry, '/estimator_node/odom',  self.vio_callback, 10)
        self.lio_subscription = self.create_subscription(Odometry, '/lio/pose', self.lio_callback, 10)
        self.gps_ins_subscription = self.create_subscription(PoseStamped, '/pose_gps', self.gps_ins_callback, 10)
        self.gps_subscription = self.create_subscription(NavSatFix, '/gps_raw', self.gps_callback, 10)        
        self.gps_subscription = self.create_subscription(PoseStamped, '/gps_raw_ned', self.gps_raw_callback, 10)        

        # For temp coordinate definition;
        self.gyro_subscription = self.create_subscription(Imu, '/vectornav/imu',  self.gyro_callback, 10)
        self.init_subscription = self.create_subscription(PoseStamped, '/init_helper',  self.init_gyro_callback, 10)

        self.navigation_publisher = self.create_publisher(Odometry, '/navigation_sol', 10)
        self.navigation_path_publisher = self.create_publisher(Path, '/navigation_path', 10)
        self.navigation_path = Path()
        self.navigation_path.header.frame_id = "world"

        # Declare parameters
        self.declare_parameter('threshold_deg', 0.00005)
        self.declare_parameter('threshold_std', 0.0000010)
        self.declare_parameter('window_size', 30)
        self.declare_parameter('checkpoints', [0.0])
        self.declare_parameter('T_bgbv', [0.0])
        self.declare_parameter('T_bgbl', [0.0])

        # parameter load from config file
        self.threshold_deg = self.get_parameter('threshold_deg').get_parameter_value().double_value
        self.threshold_std = self.get_parameter('threshold_std').get_parameter_value().double_value
        self.window_size = self.get_parameter('window_size').get_parameter_value().integer_value
        self.checkpoints = self.get_parameter('checkpoints').get_parameter_value().double_array_value
        self.checkpoints = np.array(self.checkpoints).reshape(-1, 2)
        self.T_bgbv = np.array(self.get_parameter('T_bgbv').get_parameter_value().double_array_value).reshape(4, 4)
        self.T_bgbl = np.array(self.get_parameter('T_bgbl').get_parameter_value().double_array_value).reshape(4, 4)

        # print the key switching parameter
        self.get_logger().info(f"Checkpoints: {self.checkpoints}")
        self.get_logger().info(f"T_bgbv: {self.T_bgbv}")
        self.get_logger().info(f"T_bgbl: {self.T_bgbl}")

        # initialization
        self.GPS_use = True
        self.LIO_use = False
        self.VIO_use = False
        self.LIO_init = False
        self.VIO_init = False
        self.gyro_init = False
        self.gyro_last_time = 0.0

        # ll window initialization
        self.ll_window = np.zeros((self.window_size,2))
        self.index = 0

        # coordinate initialization (yaw, ned pos xyz) in terms of GPS global frame
        self.init_coord = np.zeros((4,1))

        # Transformation {vision_global} --> {gps_global}
        self.T_gggv = np.eye(4)
        # Transformation {lidar_global} --> {gps_global}
        self.T_gggl = np.eye(4)
        self.get_logger().info("--------------------NavManager node started--------------------")

    def start_lio_node(self):
        self.get_logger().info("Starting lio_node...")
        psi_ = float(utils.quat2euler(self.global_att_del)[2])
        euler_vec = [0, 0, psi_] 

        R_ggbg = utils.euler2dcm(euler_vec)
        R_bgbl = self.T_bgbl[0:3, 0:3]
        R_gggl = R_ggbg @ R_bgbl
        
        t_ggbg = self.init_coord[1:4].reshape(3,1)
        t_bgbl = R_ggbg @ self.T_bgbl[0:3,3].reshape(3,1)
        t_gggl = t_ggbg + t_bgbl

        self.T_gggl[0:3,0:3] = R_gggl
        self.T_gggl[0:3,3] = t_gggl.flatten()

        print("Transformation Matrix T_gggl:")
        print(self.T_gggl)

        env = os.environ.copy()

        command = 'ros2 launch master_package LIO_package_launch.py'
        try:
            subprocess.Popen(command, env=env, shell=True)
            self.get_logger().info("lio_node started")
        except Exception as e:
            self.get_logger().error(f"Failed to start lio_node: {e}")

    def start_vio_node(self):
        self.get_logger().info("Starting vio_node...")
        psi_ = float(utils.quat2euler(self.global_att_del)[2])
        euler_vec = [0, 0, psi_]

        R_ggbg = utils.euler2dcm(euler_vec)
        R_bgbv = self.T_bgbv[0:3, 0:3]        
        R_gggv = R_ggbg @ R_bgbv
        
        t_ggbg = self.init_coord[1:4].reshape(3,1)
        t_bgbv = R_ggbg @ self.T_bgbv[0:3,3].reshape(3,1)
        t_gggv = t_ggbg + t_bgbv

        self.T_gggv[0:3,0:3] = R_gggv
        self.T_gggv[0:3,3] = t_gggv.flatten()

        print("Transformation Matrix T_gggv:")
        print(self.T_gggv)

        env = os.environ.copy()

        command = 'ros2 launch master_package VIO_package_launch.py'
        try:
            subprocess.Popen(command, env=env, shell=True)
            self.get_logger().info("vio_node started")
        except Exception as e:
            self.get_logger().error(f"Failed to start vio_node: {e}")

    def stop_lio_node(self):
        self.get_logger().info("Stopping lio_node...")
        subprocess.run(['pkill', '-f', 'fastlio_mapping'])
        self.get_logger().info("lio_node stopped")

    def stop_vio_node(self):
        self.get_logger().info("Stopping vio_node...")
        subprocess.run(['pkill', '-f', 'estimator_node'], check=True)
        subprocess.run(['pkill', '-f', 'stereo_tracker_node'], check=True)
        self.get_logger().info("vio_node stopped")

    def init_gyro_callback(self, msg):
        print('gyro callback initialization(for the global frame calculation)')
        if not self.gyro_init:
            quat = np.zeros((4, 1))
            quat[0,0] = msg.pose.orientation.w
            quat[1,0] = msg.pose.orientation.x
            quat[2,0] = msg.pose.orientation.y
            quat[3,0] = msg.pose.orientation.z
            self.global_att_del = quat

            gyro_bias = np.zeros((3, 1))
            gyro_bias[0,0] = msg.pose.position.x
            gyro_bias[1,0] = msg.pose.position.y
            gyro_bias[2,0] = msg.pose.position.z

            self.gyro_bias = gyro_bias  
            self.gyro_init = True   

    def gyro_callback(self, msg):
        # print('gyro callback')
        if self.gyro_init:
            wib_b = np.zeros((3,1))
            wib_b[0,0] = msg.angular_velocity.x
            wib_b[1,0] = msg.angular_velocity.y
            wib_b[2,0] = msg.angular_velocity.z
            wib_b = wib_b - self.gyro_bias

            cur_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            dt = cur_t - self.gyro_last_time
            # verification and init rejection
            if dt > 0 and dt < 10:
                theta = wib_b*dt
                del_quat = utils.rvec2quat(theta)
                self.global_att_del = utils.quatMultiply(self.global_att_del, del_quat)
            self.gyro_last_time = cur_t
            
    def gps_callback(self, msg):
        latitude = msg.latitude
        longitude = msg.longitude
        # altitude = msg.altitude

        # switching implementation
        cur_ll = [latitude, longitude]
        
        if self.index < self.window_size:
            self.ll_window[self.index] = cur_ll  
            self.index += 1
        else:
            self.ll_window = np.roll(self.ll_window, -1, axis=0)  
            self.ll_window[-1] = cur_ll 
        
            ll_median = np.median(self.ll_window, axis=0)  
            distances = np.linalg.norm(self.checkpoints - ll_median, axis=1)
            closest_dist = np.min(distances)
            if closest_dist < self.threshold_deg:
                closest_ind = np.argmin(distances)
                dist_std = np.std(np.linalg.norm(self.ll_window - np.mean(self.ll_window, axis=0), axis=1))
                if self.threshold_std > dist_std:
                    if closest_ind == 0 and self.LIO_use:
                        print("closest check point == 1, return to start point with static state")
                        self.stop_lio_node()
                        self.LIO_use = False
                    elif closest_ind == 1 and not self.VIO_use:
                        print("closest check point == 2, algorithm is changed from GPS to VIO")
                        self.start_vio_node()
                        self.VIO_use = True
                    elif closest_ind == 2 and self.VIO_use:
                        print("closest check point == 3, algorithm is changed from VIO to GPS")
                        self.stop_vio_node()
                        self.VIO_use = False
                    elif closest_ind == 3 and not self.LIO_use:
                        print("closest check point == 4, algorithm is changed from GPS to LIO")
                        self.start_lio_node()
                        self.LIO_use = True

    def vio_callback(self, msg):
        if self.VIO_use:
            pos = np.zeros((3, 1))
            pos[0,0] = msg.pose.pose.position.x
            pos[1,0] = msg.pose.pose.position.y
            pos[2,0] = msg.pose.pose.position.z

            quat = np.zeros((4, 1))
            quat[0,0] = msg.pose.pose.orientation.w
            quat[1,0] = msg.pose.pose.orientation.x
            quat[2,0] = msg.pose.pose.orientation.y
            quat[3,0] = msg.pose.pose.orientation.z

            if not self.VIO_init:
                Rgvbv0 = utils.quat2dcm(quat)
                self.T_gggv[0:3,0:3] = self.T_gggv[0:3,0:3] @ np.linalg.inv(Rgvbv0)
                self.VIO_init = True

            T_gvbv = np.eye(4)
            T_gvbv[0:3,0:3] = utils.quat2dcm(quat)
            T_gvbv[0:3,3] = pos.flatten()

            T_ggbg = self.T_gggv @ T_gvbv @ np.linalg.inv(self.T_bgbv)
            qg0b0 = utils.dcm2quat(T_ggbg[0:3,0:3])

            odom_msg = Odometry()
            odom_msg.header.stamp = msg.header.stamp  
            odom_msg.header.frame_id = msg.header.frame_id
            odom_msg.child_frame_id = 'VIO'
            odom_msg.pose.pose.position.x = float(T_ggbg[0,3])  
            odom_msg.pose.pose.position.y = float(T_ggbg[1,3]) 
            odom_msg.pose.pose.position.z = float(T_ggbg[2,3])

            odom_msg.pose.pose.orientation.x = float(qg0b0[1])
            odom_msg.pose.pose.orientation.y = float(qg0b0[2])
            odom_msg.pose.pose.orientation.z = float(qg0b0[3])
            odom_msg.pose.pose.orientation.w = float(qg0b0[0])

            odom_msg.pose.covariance = list(msg.pose.covariance)
            
            self.navigation_publisher.publish(odom_msg)

            pose_msg = PoseStamped()
            pose_msg.header.stamp = msg.header.stamp 
            pose_msg.header.frame_id = msg.header.frame_id  

            pose_msg.pose.position.x = float(T_ggbg[0,3])  
            pose_msg.pose.position.y = float(T_ggbg[1,3]) 
            pose_msg.pose.position.z = float(T_ggbg[2,3])

            pose_msg.pose.orientation.x = float(qg0b0[1])
            pose_msg.pose.orientation.y = float(qg0b0[2])
            pose_msg.pose.orientation.z = float(qg0b0[3])
            pose_msg.pose.orientation.w = float(qg0b0[0])

            self.augment_path(pose_msg)

    def gps_ins_callback(self, msg):
        if self.GPS_use:
            odom_msg = Odometry()
            odom_msg.header.stamp = msg.header.stamp  
            odom_msg.header.frame_id = msg.header.frame_id            
            odom_msg.child_frame_id = 'INS/GPS'
            odom_msg.pose.pose.position.x = msg.pose.position.x  
            odom_msg.pose.pose.position.y = msg.pose.position.y  
            odom_msg.pose.pose.position.z = msg.pose.position.z

            odom_msg.pose.pose.orientation.x = msg.pose.orientation.x
            odom_msg.pose.pose.orientation.y = msg.pose.orientation.y
            odom_msg.pose.pose.orientation.z = msg.pose.orientation.z
            odom_msg.pose.pose.orientation.w = msg.pose.orientation.w

            odom_msg.twist.twist = Twist()
            if not self.VIO_use and not self.LIO_use:
                self.augment_path(msg)
                self.navigation_publisher.publish(odom_msg)
            
            quat = np.array([msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z]) 
            euler = utils.quat2euler(quat)
            self.init_coord[0] = euler[2]

    def lio_callback(self, msg):
        if self.LIO_use:
            pos = np.zeros((3, 1))
            pos[0,0] = msg.pose.pose.position.x
            pos[1,0] = msg.pose.pose.position.y
            pos[2,0] = msg.pose.pose.position.z

            quat = np.zeros((4, 1))
            quat[0,0] = msg.pose.pose.orientation.w
            quat[1,0] = msg.pose.pose.orientation.x
            quat[2,0] = msg.pose.pose.orientation.y
            quat[3,0] = msg.pose.pose.orientation.z
            
            if not self.LIO_init:
                Rglbl0 = utils.quat2dcm(quat)
                self.T_gggl[0:3,0:3] = self.T_gggl[0:3,0:3] @ np.linalg.inv(Rglbl0)
                self.LIO_init = True

            T_glbl = np.eye(4)
            T_glbl[0:3,0:3] = utils.quat2dcm(quat)
            T_glbl[0:3,3] = pos.flatten()

            T_ggbg = self.T_gggl @ T_glbl @ np.linalg.inv(self.T_bgbl)
            qg0b0 = utils.dcm2quat(T_ggbg[0:3,0:3])

            odom_msg = Odometry()
            odom_msg.header.stamp = msg.header.stamp  
            odom_msg.header.frame_id = 'world'
            odom_msg.child_frame_id = 'LIO'
            odom_msg.pose.pose.position.x = float(T_ggbg[0,3])  
            odom_msg.pose.pose.position.y = float(T_ggbg[1,3]) 
            odom_msg.pose.pose.position.z = float(T_ggbg[2,3])

            odom_msg.pose.pose.orientation.x = float(qg0b0[1])
            odom_msg.pose.pose.orientation.y = float(qg0b0[2])
            odom_msg.pose.pose.orientation.z = float(qg0b0[3])
            odom_msg.pose.pose.orientation.w = float(qg0b0[0])
            
            self.navigation_publisher.publish(odom_msg)

            pose_msg = PoseStamped()
            pose_msg.header.stamp = msg.header.stamp 
            pose_msg.header.frame_id = msg.header.frame_id  

            pose_msg.pose.position.x = float(T_ggbg[0,3])  
            pose_msg.pose.position.y = float(T_ggbg[1,3]) 
            pose_msg.pose.position.z = float(T_ggbg[2,3])

            pose_msg.pose.orientation.x = float(qg0b0[1])
            pose_msg.pose.orientation.y = float(qg0b0[2])
            pose_msg.pose.orientation.z = float(qg0b0[3])
            pose_msg.pose.orientation.w = float(qg0b0[0])
            self.augment_path(pose_msg)            

    def gps_raw_callback(self, msg):
        if self.GPS_use:
            self.init_coord[1] =  msg.pose.position.x
            self.init_coord[2] =  msg.pose.position.y
            self.init_coord[3] =  msg.pose.position.z        

    def augment_path(self, new_pose):
        if  self.GPS_use and not self.VIO_use and not self.LIO_use :
            self.navigation_path.header.stamp = new_pose.header.stamp
            self.navigation_path.header.frame_id = "world"
            self.navigation_path.poses.append(new_pose)
            self.navigation_path_publisher.publish(self.navigation_path)
        elif self.VIO_use:
            self.navigation_path.header.stamp = new_pose.header.stamp
            self.navigation_path.header.frame_id = "world"
            self.navigation_path.poses.append(new_pose)
            self.navigation_path_publisher.publish(self.navigation_path)
        elif self.LIO_use:
            self.navigation_path.header.stamp = new_pose.header.stamp
            self.navigation_path.header.frame_id = "world"
            self.navigation_path.poses.append(new_pose)
            self.navigation_path_publisher.publish(self.navigation_path)

def main(args=None):
    rclpy.init(args=args)
    nav_manager = NavManager()

    try:
        rclpy.spin(nav_manager)
    except KeyboardInterrupt:
        nav_manager.get_logger().info("Shutting down NavManager")
    finally:
        nav_manager.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()