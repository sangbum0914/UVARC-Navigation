/**
 * @file stracker_node.cpp
 * @author Jaehyung Jung (lastflowers@snu.ac.kr)
 * @brief Feature tracking node for streo images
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

// #include <ros/ros.h>
#include <fstream>

#include "stracker.h"

// sTracker stracker;

// ros::Publisher pub_match0, pub_match1;
// ros::Publisher pub_img;


double first_image_time;
bool first_image_flag = true;
double last_image_time = 0;
bool init_pub = 0;
double total_time = 0;

// Tmp: save execution time
std::ofstream time_fileOut;

// void stereo_callback(const sensor_msgs::ImageConstPtr& cam0_img,
//                      const sensor_msgs::ImageConstPtr& cam1_img){
void stereo_callback(const std::shared_ptr<sTracker>& tracker,
                     const sensor_msgs::msg::Image::ConstSharedPtr cam0_img,
                     const sensor_msgs::msg::Image::ConstSharedPtr cam1_img)
{
    // std::cout << "------------------------ stereo callback-----------------" << std::endl;
    if (fabs(rclcpp::Time(cam0_img->header.stamp).seconds() - rclcpp::Time(cam1_img->header.stamp).seconds()) > 1e-3) {
        RCLCPP_WARN(rclcpp::get_logger("stereo_callback"), "Left and Right images are not synchronized!");
    }

    if (first_image_flag) {
        first_image_flag = false;
        first_image_time = rclcpp::Time(cam0_img->header.stamp).seconds();
        last_image_time = rclcpp::Time(cam0_img->header.stamp).seconds();
        return;
    }


    // detect unstable camera stream
    if (rclcpp::Time(cam0_img->header.stamp).seconds() - last_image_time > 1.0
            || rclcpp::Time(cam0_img->header.stamp).seconds() < last_image_time) {
        RCLCPP_WARN(rclcpp::get_logger("stereo_callback"), "Image discontinue! reset the feature tracker!");
        first_image_flag = true;
        last_image_time = 0;
        return;
    }
    last_image_time = rclcpp::Time(cam0_img->header.stamp).seconds();

    // to opencv data structure
    // ros::Time start_time = ros::Time::now();

    auto start_time = rclcpp::Clock().now();

    cv_bridge::CvImageConstPtr ptr0;
    cv_bridge::CvImageConstPtr ptr1;

    ptr0 = cv_bridge::toCvCopy(cam0_img,
                              sensor_msgs::image_encodings::MONO8);
    ptr1 = cv_bridge::toCvCopy(cam1_img,
                              sensor_msgs::image_encodings::MONO8);

    cv::Mat show_img0 = ptr0->image;
    cv::Mat show_img1 = ptr1->image;

    tracker->readStereoImage(ptr0->image.rowRange(0, tracker->h_img_),
                             ptr1->image.rowRange(0, tracker->h_img_),
                             rclcpp::Time(cam0_img->header.stamp).seconds());
    // update feature id
    for (unsigned int i = 0;; i++){
        bool completed = false;
        completed |= tracker->updateID(i);
        if (!completed)
            break;
    }

    double img_processing_time = (rclcpp::Clock().now() - start_time).seconds();

    start_time = rclcpp::Clock().now();
    auto feature_points = std::make_shared<sensor_msgs::msg::PointCloud2>();
    feature_points->header = cam0_img->header;
    feature_points->header.frame_id = "world";
    
    std::vector<sensor_msgs::msg::PointField> fields;    
        
    sensor_msgs::msg::PointField field_x;
    field_x.name = "x";
    field_x.offset = 0;
    field_x.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_x.count = 1;
    fields.push_back(field_x);

    // Create and initialize a PointField for 'y'
    sensor_msgs::msg::PointField field_y;
    field_y.name = "y";
    field_y.offset = 4;
    field_y.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_y.count = 1;
    fields.push_back(field_y);

    // Create and initialize a PointField for 'z'
    sensor_msgs::msg::PointField field_z;
    field_z.name = "z";
    field_z.offset = 8;
    field_z.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_z.count = 1;
    fields.push_back(field_z);

    // Create and initialize a PointField for 'id'
    sensor_msgs::msg::PointField field_id;
    field_id.name = "id";
    field_id.offset = 12;
    field_id.datatype = sensor_msgs::msg::PointField::INT32;
    field_id.count = 1;
    fields.push_back(field_id);

    // Create and initialize a PointField for 'u'
    sensor_msgs::msg::PointField field_u;
    field_u.name = "u";
    field_u.offset = 16;
    field_u.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_u.count = 1;
    fields.push_back(field_u);

    // Create and initialize a PointField for 'v'
    sensor_msgs::msg::PointField field_v;
    field_v.name = "v";
    field_v.offset = 20;
    field_v.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_v.count = 1;
    fields.push_back(field_v);

    // Create and initialize a PointField for 'velocity_x'
    sensor_msgs::msg::PointField field_velocity_x;
    field_velocity_x.name = "velocity_x";
    field_velocity_x.offset = 24;
    field_velocity_x.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_velocity_x.count = 1;
    fields.push_back(field_velocity_x);

    // Create and initialize a PointField for 'velocity_y'
    sensor_msgs::msg::PointField field_velocity_y;
    field_velocity_y.name = "velocity_y";
    field_velocity_y.offset = 28;
    field_velocity_y.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_velocity_y.count = 1;
    fields.push_back(field_velocity_y);

    // Create and initialize a PointField for 'x_r'
    sensor_msgs::msg::PointField field_x_r;
    field_x_r.name = "x_r";
    field_x_r.offset = 32;
    field_x_r.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_x_r.count = 1;
    fields.push_back(field_x_r);

    // Create and initialize a PointField for 'y_r'
    sensor_msgs::msg::PointField field_y_r;
    field_y_r.name = "y_r";
    field_y_r.offset = 36;
    field_y_r.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_y_r.count = 1;
    fields.push_back(field_y_r);

    // Create and initialize a PointField for 'z_r'
    sensor_msgs::msg::PointField field_z_r;
    field_z_r.name = "z_r";
    field_z_r.offset = 40;
    field_z_r.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_z_r.count = 1;
    fields.push_back(field_z_r);
        
           
    feature_points->fields = fields;

    std::vector<float> x_of_point;
    std::vector<float> y_of_point;
    std::vector<float> z_of_point;
    std::vector<int> id_of_point;
    std::vector<float> u_of_point;
    std::vector<float> v_of_point;
    std::vector<float> velocity_x_of_point;
    std::vector<float> velocity_y_of_point;
    std::vector<float> x_of_point_r;
    std::vector<float> y_of_point_r;
    std::vector<float> z_of_point_r;

    auto &un_pts0 = tracker->cur_un_pts0_;
    auto &cur_pts = tracker->cur_pts0_;
    auto &ids = tracker->ids_;
    auto &pts_velocity = tracker->pts_velocity_;
    for (unsigned int j = 0; j < ids.size(); j++)
    {
        if (tracker->track_cnt_[j] > 1)
        {
            int p_id = ids[j];
            x_of_point.push_back(un_pts0[j].x);
            y_of_point.push_back(un_pts0[j].y);
            z_of_point.push_back(1);
            id_of_point.push_back(p_id);
            u_of_point.push_back(cur_pts[j].x);
            v_of_point.push_back(cur_pts[j].y);
            velocity_x_of_point.push_back(pts_velocity[j].x);
            velocity_y_of_point.push_back(pts_velocity[j].y);
        }
    }

    size_t num_points = x_of_point.size();

    feature_points->point_step = 44; // 4 byte * 11 fields
    feature_points->row_step = feature_points->point_step * num_points;
    feature_points->data.resize(feature_points->row_step);

    // right undistorted feature points
    // stack them after left ones
    auto &un_pts1 = tracker->cur_un_pts1_;
    for (unsigned int j = 0; j < ids.size(); j++)
    {
        if (tracker->track_cnt_[j] > 1)
        {
            x_of_point_r.push_back(un_pts1[j].x);
            y_of_point_r.push_back(un_pts1[j].y);
            z_of_point_r.push_back(1);
        }
    }


    if (x_of_point.size() != num_points ||
        y_of_point.size() != num_points ||
        z_of_point.size() != num_points ||
        id_of_point.size() != num_points ||
        velocity_x_of_point.size() != num_points ||
        velocity_y_of_point.size() != num_points ||
        x_of_point_r.size() != num_points ||
        y_of_point_r.size() != num_points ||
        z_of_point_r.size() != num_points) {
        RCLCPP_ERROR(tracker->get_logger(), "Mismatch in vector sizes!");
        return;
    }

    size_t offset = 0;
    for (size_t i = 0; i < num_points; ++i) {
        memcpy(&feature_points->data[offset], &x_of_point[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &y_of_point[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &z_of_point[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &id_of_point[i], sizeof(int));
        offset += sizeof(int);
        memcpy(&feature_points->data[offset], &u_of_point[i], sizeof(int));
        offset += sizeof(int);
        memcpy(&feature_points->data[offset], &v_of_point[i], sizeof(int));
        offset += sizeof(int);
        memcpy(&feature_points->data[offset], &velocity_x_of_point[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &velocity_y_of_point[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &x_of_point_r[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &y_of_point_r[i], sizeof(float));
        offset += sizeof(float);
        memcpy(&feature_points->data[offset], &z_of_point_r[i], sizeof(float));
        offset += sizeof(float);
    }

    // skip the first image; since no optical speed on frist image
    if (!init_pub)
    {
        init_pub = 1;
    }
    else
    {
        tracker->pub_img->publish(*feature_points);
    }

    double feature_processing_time = (rclcpp::Clock().now() - start_time).seconds();
    
    // draw left and right image with feature
    start_time = rclcpp::Clock().now();
    ptr0 = cv_bridge::cvtColor(ptr0, sensor_msgs::image_encodings::BGR8);
    ptr1 = cv_bridge::cvtColor(ptr1, sensor_msgs::image_encodings::BGR8);
    cv::Mat stereo_img0 = ptr0->image;
    cv::Mat stereo_img1 = ptr1->image;
    cv::Mat tmp_img0 = stereo_img0.rowRange(0, tracker->h_img_);
    cv::Mat tmp_img1 = stereo_img1.rowRange(0, tracker->h_img_);
    cv::cvtColor(show_img0, tmp_img0, CV_GRAY2RGB);
    cv::cvtColor(show_img1, tmp_img1, CV_GRAY2RGB);
    for (unsigned int j = 0; j < tracker->cur_pts0_.size(); j ++){
        double len = std::min(1.0, 1.0 * tracker->track_cnt_[j] / tracker->wsize_);
        cv::circle(tmp_img0, tracker->cur_pts0_[j], 5, cv::Scalar(255*(1 - len), 255 * len, 0), -1);
        cv::circle(tmp_img1, tracker->cur_pts1_[j], 5, cv::Scalar(255*(1 - len), 255 * len, 0), -1);
    }
    double draw_processing_time = (rclcpp::Clock().now() - start_time).seconds();

    // only for visualization
    tracker->pub_match0->publish(*ptr0->toImageMsg());
    tracker->pub_match1->publish(*ptr1->toImageMsg());

    total_time += img_processing_time + feature_processing_time;
    // std::cout << img_processing_time << ", " <<
    //                feature_processing_time << ", " <<
    //                draw_processing_time << std::endl;
                   
    // Save execution time
    double time_i = img_processing_time + feature_processing_time;
    time_fileOut.precision(6);
    time_fileOut << time_i << std::endl;
}


void img_callback(const sensor_msgs::msg::Image::SharedPtr img_msg) {
  std::cout << "image callback" << std::endl;
}

void img_r_callback(const sensor_msgs::msg::Image::SharedPtr img_msg) {
  std::cout << "image_r callback" << std::endl;
}

typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image> MySyncPolicy;

int main(int argc, char **argv)
{
    time_fileOut.open("/home/nesl/Desktop/stracker_node_time.txt");
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto tracker = std::make_shared<sTracker>(options);

    // auto sub_img = tracker->create_subscription<sensor_msgs::msg::Image>(
    // "left_img", rclcpp::QoS(rclcpp::KeepLast(2000)), img_callback);

    // auto sub_img_r = tracker->create_subscription<sensor_msgs::msg::Image>(
    // "right_img", rclcpp::QoS(rclcpp::KeepLast(2000)), img_r_callback);

    message_filters::Subscriber<sensor_msgs::msg::Image> cam0_sub(tracker.get(), "left_img");
    message_filters::Subscriber<sensor_msgs::msg::Image> cam1_sub(tracker.get(), "right_img");

    // message_filters::Subscriber<sensor_msgs::msg::Image> cam0_sub(tracker.get(), "/left/image_rect");
    // message_filters::Subscriber<sensor_msgs::msg::Image> cam1_sub(tracker.get(), "/right/image_rect");
    // std::cout << "------------------------ stereo tracker spin-----------------" << std::endl;

    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(100), cam0_sub, cam1_sub);

    // message_filters::TimeSynchronizer<sensor_msgs::msg::Image, sensor_msgs::msg::Image>stereo_sub(cam0_sub, cam1_sub, 10);
    // std::cout << "------------------------ stereo tracker spin-----------------" << std::endl;
    sync.registerCallback(std::bind(&stereo_callback, tracker, std::placeholders::_1, std::placeholders::_2));

    // stereo_sub.registerCallback(std::bind(&stereo_callback, tracker, std::placeholders::_1, std::placeholders::_2));

    // auto sub_img = node->create_subscription<sensor_msgs::msg::Image>("/left_img", rclcpp::QoS(rclcpp::KeepLast(100)), GPS_callback);

    rclcpp::spin(tracker);
    rclcpp::shutdown();
    time_fileOut.close();

    return 0;
}
