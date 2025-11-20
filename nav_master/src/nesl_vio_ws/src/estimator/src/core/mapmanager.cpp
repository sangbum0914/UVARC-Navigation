/**
 * @file mapmanager.cpp
 * @author Jaehyung Jung (lastflowers@snu.ac.kr)
 * @brief Feature track manager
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

#include "mapmanager.h"

MapManager::MapManager()
{
  frame_id_ = 1;
  isStatic_ = false;
}

void MapManager::LoadParameters(rclcpp::Node::SharedPtr node_){
  // MSCKF params
  auto msckf_node = std::dynamic_pointer_cast<MSCKF>(node_);

  MIN_SLW_ = msckf_node->MIN_SLW_;
  MAX_SLW_ = msckf_node->MAX_SLW_;

  thr_zupt_ = msckf_node->declare_parameter<double>("thr_zupt", 0.7);


  // ------------------------------------------------- calibration param -------------------------------------------------------------------
  fps_ = msckf_node->declare_parameter<double>("fps", 20.0);

  std::vector<double> cam0_intrinsics;
  // 22 uvarc exp
  // cam0_intrinsics.push_back(530.4403956737283);
  // cam0_intrinsics.push_back(530.3287832730098);
  // cam0_intrinsics.push_back(462.66218617966206);
  // cam0_intrinsics.push_back(306.84784986700754);
  
  // // 24 uvarc exp
  // cam0_intrinsics.push_back(400.46870296680584);
  // cam0_intrinsics.push_back(399.8280438194989);
  // cam0_intrinsics.push_back(318.23823800536445);
  // cam0_intrinsics.push_back(207.79499381185335);

  // sejong module ( OAK )
  // [290.49076700976525, 289.9287872852799, 320.77901233205034, 197.07804158286876]
  cam0_intrinsics.push_back(290.49076700976525);
  cam0_intrinsics.push_back(289.9287872852799);
  cam0_intrinsics.push_back(320.77901233205034);
  cam0_intrinsics.push_back(197.07804158286876);
  

  
  // msckf_node->get_parameter("estimator_node/cam0/intrinsics", cam0_intrinsics);

  fu_ = cam0_intrinsics[0];
  fv_ = cam0_intrinsics[1];
  
  RCLCPP_INFO(node_->get_logger(), "mapmanager load complete");

}

void MapManager::AddFeatures
(sensor_msgs::msg::PointCloud2::SharedPtr img_msg){

  double mean_of = 0.0;
    
  size_t num_points = img_msg->row_step / img_msg->point_step;
  unsigned int temp_left_num = 0.5 * num_points;

  // pcl_data
  const uint8_t* data_ptr = img_msg->data.data();

  for (unsigned int i = 0; i < temp_left_num; i++) {
      int feature_id;
      memcpy(&feature_id, data_ptr + i * img_msg->point_step + 12, sizeof(int));
      
      float xl, yl;
      memcpy(&xl, data_ptr + i * img_msg->point_step + 0, sizeof(float));
      memcpy(&yl, data_ptr + i * img_msg->point_step + 4, sizeof(float));
      
      float v_x, v_y;
      memcpy(&v_x, data_ptr + i * img_msg->point_step + 24, sizeof(float));
      memcpy(&v_y, data_ptr + i * img_msg->point_step + 28, sizeof(float));

      float xr, yr;
      memcpy(&xr, data_ptr + i * img_msg->point_step + 32, sizeof(float));
      memcpy(&yr, data_ptr + i * img_msg->point_step + 36, sizeof(float));

      V4d temp_pts;
      temp_pts << xl, yl, xr, yr;

      std::pair<int, V4d> temp_pair;
      temp_pair = std::make_pair(frame_id_, temp_pts);
      MapServer_[feature_id].emplace_back(temp_pair);

      V2d of;
      of << v_x, v_y;
      mean_of += of.norm();
  }


  mean_of /= num_points;
  // std::cout << "addfeats: " << "thr_zupt: " << thr_zupt_ << "fps: " << fps_  << "fu_: " << fu_  << "fu_: " << fv_ << std::endl;

  if (mean_of < thr_zupt_ * (fps_ / (fu_ + fv_)) && frame_id_ > 1) {
      isStatic_ = true;
  } else {
      isStatic_ = false;
  }

}

bool MapManager::isdeadTracks(){
  bool update_flag = false;
  std::vector<int> removed_ids;
  for (auto &track : MapServer_){
    int feature_id = track.first;
    // Erase garbage tracks
    // tracking failed && less than MinSLW
    if (track.second.size() < MIN_SLW_ &&
        track.second.back().first == frame_id_-1){
      removed_ids.push_back(feature_id);
      continue;
    }

    // 1st criteria for deadTracks
    // tracking failed after MinSLW
    if (track.second.back().first == frame_id_-1 &&
        track.second.size() >= MIN_SLW_ &&
        track.second.size() <= MAX_SLW_){
      // add to deadTracks
      auto temp_track = MapServer_.find(feature_id);
      deadTracks_.insert
          (std::pair<int, std::vector<std::pair<int, V4d>>>
           (temp_track->first, temp_track->second));

      // remove from MapServer_
      removed_ids.push_back(feature_id);

      update_flag = true;
      continue;
    }

    // 2nd critera for deadTracks
    // keep tracking but
    // track length exceeds MaxSLW
    if (track.second.back().first == frame_id_ &&
        track.second.size() == MAX_SLW_+1){
//      std::cout << track.first  << ", " << track.second.size() << std::endl;
      // add to deadTracks
      auto temp_track_ = MapServer_.find(feature_id);

      // #TODO : handling continued track
      // but now just remove the latest one
      temp_track_->second.pop_back();
      deadTracks_.insert
          (std::pair<int, std::vector<std::pair<int, V4d>>>
           (temp_track_->first, temp_track_->second));

      // remove from MapServer_
      removed_ids.push_back(feature_id);

      update_flag = true;
    }
  }

  // Removing deadTracks from MapServer_
  for (int i = 0; i < removed_ids.size(); i++){
    MapServer_.erase(removed_ids[i]);
  }

  return update_flag;
}
