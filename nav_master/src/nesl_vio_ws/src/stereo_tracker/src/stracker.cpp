/**
 * @file stracker.cpp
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


#include "stracker.h"

int sTracker::n_id = 0;

bool inBorder(const cv::Point2f &pt, int COL, int ROW)
{
    const int BORDER_SIZE = 1;
    int img_x = cvRound(pt.x);
    int img_y = cvRound(pt.y);
    return BORDER_SIZE <= img_x && img_x < COL - BORDER_SIZE && BORDER_SIZE <= img_y && img_y < ROW - BORDER_SIZE;
}

void reduceVector(std::vector<cv::Point2f> &v, std::vector<uchar> status)
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)
        if (status[i])
            v[j++] = v[i];
    v.resize(j);
}

void reduceVector(std::vector<int> &v, std::vector<uchar> status)
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)
        if (status[i])
            v[j++] = v[i];
    v.resize(j);
}

sTracker::sTracker(const rclcpp::NodeOptions & options) 
    : Node("stereo_tracker_node", options)
{
    // Declare parameters with default values
    this->declare_parameter("cam0/intrinsics", std::vector<double>());
    this->declare_parameter("cam1/intrinsics", std::vector<double>());
    this->declare_parameter("cam0/distortion_coeffs", std::vector<double>());
    this->declare_parameter("cam1/distortion_coeffs", std::vector<double>());
    this->declare_parameter("cam0/resolution", std::vector<int64_t>());
    this->declare_parameter("max_cnt", 1000);
    this->declare_parameter("min_dist", 30);
    this->declare_parameter("window_size", 20);
    this->declare_parameter("cam0/distortion_model", std::string("radtan"));

    // Load parameters
    LoadParameters();
    //   Publish feature points to backend
    pub_img = create_publisher<sensor_msgs::msg::PointCloud2>("stracker/feature", rclcpp::QoS(1000));
    pub_match0 = create_publisher<sensor_msgs::msg::Image>("stracker/feature_img0", rclcpp::QoS(1000));
    pub_match1 = create_publisher<sensor_msgs::msg::Image>("stracker/feature_img1", rclcpp::QoS(1000));
}

void sTracker::LoadParameters()
{
    // Get parameters
    // this->get_parameter("cam0/intrinsics", cam0_intrinsics_);
    // this->get_parameter("cam1/intrinsics", cam1_intrinsics_);
    // this->get_parameter("cam0/distortion_coeffs", cam0_dcf_);
    // this->get_parameter("cam1/distortion_coeffs", cam1_dcf_);
    // this->get_parameter("cam0/resolution", resolution);
  // ------------------------------------------------- calibration param -------------------------------------------------------------------
    // 22 uvarc
    // cam0_intrinsics_.push_back(530.4403956737283);
    // cam0_intrinsics_.push_back(530.3287832730098);
    // cam0_intrinsics_.push_back(462.66218617966206);
    // cam0_intrinsics_.push_back(306.84784986700754);
    //   intrinsics: [529.9124501954872, 529.7487469087505, 465.3649269539812, 304.33093794626956]
    
    // // 24 uvarc
    // cam0_intrinsics_.push_back(400.46870296680584);
    // cam0_intrinsics_.push_back(399.8280438194989);
    // cam0_intrinsics_.push_back(318.23823800536445);
    // cam0_intrinsics_.push_back(207.79499381185335);

    // sejong module ( OAK )    
    cam0_intrinsics_.push_back(290.49076700976525);
    cam0_intrinsics_.push_back(289.9287872852799);
    cam0_intrinsics_.push_back(320.77901233205034);
    cam0_intrinsics_.push_back(197.07804158286876);

    // 22 uvarc
    // cam1_intrinsics_.push_back(529.9124501954872);
    // cam1_intrinsics_.push_back(529.7487469087505);
    // cam1_intrinsics_.push_back(465.3649269539812);
    // cam1_intrinsics_.push_back(304.33093794626956);
    
    // // 24 uvarc
    // cam1_intrinsics_.push_back(398.6062112701952);
    // cam1_intrinsics_.push_back(398.1827167648875);
    // cam1_intrinsics_.push_back(313.4200039449731);
    // cam1_intrinsics_.push_back(197.40230790475928);

    // sejong module ( OAK )
    // [289.95598343602455, 289.33239814840863, 314.8752059552797, 195.55184313081833]
    cam1_intrinsics_.push_back(289.95598343602455);
    cam1_intrinsics_.push_back(289.33239814840863);
    cam1_intrinsics_.push_back(314.8752059552797);
    cam1_intrinsics_.push_back(195.55184313081833);

      // left camera distortion coefficients
      // k1, k2, p1, p2
    // 22 uvarc
    // cam0_dcf_.push_back(-0.040773494866236354);
    // cam0_dcf_.push_back(0.004018616035201466);
    // cam0_dcf_.push_back(-0.006043644863372583);
    // cam0_dcf_.push_back(0.0034408866114808154);
    //   distortion_coeffs: [-0.02662004242642796, -0.032204115531101356, 0.03662603699526294,
    //     -0.013329438664260547]
    
    //24 uvarc
    // [0.004162387883323924, -0.05912534665239198, 0.00045275483812041984, -0.0008277582614678251]
    // cam0_dcf_.push_back(0.004162387883323924);
    // cam0_dcf_.push_back(-0.05912534665239198);
    // cam0_dcf_.push_back(0.00045275483812041984);
    // cam0_dcf_.push_back(-0.0008277582614678251);

    // sejong module ( OAK )
    // [-0.27216765964857736, 0.05883895984319612, -0.0005068468517227218, -0.0014280506643544945]
    cam0_dcf_.push_back(-0.27216765964857736);
    cam0_dcf_.push_back(0.05883895984319612);
    cam0_dcf_.push_back(-0.0005068468517227218);
    cam0_dcf_.push_back(-0.0014280506643544945);

    // 22 uvarc
    // right camera distortion coefficients
    // cam1_dcf_.push_back(-0.02662004242642796);
    // cam1_dcf_.push_back(-0.032204115531101356);
    // cam1_dcf_.push_back(0.03662603699526294);
    // cam1_dcf_.push_back(-0.013329438664260547);

    // // 24 uvarc
    // // [0.0016416762170530484, -0.05091348536160439, -2.733643920841276e-06, 0.0002611456976850786]
    // cam1_dcf_.push_back(0.0016416762170530484);
    // cam1_dcf_.push_back(-0.05091348536160439);
    // cam1_dcf_.push_back(-2.733643920841276e-06);
    // cam1_dcf_.push_back(0.0002611456976850786);

    // sejong module ( OAK )
    // [-0.27615008088562976, 0.06283259613208612, 0.000757528759015567, -0.001150864370356647]
    cam1_dcf_.push_back(-0.27615008088562976);
    cam1_dcf_.push_back(0.06283259613208612);
    cam1_dcf_.push_back(0.000757528759015567);
    cam1_dcf_.push_back(-0.001150864370356647);

    std::vector<int64_t> resolution;
    // 22 uvarc
    // resolution.push_back(960);
    // resolution.push_back(600);

    // 24 uvarc
    resolution.push_back(640);
    resolution.push_back(400);
    
    if (resolution.size() == 2) {
        w_img_ = resolution[0];
        h_img_ = resolution[1];
    }
    
    // this->get_parameter("max_cnt", MAX_CNT_);
    // this->get_parameter("min_dist", MIN_DIST_);
    // this->get_parameter("window_size", wsize_);
    // this->get_parameter("cam0/distortion_model", DISTORTION_MODEL_);

    MAX_CNT_ = 500;
    MIN_DIST_ = 20;
    // MIN_DIST_ = 5;
    wsize_ = 20;
    // 22 uvarc
    // DISTORTION_MODEL_ = "equidistant";
    // 24 uvarc
    DISTORTION_MODEL_ = "radtan";

    RCLCPP_INFO(this->get_logger(), "Frontend parameter loading finished !");
    // RCLCPP_INFO(this->get_logger(), "Frontend parameter loading finished !%d", w_img_);
}

// Suyong
// void sTracker::readStereoImage(const cv::Mat &img0_raw, const cv::Mat &img1_raw,
//                      double cur_time){
//     cur_time_ = cur_time;
//     cv::Mat img0; // current left image
//     cv::Mat img1; // current right image

//     // Histogram equalization
//     // using Constrast Limited Adaptive Histogram Equalization
//     cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8,8));
//     clahe->apply(img0_raw, img0);
//     clahe->apply(img1_raw, img1);

//     if (cur_img0_.empty() && cur_img1_.empty()){
//         cur_img0_ = prev_img0_ = img0;
//         cur_img1_ = prev_img1_ = img1;
//     }
//     else {
//         cur_img0_ = img0;
//         cur_img1_ = img1;
//     }

//     cur_pts0_.clear();
//     cur_pts1_.clear();

//     // Temporal & static tracker
//     if (prev_pts0_.size() > 0){
//         // Temporal feature tracker based on left images
//         std::vector<uchar> status0;
//         std::vector<float> err0;
//         cv::calcOpticalFlowPyrLK(prev_img0_, cur_img0_,
//                                  prev_pts0_, cur_pts0_,
//                                  status0, err0, cv::Size(21,21), 3);
//         for (int i = 0; i < int(cur_pts0_.size()); i++)
//             if (status0[i] && !inBorder(cur_pts0_[i], w_img_, h_img_))
//                 status0[i] = 0;
//         reduceVector(prev_pts0_, status0);
//         reduceVector(prev_pts1_, status0);
//         reduceVector(cur_pts0_, status0);
//         reduceVector(cur_pts1_, status0);
//         reduceVector(ids_, status0);
//         reduceVector(track_cnt_, status0);
//         rejectWithF(0);

//         // Static feature tracker based on current images
//         std::vector<uchar> status1;
//         std::vector<float> err1;
//         cv::calcOpticalFlowPyrLK(cur_img0_, cur_img1_,
//                                  cur_pts0_, cur_pts1_,
//                                  status1, err1, cv::Size(21,21), 3);
//         for (int i = 0; i < int(cur_pts1_.size()); i++)
//             if (status1[i] && !inBorder(cur_pts1_[i], w_img_, h_img_))
//                 status1[i] = 0;
//         reduceVector(prev_pts0_, status1);
//         reduceVector(prev_pts1_, status1);
//         reduceVector(cur_pts0_, status1);
//         reduceVector(cur_pts1_, status1);
//         reduceVector(ids_, status1);
//         reduceVector(track_cnt_, status1);
//         rejectWithF(1);
//     }
//     for (auto &n : track_cnt_)
//         n++;

//     setMask();

//     // extract new features if necessary
//     int n_max_cnt = MAX_CNT_ - static_cast<int>(cur_pts0_.size());
//     if (n_max_cnt > 0){
//         if(mask_.empty())
//             std::cout << "mask is empty " << std::endl;
//         if (mask_.type() != CV_8UC1)
//             std::cout << "mask type is wrong " << std::endl;
//         if (mask_.size() != cur_img0_.size())
//             std::cout << "mask size is wrong " << std::endl;
//         // cv::goodFeaturesToTrack(cur_img0, n_pts0,
//         //                         MAX_CNT - cur_pts0.size(),
//         //                         0.01, MIN_DIST, mask);
//         cv::goodFeaturesToTrack(cur_img0_, n_pts0_,
//                                 MAX_CNT_ - cur_pts0_.size(),
//                                 0.001, MIN_DIST_, mask_);

                            
//         // Suyong_For half right
//         // int imgWidth = cur_img0_.cols;  
//         for (size_t i = 0; i < n_pts0_.size(); i++) {
//         if (n_pts0_[i].x > 320) {  // Only keep points in the right half
//             right_pts0_.push_back(n_pts0_[i]);
//             }
//         }   
//         // std::cout << "right_pts: " << right_pts0_.size() << std::endl;

//         // static tracker for new features
//         std::vector<uchar> status;
//         std::vector<float> err;
//         cv::calcOpticalFlowPyrLK(cur_img0_, cur_img1_,
//                                  right_pts0_, n_pts1_,
//                                  status, err, cv::Size(21,21), 3);
//         for (int i = 0; i < int(n_pts1_.size()); i++)
//             if (status[i] && !inBorder(n_pts1_[i], w_img_, h_img_))
//                 status[i] = 0;
//         reduceVector(right_pts0_, status);
//         reduceVector(n_pts0_, status);
//         reduceVector(n_pts1_, status);

//         // Original
//     //     // static tracker for new features
//     //     std::vector<uchar> status;
//     //     std::vector<float> err;
//     //     cv::calcOpticalFlowPyrLK(cur_img0_, cur_img1_,
//     //                             n_pts0_, n_pts1_,
//     //                             status, err, cv::Size(21,21), 3);
//     //     for (int i = 0; i < int(n_pts1_.size()); i++)
//     //        if (status[i] && !inBorder(n_pts1_[i], w_img_, h_img_))
//     //            status[i] = 0;
//     //     reduceVector(n_pts0_, status);
//     //     reduceVector(n_pts1_, status);

//     }
//     else {
//         right_pts0_.clear();
//         n_pts0_.clear();
//         n_pts1_.clear();
//     }
//     addPoints();

//     // update member vars
//     prev_img0_ = cur_img0_;
//     prev_img1_ = cur_img1_;
//     prev_pts0_ = cur_pts0_;
//     prev_pts1_ = cur_pts1_;
//     undistortedPoints();
//     prev_time_ = cur_time_;
// }


// Original
void sTracker::readStereoImage(const cv::Mat &img0_raw, const cv::Mat &img1_raw,
                     double cur_time){
    cur_time_ = cur_time;
    cv::Mat img0; // current left image
    cv::Mat img1; // current right image

    // Histogram equalization
    // using Constrast Limited Adaptive Histogram Equalization
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8,8));
    clahe->apply(img0_raw, img0);
    clahe->apply(img1_raw, img1);

    if (cur_img0_.empty() && cur_img1_.empty()){
        cur_img0_ = prev_img0_ = img0;
        cur_img1_ = prev_img1_ = img1;
    }
    else {
        cur_img0_ = img0;
        cur_img1_ = img1;
    }

    cur_pts0_.clear();
    cur_pts1_.clear();

    // Temporal & static tracker
    if (prev_pts0_.size() > 0){
        // Temporal feature tracker based on left images
        std::vector<uchar> status0;
        std::vector<float> err0;
        cv::calcOpticalFlowPyrLK(prev_img0_, cur_img0_,
                                 prev_pts0_, cur_pts0_,
                                 status0, err0, cv::Size(21,21), 3);
        for (int i = 0; i < int(cur_pts0_.size()); i++)
            if (status0[i] && !inBorder(cur_pts0_[i], w_img_, h_img_))
                status0[i] = 0;
        reduceVector(prev_pts0_, status0);
        reduceVector(prev_pts1_, status0);
        reduceVector(cur_pts0_, status0);
        reduceVector(cur_pts1_, status0);
        reduceVector(ids_, status0);
        reduceVector(track_cnt_, status0);
        rejectWithF(0);

        // Static feature tracker based on current images
        std::vector<uchar> status1;
        std::vector<float> err1;
        cv::calcOpticalFlowPyrLK(cur_img0_, cur_img1_,
                                 cur_pts0_, cur_pts1_,
                                 status1, err1, cv::Size(21,21), 3);
        for (int i = 0; i < int(cur_pts1_.size()); i++)
            if (status1[i] && !inBorder(cur_pts1_[i], w_img_, h_img_))
                status1[i] = 0;
        reduceVector(prev_pts0_, status1);
        reduceVector(prev_pts1_, status1);
        reduceVector(cur_pts0_, status1);
        reduceVector(cur_pts1_, status1);
        reduceVector(ids_, status1);
        reduceVector(track_cnt_, status1);
        rejectWithF(1);
    }
    for (auto &n : track_cnt_)
        n++;

    setMask();

    // extract new features if necessary
    int n_max_cnt = MAX_CNT_ - static_cast<int>(cur_pts0_.size());
    if (n_max_cnt > 0){
        if(mask_.empty())
            std::cout << "mask is empty " << std::endl;
        if (mask_.type() != CV_8UC1)
            std::cout << "mask type is wrong " << std::endl;
        if (mask_.size() != cur_img0_.size())
            std::cout << "mask size is wrong " << std::endl;
        // cv::goodFeaturesToTrack(cur_img0, n_pts0,
        //                         MAX_CNT - cur_pts0.size(),
        //                         0.01, MIN_DIST, mask);
        cv::goodFeaturesToTrack(cur_img0_, n_pts0_,
                                MAX_CNT_ - cur_pts0_.size(),
                                0.001, MIN_DIST_, mask_);
                                

        // static tracker for new features
        std::vector<uchar> status;
        std::vector<float> err;
        cv::calcOpticalFlowPyrLK(cur_img0_, cur_img1_,
                                 n_pts0_, n_pts1_,
                                 status, err, cv::Size(21,21), 3);
        for (int i = 0; i < int(n_pts1_.size()); i++)
            if (status[i] && !inBorder(n_pts1_[i], w_img_, h_img_))
                status[i] = 0;
        reduceVector(n_pts0_, status);
        reduceVector(n_pts1_, status);
    }
    else {
        n_pts0_.clear();
        n_pts1_.clear();
    }
    addPoints();

    // update member vars
    prev_img0_ = cur_img0_;
    prev_img1_ = cur_img1_;
    prev_pts0_ = cur_pts0_;
    prev_pts1_ = cur_pts1_;
    undistortedPoints();
    prev_time_ = cur_time_;
}


void sTracker::readStereoORBImage(const cv::Mat &img0_raw, const cv::Mat &img1_raw,
                     double cur_time){
    cur_time_ = cur_time;
    cv::Mat img0; // current left image
    cv::Mat img1; // current right image

    // Histogram equalization
    // using Constrast Limited Adaptive Histogram Equalization
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8,8));
    clahe->apply(img0_raw, img0);
    clahe->apply(img1_raw, img1);

    if (cur_img0_.empty() && cur_img1_.empty()){
        cur_img0_ = prev_img0_ = img0;
        cur_img1_ = prev_img1_ = img1;
    }
    else {
        cur_img0_ = img0;
        cur_img1_ = img1;
    }

    cur_pts0_.clear();
    cur_pts1_.clear();

    // Temporal & static tracker
    if (prev_pts0_.size() > 0){
        // Temporal feature tracker based on left images
        std::vector<uchar> status0;
        std::vector<float> err0;
        cv::calcOpticalFlowPyrLK(prev_img0_, cur_img0_,
                                 prev_pts0_, cur_pts0_,
                                 status0, err0, cv::Size(21,21), 3);
        for (int i = 0; i < int(cur_pts0_.size()); i++)
            if (status0[i] && !inBorder(cur_pts0_[i], w_img_, h_img_))
                status0[i] = 0;
        reduceVector(prev_pts0_, status0);
        reduceVector(prev_pts1_, status0);
        reduceVector(cur_pts0_, status0);
        reduceVector(cur_pts1_, status0);
        reduceVector(ids_, status0);
        reduceVector(track_cnt_, status0);
        rejectWithF(0);

        // Static feature tracker based on current images
        std::vector<uchar> status1;
        std::vector<float> err1;
        cv::calcOpticalFlowPyrLK(cur_img0_, cur_img1_,
                                 cur_pts0_, cur_pts1_,
                                 status1, err1, cv::Size(21,21), 3);
        for (int i = 0; i < int(cur_pts1_.size()); i++)
            if (status1[i] && !inBorder(cur_pts1_[i], w_img_, h_img_))
                status1[i] = 0;
        reduceVector(prev_pts0_, status1);
        reduceVector(prev_pts1_, status1);
        reduceVector(cur_pts0_, status1);
        reduceVector(cur_pts1_, status1);
        reduceVector(ids_, status1);
        reduceVector(track_cnt_, status1);
        rejectWithF(1);
    }
    for (auto &n : track_cnt_)
        n++;

    setMask();

    // extract new features if necessary
    int n_max_cnt = MAX_CNT_ - static_cast<int>(cur_pts0_.size());
    if (n_max_cnt > 0){
        if(mask_.empty())
            std::cout << "mask is empty " << std::endl;
        if (mask_.type() != CV_8UC1)
            std::cout << "mask type is wrong " << std::endl;
        if (mask_.size() != cur_img0_.size())
            std::cout << "mask size is wrong " << std::endl;

        // Initialize detector and matcher
        cv::Ptr<cv::ORB> orb = cv::ORB::create();
        cv::Ptr<cv::DescriptorMatcher> matcher = 
            cv::DescriptorMatcher::create("BruteForce-Hamming");

        // detect keypoints and compute descriptors
        std::vector<cv::KeyPoint> p0, p1;
        cv::Mat desc0, desc1;
        orb->detectAndCompute(cur_img0_, mask_, p0, desc0);
        orb->detectAndCompute(cur_img1_, mask_, p1, desc1);

        std::vector<cv::DMatch> matches;
        matcher->match(desc0, desc1, matches, cv::Mat());
        
        // Sort matches by score
        std::sort(matches.begin(), matches.end());
        int numGoodMatches = matches.size();
        if(matches.size() > n_max_cnt) {
            numGoodMatches = n_max_cnt;
        }
        matches.erase(matches.begin()+numGoodMatches, matches.end());

        // Extract location of good matches
        n_pts0_.clear();
        n_pts1_.clear();
        for (size_t i = 0; i < matches.size(); i++) {
            n_pts0_.push_back(p0[matches[i].queryIdx].pt);
            n_pts1_.push_back(p1[matches[i].trainIdx].pt);
        }
        // std::cout << "Extract new features " << n_pts0_.size() << std::endl;
        // cv::Mat imMatches;
        // cv::drawMatches(cur_img0_, p0, cur_img1_, p1, matches, imMatches);
        // cv::imshow("ORB matching", imMatches);
        // cv::waitKey();
    }
    else {
        n_pts0_.clear();
        n_pts1_.clear();
    }
    addPoints();

    // update member vars
    prev_img0_ = cur_img0_;
    prev_img1_ = cur_img1_;
    prev_pts0_ = cur_pts0_;
    prev_pts1_ = cur_pts1_;
    undistortedPoints();
    prev_time_ = cur_time_;
}


void sTracker::setMask(){
    mask_ = cv::Mat(h_img_, w_img_, CV_8UC1, cv::Scalar(255));

    // prefer to keep features that are tracked for long time
    // first : left pts, second : right pts
    std::vector<std::pair<int, std::pair<std::pair<cv::Point2f, cv::Point2f>, int>>> cnt_pts_id;
    for (unsigned int i = 0; i < cur_pts0_.size(); i ++){
        cnt_pts_id.push_back(std::make_pair(track_cnt_[i],
                                            std::make_pair(std::make_pair(cur_pts0_[i], cur_pts1_[i]),
                                                           ids_[i])));
    }
    std::sort(cnt_pts_id.begin(), cnt_pts_id.end(),
              [](const std::pair<int, std::pair<std::pair<cv::Point2f, cv::Point2f>, int>> &a,
                 const std::pair<int, std::pair<std::pair<cv::Point2f, cv::Point2f>, int>> &b)
    {
        return a.first > b.first;
    });

    cur_pts0_.clear();
    cur_pts1_.clear();
    ids_.clear();
    track_cnt_.clear();

    for (auto &it : cnt_pts_id){
        if (mask_.at<uchar>(it.second.first.first) == 255){
            cur_pts0_.push_back(it.second.first.first);
            cur_pts1_.push_back(it.second.first.second);
            ids_.push_back(it.second.second);
            track_cnt_.push_back(it.first);
            // filled circle with MIN_DIST
            cv::circle(mask_, it.second.first.first, MIN_DIST_, 0, -1);
        }
    }
    // Set ROI region
    // 0 : not valid region
    // for (unsigned int r = 0; r < 100; r++) {
    //     for (unsigned int c = 0; c < w_img_; c++) {
    //         mask_.at<uchar>(r, c) = 0;
    //     }
    // }
}


// Suyong
// void sTracker::addPoints(){
//     for (auto &p0 : right_pts0_){
//         cur_pts0_.push_back(p0);
//         ids_.push_back(-1);
//         track_cnt_.push_back(1);
//     }
//     for (auto &p1 : n_pts1_){
//         cur_pts1_.push_back(p1);
//     }
// }

// Original
void sTracker::addPoints(){
    for (auto &p0 : n_pts0_){
        cur_pts0_.push_back(p0);
        ids_.push_back(-1);
        track_cnt_.push_back(1);
    }
    for (auto &p1 : n_pts1_){
        cur_pts1_.push_back(p1);
    }
}


bool sTracker::updateID(unsigned int i)
{
    if (i < ids_.size())
    {
        if (ids_[i] == -1)
            ids_[i] = n_id++;
        return true;
    }
    else
        return false;
}

void sTracker::rejectWithF(unsigned int WHICH){
    if (cur_pts0_.size() >= 8){
        std::vector<cv::Point2f> prev_pts, cur_pts;
        double fu, fv, cu, cv;
        if (WHICH == 0){ // left image ransac
            prev_pts = prev_pts0_;
            cur_pts = cur_pts0_;
            fu = cam0_intrinsics_[0];
            fv = cam0_intrinsics_[1];
            cu = cam0_intrinsics_[2];
            cv = cam0_intrinsics_[3];
        }
        else if (WHICH == 1){ // right image ransac
            prev_pts = prev_pts1_;
            cur_pts = cur_pts1_;
            fu = cam1_intrinsics_[0];
            fv = cam1_intrinsics_[1];
            cu = cam1_intrinsics_[2];
            cv = cam1_intrinsics_[3];
        }
        else
            RCLCPP_ERROR(this->get_logger(), "RANSAC enumerator is not valid !");

        std::vector<cv::Point2f> un_prev_pts(prev_pts.size());
        std::vector<cv::Point2f> un_cur_pts(cur_pts.size());
        for (unsigned int i = 0; i < prev_pts.size(); i++){
            Eigen::Vector3d tmp_p;
            liftProjective(Eigen::Vector2d(prev_pts[i].x, prev_pts[i].y),
                           tmp_p, WHICH);
            tmp_p.x() = fu * (tmp_p.x() / tmp_p.z()) + cu;
            tmp_p.y() = fv * (tmp_p.y() / tmp_p.z()) + cv;
            un_prev_pts[i] = cv::Point2f(tmp_p.x(), tmp_p.y());

            liftProjective(Eigen::Vector2d(cur_pts[i].x, cur_pts[i].y),
                           tmp_p, WHICH);
            tmp_p.x() = fu * (tmp_p.x() / tmp_p.z()) + cu;
            tmp_p.y() = fv * (tmp_p.y() / tmp_p.z()) + cv;
            un_cur_pts[i] = cv::Point2f(tmp_p.x(), tmp_p.y());
        }
        std::vector<uchar> status;
        cv::findFundamentalMat(un_prev_pts, un_cur_pts,
                               cv::FM_RANSAC, 1.0, 0.99, status);
        reduceVector(prev_pts0_, status);
        reduceVector(prev_pts1_, status);
        reduceVector(cur_pts0_, status);
        reduceVector(cur_pts1_, status);
        reduceVector(ids_, status);
        reduceVector(track_cnt_, status);

    }
}

void sTracker::liftProjective(const Eigen::Vector2d &p,
                              Eigen::Vector3d &P,
                              unsigned int WHICH) const{
    // Intinrisc parameters
    double inv_K11, inv_K13, inv_K22, inv_K23;
    double fu, fv, cu, cv, k1, k2, k3, k4;
    if (WHICH == 0){
        inv_K11 = 1.0 / cam0_intrinsics_[0];
        inv_K13 = -cam0_intrinsics_[2] / cam0_intrinsics_[0];
        inv_K22 = 1.0 / cam0_intrinsics_[1];
        inv_K23 = -cam0_intrinsics_[3] / cam0_intrinsics_[1];
        k1 = cam0_dcf_[0];
        k2 = cam0_dcf_[1];
        k3 = cam0_dcf_[2];
        k4 = cam0_dcf_[3];
        fu = cam0_intrinsics_[0];
        fv = cam0_intrinsics_[1];
        cu = cam0_intrinsics_[2];
        cv = cam0_intrinsics_[3];
    }
    else if (WHICH == 1){
        inv_K11 = 1.0 / cam1_intrinsics_[0];
        inv_K13 = -cam1_intrinsics_[2] / cam1_intrinsics_[0];
        inv_K22 = 1.0 / cam1_intrinsics_[1];
        inv_K23 = -cam1_intrinsics_[3] / cam1_intrinsics_[1];
        k1 = cam1_dcf_[0];
        k2 = cam1_dcf_[1];
        k3 = cam1_dcf_[2];
        k4 = cam1_dcf_[3];
        fu = cam1_intrinsics_[0];
        fv = cam1_intrinsics_[1];
        cu = cam1_intrinsics_[2];
        cv = cam1_intrinsics_[3];
    }
    else
        RCLCPP_ERROR(this->get_logger(), "RANSAC enumerator is not valid !");

    double mx_d, my_d, mx_u, my_u;
    mx_d = inv_K11 * p(0) + inv_K13;
    my_d = inv_K22 * p(1) + inv_K23;
    
    // std::cout << "[stracker], cam0 distortion:" << cam0_dcf_[0] << "," << cam0_dcf_[1] << "," << cam0_dcf_[2] << "," << cam0_dcf_[3] <<  std::endl;
    // std::cout << "[stracker], cam0 intrinsic:" << cam0_intrinsics_[0] << "," << cam0_intrinsics_[1] << "," << cam0_intrinsics_[2] << "," << cam0_intrinsics_[3] <<  std::endl;

    // std::cout << "[stracker], cam1 distortion:" << cam1_dcf_[0] << "," << cam1_dcf_[1] << "," << cam1_dcf_[2] << "," << cam1_dcf_[3] <<  std::endl;
    // std::cout << "[stracker], cam1 intrinsic:" << cam1_intrinsics_[0] << "," << cam1_intrinsics_[1] << "," << cam1_intrinsics_[2] << "," << cam1_intrinsics_[3] <<  std::endl;

    if (DISTORTION_MODEL_.compare("radtan") == 0) {
        // Recursive distortion model
        int n = 8;
        Eigen::Vector2d d_u;
        distortion(Eigen::Vector2d(mx_d, my_d), d_u,
            Eigen::Vector4d(k1, k2, k3, k4));

        // Approximate value: 
        // subtract delta distortion (d_u) from current estimate
        mx_u = mx_d - d_u(0);
        my_u = my_d - d_u(1);
        for (int i = 1; i < n; ++i){
            distortion(Eigen::Vector2d(mx_u, my_u), d_u,
                Eigen::Vector4d(k1, k2, k3, k4));
            mx_u = mx_d - d_u(0);
            my_u = my_d - d_u(1);
        }
    } else if (DISTORTION_MODEL_.compare("equidistant") == 0) {
        // based on schneith's implementation
        // iteratively solve inverse equidistant model
        double d_d = sqrt(mx_d*mx_d + my_d*my_d);
        double r = d_d;
        double r2, r4, r6, r8, scaling;
        for (int i = 1; i < 20; ++i) {
            r2 = r*r;
            r4 = r2*r2;
            r6 = r4*r2;
            r8 = r4*r4;
            r = d_d / (1 + k1*r2 + k2*r4 + k3*r6 + k4*r8);
        }
        scaling = tan(r) / d_d;
        mx_u = mx_d*scaling;
        my_u = my_d*scaling;

        // // opencv implementation
        // cv::Mat mat(1, 2, CV_32F);
        // mat.at<float>(0, 0) = p(0);
        // mat.at<float>(0, 1) = p(1);
        // mat = mat.reshape(2); // Nx1, 1-channel
        // // Eigen mtx to cv mtx
        // cv::Matx33d camK;
        // camK(0, 0) = fu;
        // camK(0, 1) = 0;
        // camK(0, 2) = cu;
        // camK(1, 0) = 0;
        // camK(1, 1) = fv;
        // camK(1, 2) = cv;
        // camK(2, 0) = 0;
        // camK(2, 1) = 0;
        // camK(2, 2) = 1;
        // cv::Vec4d camD;
        // camD(0) = k1;
        // camD(1) = k2;
        // camD(2) = k3;
        // camD(3) = k4;
        // // Undistort it!
        // // in: pixel coordinate, out: normalized coordinate
        // cv::fisheye::undistortPoints(mat, mat, camK, camD);
        // // Constrcut our return vector
        // mx_u = mat.at<float>(0, 0);
        // my_u = mat.at<float>(0, 1);

    } else {
        RCLCPP_ERROR(this->get_logger(), "Please set appropriate distortion model !");
    }
    P << mx_u, my_u, 1.0;
}

void sTracker::distortion(const Eigen::Vector2d& p_u,
                          Eigen::Vector2d& d_u,
                          const Eigen::Vector4d& dist_coeff) const{
    double k1, k2, p1, p2;
    k1 = dist_coeff(0);
    k2 = dist_coeff(1);
    p1 = dist_coeff(2);
    p2 = dist_coeff(3);

    double mx2_u, my2_u, mxy_u, rho2_u, rad_dist_u;

    mx2_u = p_u(0) * p_u(0);
    my2_u = p_u(1) * p_u(1);
    mxy_u = p_u(0) * p_u(1);
    rho2_u = mx2_u + my2_u;
    rad_dist_u = k1 * rho2_u + k2 * rho2_u * rho2_u;
    d_u << p_u(0) * rad_dist_u + 2.0 * p1 * mxy_u + p2 * (rho2_u + 2.0 * mx2_u),
           p_u(1) * rad_dist_u + 2.0 * p2 * mxy_u + p1 * (rho2_u + 2.0 * my2_u);
}

void sTracker::undistortedPoints(){
    cur_un_pts0_.clear();
    cur_un_pts1_.clear();
    cur_un_pts_map_.clear();
    for (unsigned int i = 0; i < cur_pts0_.size(); i++)
    {
        Eigen::Vector2d a0(cur_pts0_[i].x, cur_pts0_[i].y);
        Eigen::Vector3d b0;
        liftProjective(a0, b0, 0);
        cur_un_pts0_.push_back(cv::Point2f(b0.x() / b0.z(), b0.y() / b0.z()));
        cur_un_pts_map_.insert(std::make_pair(ids_[i], cv::Point2f(b0.x() / b0.z(), b0.y() / b0.z())));

        Eigen::Vector2d a1(cur_pts1_[i].x, cur_pts1_[i].y);
        Eigen::Vector3d b1;
        liftProjective(a1, b1, 1);
        cur_un_pts1_.push_back(cv::Point2f(b1.x() / b1.z(), b1.y() / b1.z()));
    }

    // caculate points velocity (left image)
    if (!prev_un_pts_map_.empty())
    {
        double dt = cur_time_ - prev_time_;
        pts_velocity_.clear();
        for (unsigned int i = 0; i < cur_un_pts0_.size(); i++)
        {
            if (ids_[i] != -1)
            {
                std::map<int, cv::Point2f>::iterator it;
                it = prev_un_pts_map_.find(ids_[i]);
                if (it != prev_un_pts_map_.end())
                {
                    double v_x = (cur_un_pts0_[i].x - it->second.x) / dt;
                    double v_y = (cur_un_pts0_[i].y - it->second.y) / dt;
                    pts_velocity_.push_back(cv::Point2f(v_x, v_y));
                }
                else
                    pts_velocity_.push_back(cv::Point2f(0, 0));
            }
            else
            {
                pts_velocity_.push_back(cv::Point2f(0, 0));
            }
        }
    }
    else
    {
        for (unsigned int i = 0; i < cur_pts0_.size(); i++)
        {
            pts_velocity_.push_back(cv::Point2f(0, 0));
        }
    }
    prev_un_pts_map_ = cur_un_pts_map_;
}




