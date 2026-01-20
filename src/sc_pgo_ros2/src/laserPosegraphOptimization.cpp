// ============================================
// SC-PGO ROS2 - Laser Pose Graph Optimization
// Ported from: SC-PGO/src/laserPosegraphOptimization.cpp
// ============================================

#include <fstream>
#include <cmath>
#include <vector>
#include <mutex>
#include <queue>
#include <thread>
#include <iostream>
#include <string>
#include <optional>
#include <iomanip>
#include <memory>
#include <chrono>

// PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>


// ROS2
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

// TF2
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

// Eigen
#include <Eigen/Dense>

// GTSAM
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/ISAM2.h>

// Local headers
#include "sc_pgo_ros2/common.hpp"
#include "sc_pgo_ros2/tic_toc.hpp"
#include "sc_pgo_ros2/Scancontext.hpp"

using namespace gtsam;
using std::cout;
using std::endl;

class LaserPGO : public rclcpp::Node
{
public:
    LaserPGO() : Node("laser_pgo_node")
    {
        // Initialize
        initializeParameters();
        initializeGTSAM();
        initializePublishersSubscribers();
        
        // Start processing threads
        startThreads();
        
        RCLCPP_INFO(this->get_logger(), "SC-PGO Node Initialized");
        RCLCPP_INFO(this->get_logger(), "Keyframe gap: %.2f m, %.2f deg", 
                    keyframe_meter_gap_, keyframe_deg_gap_);
        RCLCPP_INFO(this->get_logger(), "SC threshold: %.2f, max radius: %.2f", 
                    sc_dist_thres_, sc_max_radius_);
    }

    ~LaserPGO()
    {
        // Signal threads to stop
        running_ = false;
        
        // Wait for threads to finish
        if (thread_pg_.joinable()) thread_pg_.join();
        if (thread_lcd_.joinable()) thread_lcd_.join();
        if (thread_icp_.joinable()) thread_icp_.join();
        if (thread_isam_.joinable()) thread_isam_.join();
        if (thread_viz_map_.joinable()) thread_viz_map_.join();
        if (thread_viz_path_.joinable()) thread_viz_path_.join();
        
        // Clean up ISAM
        delete isam_;
        
        // Close file streams
        if (pg_time_save_stream_.is_open()) {
            pg_time_save_stream_.close();
        }
        
        RCLCPP_INFO(this->get_logger(), "SC-PGO Node Shutdown");
    }

private:
    // ============================================
    // Initialization Functions
    // ============================================
    
    void initializeParameters()
    {
        // Declare and get parameters
        this->declare_parameter<std::string>("save_directory", "/tmp/sc_pgo/");
        this->declare_parameter<double>("keyframe_meter_gap", 1.0);
        this->declare_parameter<double>("keyframe_deg_gap", 10.0);
        this->declare_parameter<double>("sc_dist_thres", 0.25);
        this->declare_parameter<double>("sc_max_radius", 80.0);
        this->declare_parameter<double>("voxel_filter_size", 0.4);
        this->declare_parameter<double>("map_viz_filter_size", 0.2);
        this->declare_parameter<double>("loop_closure_frequency", 1.0);
        this->declare_parameter<double>("viz_map_frequency", 0.1);
        this->declare_parameter<int>("history_keyframe_search_num", 25);
        this->declare_parameter<double>("loop_fitness_score_threshold", 0.3);
        this->declare_parameter<std::string>("map_frame", "map");
        this->declare_parameter<std::string>("odom_frame", "odom");
        this->declare_parameter<std::string>("base_frame", "body");
        
        save_directory_ = this->get_parameter("save_directory").as_string();
        keyframe_meter_gap_ = this->get_parameter("keyframe_meter_gap").as_double();
        keyframe_deg_gap_ = this->get_parameter("keyframe_deg_gap").as_double();
        sc_dist_thres_ = this->get_parameter("sc_dist_thres").as_double();
        sc_max_radius_ = this->get_parameter("sc_max_radius").as_double();
        voxel_filter_size_ = this->get_parameter("voxel_filter_size").as_double();
        map_viz_filter_size_ = this->get_parameter("map_viz_filter_size").as_double();
        loop_closure_frequency_ = this->get_parameter("loop_closure_frequency").as_double();
        viz_map_frequency_ = this->get_parameter("viz_map_frequency").as_double();
        history_keyframe_search_num_ = this->get_parameter("history_keyframe_search_num").as_int();
        loop_fitness_score_threshold_ = this->get_parameter("loop_fitness_score_threshold").as_double();
        map_frame_ = this->get_parameter("map_frame").as_string();
        odom_frame_ = this->get_parameter("odom_frame").as_string();
        base_frame_ = this->get_parameter("base_frame").as_string();
        
        // Convert degree to radian
        keyframe_rad_gap_ = deg2rad(keyframe_deg_gap_);
        
        // Setup file paths
        pg_kitti_format_path_ = save_directory_ + "optimized_poses.txt";
        odom_kitti_format_path_ = save_directory_ + "odom_poses.txt";
        pg_scans_directory_ = save_directory_ + "Scans/";
        
        // Create directories
        std::system(("mkdir -p " + save_directory_).c_str());
        std::system(("mkdir -p " + pg_scans_directory_).c_str());
        
        // Open time save stream
        pg_time_save_stream_.open(save_directory_ + "times.txt", std::fstream::out);
        pg_time_save_stream_.precision(std::numeric_limits<double>::max_digits10);
        
        // Initialize voxel filters
        down_size_filter_sc_.setLeafSize(voxel_filter_size_, voxel_filter_size_, voxel_filter_size_);
        down_size_filter_icp_.setLeafSize(voxel_filter_size_, voxel_filter_size_, voxel_filter_size_);
        down_size_filter_map_.setLeafSize(map_viz_filter_size_, map_viz_filter_size_, map_viz_filter_size_);
        
        // Configure Scan Context manager
        sc_manager_.setSCdistThres(sc_dist_thres_);
        sc_manager_.setMaximumRadius(sc_max_radius_);
    }

    void initializeGTSAM()
    {
        // ISAM2 parameters
        ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.01;
        parameters.relinearizeSkip = 1;
        isam_ = new ISAM2(parameters);
        
        // Noise models
        Vector6 odom_noise_vec;
        odom_noise_vec << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4;
        odom_noise_ = noiseModel::Diagonal::Variances(odom_noise_vec);
        
        Vector6 prior_noise_vec;
        prior_noise_vec << 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2;
        prior_noise_ = noiseModel::Diagonal::Variances(prior_noise_vec);
        
        double loop_noise_score = 0.5;
        Vector6 loop_noise_vec;
        loop_noise_vec << loop_noise_score, loop_noise_score, loop_noise_score,
                          loop_noise_score, loop_noise_score, loop_noise_score;
        robust_loop_noise_ = noiseModel::Robust::Create(
            noiseModel::mEstimator::Cauchy::Create(1),
            noiseModel::Diagonal::Variances(loop_noise_vec));
    }

    void initializePublishersSubscribers()
    {
        // Subscribers
        sub_laser_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered_body", rclcpp::SensorDataQoS(),
            std::bind(&LaserPGO::laserCloudHandler, this, std::placeholders::_1));
        
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/Odometry", rclcpp::SensorDataQoS(),
            std::bind(&LaserPGO::odomHandler, this, std::placeholders::_1));
        
        // Publishers
        pub_odom_aft_pgo_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/aft_pgo_odom", 100);
        pub_path_aft_pgo_ = this->create_publisher<nav_msgs::msg::Path>(
            "/aft_pgo_path", 100);
        pub_map_aft_pgo_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/aft_pgo_map", 1);
        pub_loop_scan_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/loop_scan_local", 100);
        pub_loop_submap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/loop_submap_local", 100);
        pub_loop_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/loop_markers", 10);
        
        // TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    void startThreads()
    {
        running_ = true;
        thread_pg_ = std::thread(&LaserPGO::processPoseGraph, this);
        thread_lcd_ = std::thread(&LaserPGO::processLoopClosureDetection, this);
        thread_icp_ = std::thread(&LaserPGO::processICP, this);
        thread_isam_ = std::thread(&LaserPGO::processISAM, this);
        thread_viz_map_ = std::thread(&LaserPGO::processVizMap, this);
        thread_viz_path_ = std::thread(&LaserPGO::processVizPath, this);
    }

    // ============================================
    // Callback Functions
    // ============================================
    
    void odomHandler(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mtx_buf_);
        odom_buf_.push(msg);
    }

    void laserCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mtx_buf_);
        cloud_buf_.push(msg);
    }

    // ============================================
    // Utility Functions
    // ============================================
    
    double toSec(const builtin_interfaces::msg::Time& stamp)
    {
        return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
    }

    std::string padZeros(int val, int num_digits = 6)
    {
        std::ostringstream out;
        out << std::internal << std::setfill('0') << std::setw(num_digits) << val;
        return out.str();
    }

    Pose6D getOdom(const nav_msgs::msg::Odometry::ConstSharedPtr& odom)
    {
        Pose6D pose;
        pose.x = odom->pose.pose.position.x;
        pose.y = odom->pose.pose.position.y;
        pose.z = odom->pose.pose.position.z;
        
        tf2::Quaternion q(
            odom->pose.pose.orientation.x,
            odom->pose.pose.orientation.y,
            odom->pose.pose.orientation.z,
            odom->pose.pose.orientation.w);
        tf2::Matrix3x3(q).getRPY(pose.roll, pose.pitch, pose.yaw);
        
        return pose;
    }

    gtsam::Pose3 pose6DToGtsamPose3(const Pose6D& p)
    {
        return gtsam::Pose3(
            gtsam::Rot3::RzRyRx(p.roll, p.pitch, p.yaw),
            gtsam::Point3(p.x, p.y, p.z));
    }

    Pose6D gtsamPose3ToPose6D(const gtsam::Pose3& p)
    {
        Pose6D pose;
        pose.x = p.translation().x();
        pose.y = p.translation().y();
        pose.z = p.translation().z();
        pose.roll = p.rotation().roll();
        pose.pitch = p.rotation().pitch();
        pose.yaw = p.rotation().yaw();
        return pose;
    }

    Pose6D diffTransformation(const Pose6D& p1, const Pose6D& p2)
    {
        Eigen::Affine3f T1 = pcl::getTransformation(p1.x, p1.y, p1.z, p1.roll, p1.pitch, p1.yaw);
        Eigen::Affine3f T2 = pcl::getTransformation(p2.x, p2.y, p2.z, p2.roll, p2.pitch, p2.yaw);
        Eigen::Matrix4f delta_T = T1.matrix().inverse() * T2.matrix();
        
        Eigen::Affine3f delta;
        delta.matrix() = delta_T;
        
        float dx, dy, dz, droll, dpitch, dyaw;
        pcl::getTranslationAndEulerAngles(delta, dx, dy, dz, droll, dpitch, dyaw);
        
        return Pose6D{
            static_cast<double>(std::abs(dx)),
            static_cast<double>(std::abs(dy)),
            static_cast<double>(std::abs(dz)),
            static_cast<double>(std::abs(droll)),
            static_cast<double>(std::abs(dpitch)),
            static_cast<double>(std::abs(dyaw))
        };
    }

    pcl::PointCloud<PointType>::Ptr transformPointCloud(
        const pcl::PointCloud<PointType>::Ptr& cloud_in,
        const Pose6D& pose)
    {
        pcl::PointCloud<PointType>::Ptr cloud_out(new pcl::PointCloud<PointType>());
        
        Eigen::Affine3f transform = pcl::getTransformation(
            pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw);
        
        pcl::transformPointCloud(*cloud_in, *cloud_out, transform);
        return cloud_out;
    }

    pcl::PointCloud<PointType>::Ptr transformPointCloud(
        const pcl::PointCloud<PointType>::Ptr& cloud_in,
        const gtsam::Pose3& pose)
    {
        Pose6D pose6d = gtsamPose3ToPose6D(pose);
        return transformPointCloud(cloud_in, pose6d);
    }

    // ============================================
    // Core Processing Functions
    // ============================================
    
    void processPoseGraph()
    {
        while (running_ && rclcpp::ok())
        {
            while (!odom_buf_.empty() && !cloud_buf_.empty())
            {
                // Synchronize odometry and point cloud
                mtx_buf_.lock();
                
                while (!odom_buf_.empty() && 
                       toSec(odom_buf_.front()->header.stamp) < toSec(cloud_buf_.front()->header.stamp))
                {
                    odom_buf_.pop();
                }
                
                if (odom_buf_.empty())
                {
                    mtx_buf_.unlock();
                    break;
                }
                
                // Get timestamps
                double time_laser_odom = toSec(odom_buf_.front()->header.stamp);
                double time_laser = toSec(cloud_buf_.front()->header.stamp);
                
                // Convert point cloud
                pcl::PointCloud<PointType>::Ptr this_keyframe(new pcl::PointCloud<PointType>());
                pcl::fromROSMsg(*cloud_buf_.front(), *this_keyframe);
                cloud_buf_.pop();
                
                // Get odometry
                Pose6D pose_curr = getOdom(odom_buf_.front());
                odom_buf_.pop();
                
                mtx_buf_.unlock();
                
                // Check if this is a keyframe
                Pose6D delta = diffTransformation(odom_pose_prev_, pose_curr);
                double delta_translation = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
                double delta_rotation = delta.roll + delta.pitch + delta.yaw;
                
                translation_accumulated_ += delta_translation;
                rotation_accumulated_ += delta_rotation;
                
                odom_pose_prev_ = pose_curr;
                
                if (translation_accumulated_ > keyframe_meter_gap_ || 
                    rotation_accumulated_ > keyframe_rad_gap_)
                {
                    translation_accumulated_ = 0.0;
                    rotation_accumulated_ = 0.0;
                }
                else
                {
                    continue;  // Not a keyframe
                }
                
                // Downsample keyframe
                pcl::PointCloud<PointType>::Ptr this_keyframe_ds(new pcl::PointCloud<PointType>());
                down_size_filter_sc_.setInputCloud(this_keyframe);
                down_size_filter_sc_.filter(*this_keyframe_ds);
                
                // Add keyframe
                mtx_kf_.lock();
                keyframe_clouds_.push_back(this_keyframe_ds);
                keyframe_poses_.push_back(pose_curr);
                keyframe_poses_updated_.push_back(pose_curr);
                keyframe_times_.push_back(time_laser_odom);
                
                // Add to Scan Context
                sc_manager_.makeAndSaveScancontextAndKeys(*this_keyframe_ds);
                mtx_kf_.unlock();
                
                // Add to pose graph
                const int prev_node_idx = keyframe_poses_.size() - 2;
                const int curr_node_idx = keyframe_poses_.size() - 1;
                
                if (!gtsam_graph_made_)
                {
                    // First keyframe - add prior
                    gtsam::Pose3 pose_origin = pose6DToGtsamPose3(pose_curr);
                    
                    mtx_pg_.lock();
                    gtsam_graph_.add(gtsam::PriorFactor<gtsam::Pose3>(0, pose_origin, prior_noise_));
                    initial_estimate_.insert(0, pose_origin);
                    mtx_pg_.unlock();
                    
                    gtsam_graph_made_ = true;
                    
                    RCLCPP_INFO(this->get_logger(), "First keyframe added at (%.2f, %.2f, %.2f)",
                                pose_curr.x, pose_curr.y, pose_curr.z);
                }
                else
                {
                    // Add odometry factor
                    gtsam::Pose3 pose_from = pose6DToGtsamPose3(keyframe_poses_.at(prev_node_idx));
                    gtsam::Pose3 pose_to = pose6DToGtsamPose3(keyframe_poses_.at(curr_node_idx));
                    
                    mtx_pg_.lock();
                    gtsam_graph_.add(gtsam::BetweenFactor<gtsam::Pose3>(
                        prev_node_idx, curr_node_idx,
                        pose_from.between(pose_to), odom_noise_));
                    initial_estimate_.insert(curr_node_idx, pose_to);
                    mtx_pg_.unlock();
                    
                    if (curr_node_idx % 50 == 0)
                    {
                        RCLCPP_INFO(this->get_logger(), "Keyframe %d added", curr_node_idx);
                    }
                }
                
                // Save scan
                std::string idx_str = padZeros(curr_node_idx);
                pcl::io::savePCDFileBinary(pg_scans_directory_ + idx_str + ".pcd", *this_keyframe);
                pg_time_save_stream_ << time_laser << std::endl;
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    void processLoopClosureDetection()
    {
        rclcpp::Rate rate(loop_closure_frequency_);
        
        while (running_ && rclcpp::ok())
        {
            rate.sleep();
            
            if (static_cast<int>(keyframe_poses_.size()) < sc_manager_.NUM_EXCLUDE_RECENT)
                continue;
            
            // Detect loop using Scan Context
            auto detect_result = sc_manager_.detectLoopClosureID();
            int loop_kf_idx = detect_result.first;
            
            if (loop_kf_idx != -1)
            {
                int curr_kf_idx = keyframe_poses_.size() - 1;
                
                RCLCPP_INFO(this->get_logger(), 
                    "Loop detected between %d and %d (SC dist: %.3f)",
                    loop_kf_idx, curr_kf_idx, detect_result.second);
                
                mtx_buf_.lock();
                sc_loop_buf_.push(std::make_pair(loop_kf_idx, curr_kf_idx));
                mtx_buf_.unlock();
            }
        }
    }

    void processICP()
    {
        while (running_ && rclcpp::ok())
        {
            while (!sc_loop_buf_.empty())
            {
                if (sc_loop_buf_.size() > 30)
                {
                    RCLCPP_WARN(this->get_logger(), 
                        "Too many loop candidates waiting for ICP (%zu)", 
                        sc_loop_buf_.size());
                }
                
                // Get loop pair
                mtx_buf_.lock();
                auto loop_pair = sc_loop_buf_.front();
                sc_loop_buf_.pop();
                mtx_buf_.unlock();
                
                int prev_idx = loop_pair.first;
                int curr_idx = loop_pair.second;
                
                // Perform ICP
                auto relative_pose_opt = performICP(prev_idx, curr_idx);
                
                if (relative_pose_opt.has_value())
                {
                    gtsam::Pose3 relative_pose = relative_pose_opt.value();
                    
                    mtx_pg_.lock();
                    gtsam_graph_.add(gtsam::BetweenFactor<gtsam::Pose3>(
                        prev_idx, curr_idx, relative_pose, robust_loop_noise_));
                    mtx_pg_.unlock();
                    
                    // Store loop for visualization
                    mtx_loop_.lock();
                    loop_pairs_.push_back(loop_pair);
                    mtx_loop_.unlock();
                    
                    RCLCPP_INFO(this->get_logger(), 
                        "Loop constraint added: %d -> %d", prev_idx, curr_idx);
                }
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    std::optional<gtsam::Pose3> performICP(int loop_idx, int curr_idx)
    {
        // Build current and target clouds
        pcl::PointCloud<PointType>::Ptr curr_cloud(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr target_cloud(new pcl::PointCloud<PointType>());
        
        mtx_kf_.lock();
        
        // Current cloud (single frame, transformed to loop frame)
        *curr_cloud = *transformPointCloud(keyframe_clouds_[curr_idx], keyframe_poses_updated_[loop_idx]);
        
        // Target cloud (submap around loop keyframe)
        for (int i = -history_keyframe_search_num_; i <= history_keyframe_search_num_; ++i)
        {
            int idx = loop_idx + i;
            if (idx < 0 || idx >= static_cast<int>(keyframe_clouds_.size()))
                continue;
            
            *target_cloud += *transformPointCloud(keyframe_clouds_[idx], keyframe_poses_updated_[loop_idx]);
        }
        
        mtx_kf_.unlock();
        
        if (curr_cloud->empty() || target_cloud->empty())
            return std::nullopt;
        
        // Downsample
        pcl::PointCloud<PointType>::Ptr curr_cloud_ds(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr target_cloud_ds(new pcl::PointCloud<PointType>());
        
        down_size_filter_icp_.setInputCloud(curr_cloud);
        down_size_filter_icp_.filter(*curr_cloud_ds);
        
        down_size_filter_icp_.setInputCloud(target_cloud);
        down_size_filter_icp_.filter(*target_cloud_ds);
        
        // Publish for visualization
        sensor_msgs::msg::PointCloud2 curr_msg, target_msg;
        pcl::toROSMsg(*curr_cloud_ds, curr_msg);
        pcl::toROSMsg(*target_cloud_ds, target_msg);
        curr_msg.header.frame_id = map_frame_;
        target_msg.header.frame_id = map_frame_;
        curr_msg.header.stamp = this->now();
        target_msg.header.stamp = this->now();
        pub_loop_scan_->publish(curr_msg);
        pub_loop_submap_->publish(target_msg);
        
        // ICP
        pcl::IterativeClosestPoint<PointType, PointType> icp;
        icp.setMaxCorrespondenceDistance(150.0);
        icp.setMaximumIterations(100);
        icp.setTransformationEpsilon(1e-6);
        icp.setEuclideanFitnessEpsilon(1e-6);
        icp.setRANSACIterations(0);
        
        icp.setInputSource(curr_cloud_ds);
        icp.setInputTarget(target_cloud_ds);
        
        pcl::PointCloud<PointType>::Ptr aligned(new pcl::PointCloud<PointType>());
        icp.align(*aligned);
        
        if (!icp.hasConverged() || icp.getFitnessScore() > loop_fitness_score_threshold_)
        {
            RCLCPP_WARN(this->get_logger(), 
                "ICP failed (fitness: %.3f > %.3f)", 
                icp.getFitnessScore(), loop_fitness_score_threshold_);
            return std::nullopt;
        }
        
        RCLCPP_INFO(this->get_logger(), 
            "ICP converged (fitness: %.3f)", icp.getFitnessScore());
        
        // Get transformation
        Eigen::Affine3f correction;
        correction = icp.getFinalTransformation();
        
        float x, y, z, roll, pitch, yaw;
        pcl::getTranslationAndEulerAngles(correction, x, y, z, roll, pitch, yaw);
        
        gtsam::Pose3 pose_from = Pose3(Rot3::RzRyRx(roll, pitch, yaw), Point3(x, y, z));
        gtsam::Pose3 pose_to = Pose3(Rot3::RzRyRx(0.0, 0.0, 0.0), Point3(0.0, 0.0, 0.0));
        
        return pose_from.between(pose_to);
    }

    void processISAM()
    {
        rclcpp::Rate rate(1.0);  // 1 Hz optimization
        
        while (running_ && rclcpp::ok())
        {
            rate.sleep();
            
            if (!gtsam_graph_made_)
                continue;
            
            mtx_pg_.lock();
            
            // Update ISAM
            isam_->update(gtsam_graph_, initial_estimate_);
            isam_->update();
            
            gtsam_graph_.resize(0);
            initial_estimate_.clear();
            
            isam_current_estimate_ = isam_->calculateEstimate();
            
            mtx_pg_.unlock();
            
            // Update poses
            updatePoses();
            
            // Save poses
            saveOptimizedPosesKITTI();
            
            RCLCPP_DEBUG(this->get_logger(), "ISAM2 optimization done");
        }
    }

    void updatePoses()
    {
        mtx_kf_.lock();
        
        for (int i = 0; i < static_cast<int>(isam_current_estimate_.size()); ++i)
        {
            try {
                gtsam::Pose3 pose = isam_current_estimate_.at<gtsam::Pose3>(i);
                keyframe_poses_updated_[i] = gtsamPose3ToPose6D(pose);
            } catch (...) {
                continue;
            }
        }
        
        recent_idx_updated_ = static_cast<int>(keyframe_poses_updated_.size()) - 1;
        
        mtx_kf_.unlock();
    }

    void processVizPath()
    {
        rclcpp::Rate rate(10.0);  // 10 Hz
        
        while (running_ && rclcpp::ok())
        {
            rate.sleep();
            
            if (recent_idx_updated_ < 1)
                continue;
            
            publishPath();
            publishLoopMarkers();
        }
    }

    void processVizMap()
    {
        rclcpp::Rate rate(viz_map_frequency_);
        
        while (running_ && rclcpp::ok())
        {
            rate.sleep();
            
            if (recent_idx_updated_ < 1)
                continue;
            
            publishMap();
        }
    }

    // ============================================
    // Publishing Functions
    // ============================================
    
    void publishPath()
    {
        nav_msgs::msg::Path path_msg;
        path_msg.header.frame_id = map_frame_;
        path_msg.header.stamp = this->now();
        
        nav_msgs::msg::Odometry odom_msg;
        
        mtx_kf_.lock();
        
        for (int i = 0; i <= recent_idx_updated_; ++i)
        {
            const Pose6D& pose = keyframe_poses_updated_[i];
            
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header.frame_id = map_frame_;
            pose_stamped.header.stamp = rclcpp::Time(static_cast<int64_t>(keyframe_times_[i] * 1e9));
            
            pose_stamped.pose.position.x = pose.x;
            pose_stamped.pose.position.y = pose.y;
            pose_stamped.pose.position.z = pose.z;
            
            tf2::Quaternion q;
            q.setRPY(pose.roll, pose.pitch, pose.yaw);
            pose_stamped.pose.orientation = tf2::toMsg(q);
            
            path_msg.poses.push_back(pose_stamped);
            
            // Last pose for odometry
            if (i == recent_idx_updated_)
            {
                odom_msg.header = pose_stamped.header;
                odom_msg.header.frame_id = map_frame_;
                odom_msg.child_frame_id = base_frame_;
                odom_msg.pose.pose = pose_stamped.pose;
            }
        }
        
        mtx_kf_.unlock();
        
        pub_path_aft_pgo_->publish(path_msg);
        pub_odom_aft_pgo_->publish(odom_msg);
        
        // Publish TF
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header = odom_msg.header;
        tf_msg.child_frame_id = base_frame_;
        tf_msg.transform.translation.x = odom_msg.pose.pose.position.x;
        tf_msg.transform.translation.y = odom_msg.pose.pose.position.y;
        tf_msg.transform.translation.z = odom_msg.pose.pose.position.z;
        tf_msg.transform.rotation = odom_msg.pose.pose.orientation;
        
        tf_broadcaster_->sendTransform(tf_msg);
    }

    void publishMap()
    {
        pcl::PointCloud<PointType>::Ptr map_cloud(new pcl::PointCloud<PointType>());
        
        int skip_frames = 2;  // Skip frames for sparse visualization
        
        mtx_kf_.lock();
        
        for (int i = 0; i <= recent_idx_updated_; i += skip_frames)
        {
            *map_cloud += *transformPointCloud(keyframe_clouds_[i], keyframe_poses_updated_[i]);
        }
        
        mtx_kf_.unlock();
        
        // Downsample
        pcl::PointCloud<PointType>::Ptr map_cloud_ds(new pcl::PointCloud<PointType>());
        down_size_filter_map_.setInputCloud(map_cloud);
        down_size_filter_map_.filter(*map_cloud_ds);
        
        // Publish
        sensor_msgs::msg::PointCloud2 map_msg;
        pcl::toROSMsg(*map_cloud_ds, map_msg);
        map_msg.header.frame_id = map_frame_;
        map_msg.header.stamp = this->now();
        
        pub_map_aft_pgo_->publish(map_msg);
    }

    void publishLoopMarkers()
    {
        visualization_msgs::msg::MarkerArray markers;
        
        mtx_loop_.lock();
        
        int id = 0;
        for (const auto& loop : loop_pairs_)
        {
            if (loop.first >= static_cast<int>(keyframe_poses_updated_.size()) ||
                loop.second >= static_cast<int>(keyframe_poses_updated_.size()))
                continue;
            
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = map_frame_;
            marker.header.stamp = this->now();
            marker.ns = "loop_edges";
            marker.id = id++;
            marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.scale.x = 0.1;
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;
            marker.color.a = 1.0;
            
            geometry_msgs::msg::Point p1, p2;
            p1.x = keyframe_poses_updated_[loop.first].x;
            p1.y = keyframe_poses_updated_[loop.first].y;
            p1.z = keyframe_poses_updated_[loop.first].z;
            
            p2.x = keyframe_poses_updated_[loop.second].x;
            p2.y = keyframe_poses_updated_[loop.second].y;
            p2.z = keyframe_poses_updated_[loop.second].z;
            
            marker.points.push_back(p1);
            marker.points.push_back(p2);
            
            markers.markers.push_back(marker);
        }
        
        mtx_loop_.unlock();
        
        pub_loop_markers_->publish(markers);
    }

    // ============================================
    // File I/O Functions
    // ============================================
    
    void saveOptimizedPosesKITTI()
    {
        std::fstream stream(pg_kitti_format_path_, std::fstream::out);
        
        mtx_kf_.lock();
        
        for (const auto& pose6d : keyframe_poses_updated_)
        {
            gtsam::Pose3 pose = pose6DToGtsamPose3(pose6d);
            Point3 t = pose.translation();
            Rot3 R = pose.rotation();
            auto col1 = R.column(1);
            auto col2 = R.column(2);
            auto col3 = R.column(3);
            
            stream << col1.x() << " " << col2.x() << " " << col3.x() << " " << t.x() << " "
                   << col1.y() << " " << col2.y() << " " << col3.y() << " " << t.y() << " "
                   << col1.z() << " " << col2.z() << " " << col3.z() << " " << t.z() << std::endl;
        }
        
        mtx_kf_.unlock();
    }

private:
    // ============================================
    // Parameters
    // ============================================
    std::string save_directory_;
    std::string pg_kitti_format_path_;
    std::string odom_kitti_format_path_;
    std::string pg_scans_directory_;
    
    double keyframe_meter_gap_;
    double keyframe_deg_gap_;
    double keyframe_rad_gap_;
    double sc_dist_thres_;
    double sc_max_radius_;
    double voxel_filter_size_;
    double map_viz_filter_size_;
    double loop_closure_frequency_;
    double viz_map_frequency_;
    double loop_fitness_score_threshold_;
    int history_keyframe_search_num_;
    
    std::string map_frame_;
    std::string odom_frame_;
    std::string base_frame_;
    
    // ============================================
    // State Variables
    // ============================================
    bool running_ = false;
    bool gtsam_graph_made_ = false;
    int recent_idx_updated_ = 0;
    
    Pose6D odom_pose_prev_{0, 0, 0, 0, 0, 0};
    double translation_accumulated_ = 1e9;  // Large value to ensure first frame is keyframe
    double rotation_accumulated_ = 1e9;
    
    // ============================================
    // Data Storage
    // ============================================
    std::vector<pcl::PointCloud<PointType>::Ptr> keyframe_clouds_;
    std::vector<Pose6D> keyframe_poses_;
    std::vector<Pose6D> keyframe_poses_updated_;
    std::vector<double> keyframe_times_;
    std::vector<std::pair<int, int>> loop_pairs_;
    
    std::queue<nav_msgs::msg::Odometry::ConstSharedPtr> odom_buf_;
    std::queue<sensor_msgs::msg::PointCloud2::ConstSharedPtr> cloud_buf_;
    std::queue<std::pair<int, int>> sc_loop_buf_;
    
    // ============================================
    // Scan Context
    // ============================================
    SCManager sc_manager_;
    
    // ============================================
    // GTSAM
    // ============================================
    gtsam::NonlinearFactorGraph gtsam_graph_;
    gtsam::Values initial_estimate_;
    gtsam::Values isam_current_estimate_;
    gtsam::ISAM2* isam_ = nullptr;
    
    noiseModel::Diagonal::shared_ptr prior_noise_;
    noiseModel::Diagonal::shared_ptr odom_noise_;
    noiseModel::Base::shared_ptr robust_loop_noise_;
    
    // ============================================
    // Filters
    // ============================================
    pcl::VoxelGrid<PointType> down_size_filter_sc_;
    pcl::VoxelGrid<PointType> down_size_filter_icp_;
    pcl::VoxelGrid<PointType> down_size_filter_map_;
    
    // ============================================
    // Mutexes
    // ============================================
    std::mutex mtx_buf_;
    std::mutex mtx_kf_;
    std::mutex mtx_pg_;
    std::mutex mtx_loop_;
    
    // ============================================
    // Threads
    // ============================================
    std::thread thread_pg_;
    std::thread thread_lcd_;
    std::thread thread_icp_;
    std::thread thread_isam_;
    std::thread thread_viz_map_;
    std::thread thread_viz_path_;
    
    // ============================================
    // File Streams
    // ============================================
    std::fstream pg_time_save_stream_;
    
    // ============================================
    // ROS2 Interfaces
    // ============================================
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_laser_cloud_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_aft_pgo_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_aft_pgo_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_aft_pgo_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_loop_scan_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_loop_submap_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_loop_markers_;
    
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

// ============================================
// Main Function
// ============================================
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<LaserPGO>();
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    
    return 0;
}