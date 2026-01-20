#pragma once

// ============================================
// SC-PGO ROS2 - Scan Context Manager
// Ported from: SC-PGO/include/scancontext/Scancontext.h
// ============================================

#include <ctime>
#include <cassert>
#include <cmath>
#include <utility>
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <iostream>

// Eigen
#include <Eigen/Dense>

// OpenCV
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/highgui/highgui.hpp>

// PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>


// Local headers
#include "sc_pgo_ros2/nanoflann.hpp"
#include "sc_pgo_ros2/KDTreeVectorOfVectorsAdaptor.hpp"
#include "sc_pgo_ros2/tic_toc.hpp"

using namespace Eigen;
using namespace nanoflann;

// Point type for Scan Context
using SCPointType = pcl::PointXYZI;

// Key matrix type for KD-tree
using KeyMat = std::vector<std::vector<float>>;

// KD-tree type for inverse keys
using InvKeyTree = KDTreeVectorOfVectorsAdaptor<KeyMat, float>;

// ============================================
// Helper Functions
// ============================================

/**
 * @brief Convert x,y coordinates to theta angle
 * @param _x X coordinate
 * @param _y Y coordinate
 * @return Angle in degrees [0, 360)
 */
float xy2theta(const float& _x, const float& _y);

/**
 * @brief Circular shift a matrix by given number of columns
 * @param _mat Input matrix
 * @param _num_shift Number of columns to shift
 * @return Shifted matrix
 */
MatrixXd circshift(MatrixXd& _mat, int _num_shift);

/**
 * @brief Convert Eigen matrix to std::vector<float>
 * @param _eigmat Input Eigen matrix
 * @return Vector containing matrix elements
 */
std::vector<float> eig2stdvec(MatrixXd _eigmat);

// ============================================
// SCManager Class
// ============================================

class SCManager
{
public:
    SCManager() = default;
    ~SCManager() = default;

    // ========================================
    // Core Descriptor Generation
    // ========================================
    
    /**
     * @brief Generate scan context descriptor from point cloud
     * @param _scan_down Downsampled point cloud
     * @return Scan context matrix (PC_NUM_RING x PC_NUM_SECTOR)
     */
    Eigen::MatrixXd makeScancontext(pcl::PointCloud<SCPointType>& _scan_down);

    /**
     * @brief Generate ring key (rotation-invariant) from scan context
     * @param _desc Scan context descriptor
     * @return Ring key vector (PC_NUM_RING x 1)
     */
    Eigen::MatrixXd makeRingkeyFromScancontext(Eigen::MatrixXd& _desc);

    /**
     * @brief Generate sector key from scan context
     * @param _desc Scan context descriptor
     * @return Sector key vector (1 x PC_NUM_SECTOR)
     */
    Eigen::MatrixXd makeSectorkeyFromScancontext(Eigen::MatrixXd& _desc);

    // ========================================
    // Distance Computation
    // ========================================
    
    /**
     * @brief Fast column alignment using sector keys
     * @param _vkey1 First sector key
     * @param _vkey2 Second sector key
     * @return Optimal shift amount
     */
    int fastAlignUsingVkey(MatrixXd& _vkey1, MatrixXd& _vkey2);

    /**
     * @brief Direct scan context distance (Eq. 5 in IROS 18 paper)
     * @param _sc1 First scan context
     * @param _sc2 Second scan context
     * @return Distance value [0, 1]
     */
    double distDirectSC(MatrixXd& _sc1, MatrixXd& _sc2);

    /**
     * @brief Distance between two scan contexts with alignment (Eq. 6 in IROS 18 paper)
     * @param _sc1 First scan context
     * @param _sc2 Second scan context
     * @return Pair of (distance, optimal_shift)
     */
    std::pair<double, int> distanceBtnScanContext(MatrixXd& _sc1, MatrixXd& _sc2);

    // ========================================
    // User-side API
    // ========================================
    
    /**
     * @brief Process point cloud and save scan context and keys
     * @param _scan_down Downsampled point cloud
     */
    void makeAndSaveScancontextAndKeys(pcl::PointCloud<SCPointType>& _scan_down);

    /**
     * @brief Detect loop closure
     * @return Pair of (loop_keyframe_index, yaw_difference)
     *         Returns (-1, 0) if no loop detected
     */
    std::pair<int, float> detectLoopClosureID(void);

    // ========================================
    // Multi-session API (for LT-SLAM)
    // ========================================
    
    /**
     * @brief Save scan context descriptor directly
     * @param _scd Scan context descriptor matrix
     */
    void saveScancontextAndKeys(Eigen::MatrixXd _scd);

    /**
     * @brief Detect loop between sessions
     * @param curr_key Current ring key
     * @param curr_desc Current scan context descriptor
     * @return Pair of (loop_index, yaw_difference)
     */
    std::pair<int, float> detectLoopClosureIDBetweenSession(
        std::vector<float>& curr_key,
        Eigen::MatrixXd& curr_desc);

    /**
     * @brief Get reference to most recent scan context descriptor
     * @return Const reference to last scan context
     */
    const Eigen::MatrixXd& getConstRefRecentSCD(void);

    // ========================================
    // Parameter Setters
    // ========================================
    
    /**
     * @brief Set scan context distance threshold
     * @param _new_thres New threshold value
     */
    void setSCdistThres(double _new_thres);

    /**
     * @brief Set maximum radius for scan context
     * @param _max_r Maximum radius in meters
     */
    void setMaximumRadius(double _max_r);

    // ========================================
    // Getters
    // ========================================
    
    /**
     * @brief Get number of stored scan contexts
     * @return Number of scan contexts
     */
    size_t getSize() const { return polarcontexts_.size(); }

public:
    // ========================================
    // Hyperparameters
    // ========================================
    
    // LiDAR height from ground (set to 0 if using robot-frame transformed scans)
    // For Mid-360 mounted level, use small value or 0
    const double LIDAR_HEIGHT = 0.0;

    // Scan context dimensions (from IROS 18 paper)
    const int PC_NUM_RING = 20;      // Number of radial rings
    const int PC_NUM_SECTOR = 60;    // Number of angular sectors
    
    // Maximum radius (adjustable via setter)
    // 80m for outdoor, smaller (20-40m) for indoor
    double PC_MAX_RADIUS = 80.0;
    
    // Derived parameters (computed from above)
    const double PC_UNIT_SECTORANGLE = 360.0 / double(PC_NUM_SECTOR);
    double PC_UNIT_RINGGAP = PC_MAX_RADIUS / double(PC_NUM_RING);

    // ========================================
    // Tree Search Parameters
    // ========================================
    
    // Exclude recent N keyframes from loop search
    const int NUM_EXCLUDE_RECENT = 30;
    
    // Number of candidates from KD-tree search
    const int NUM_CANDIDATES_FROM_TREE = 3;

    // ========================================
    // Loop Detection Thresholds
    // ========================================
    
    // Search ratio for fast comparison (10% of candidates)
    const double SEARCH_RATIO = 0.1;
    
    // Scan context distance threshold
    // 0.1-0.2: strict (rare false alarms)
    // 0.4-0.6: relaxed (use with ICP verification)
    double SC_DIST_THRES = 0.2;

    // ========================================
    // Tree Update Configuration
    // ========================================
    
    // Period for rebuilding KD-tree (in number of keyframes)
    const int TREE_MAKING_PERIOD_ = 30;
    int tree_making_period_conter = 0;

    // ========================================
    // Data Storage
    // ========================================
    
    // Timestamps (optional)
    std::vector<double> polarcontexts_timestamp_;
    
    // Scan context descriptors
    std::vector<Eigen::MatrixXd> polarcontexts_;
    
    // Ring keys (rotation-invariant, for KD-tree search)
    std::vector<Eigen::MatrixXd> polarcontext_invkeys_;
    
    // Sector keys (for fast alignment)
    std::vector<Eigen::MatrixXd> polarcontext_vkeys_;

    // KD-tree data structures
    KeyMat polarcontext_invkeys_mat_;
    KeyMat polarcontext_invkeys_to_search_;
    std::unique_ptr<InvKeyTree> polarcontext_tree_;

    // Batch tree for multi-session
    bool is_tree_batch_made = false;
    std::unique_ptr<InvKeyTree> polarcontext_tree_batch_;

};  // class SCManager