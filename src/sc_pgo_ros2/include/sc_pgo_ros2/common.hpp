#pragma once

// ============================================
// SC-PGO ROS2 - Common Definitions
// Ported from: SC-PGO/include/aloam_velodyne/common.h
// ============================================

#include <cmath>
#include <pcl/point_types.h>

// Point type definition
typedef pcl::PointXYZI PointType;

// Angle conversion utilities
inline double rad2deg(double radians)
{
    return radians * 180.0 / M_PI;
}

inline double deg2rad(double degrees)
{
    return degrees * M_PI / 180.0;
}

// 6-DOF Pose structure
struct Pose6D {
    double x;
    double y;
    double z;
    double roll;
    double pitch;
    double yaw;
    
    // Default constructor
    Pose6D() : x(0), y(0), z(0), roll(0), pitch(0), yaw(0) {}
    
    // Parameterized constructor
    Pose6D(double _x, double _y, double _z, 
           double _roll, double _pitch, double _yaw)
        : x(_x), y(_y), z(_z), roll(_roll), pitch(_pitch), yaw(_yaw) {}
};