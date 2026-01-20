# # Cloud Info Message for SC-PGO ROS2

# # Header
# std_msgs/Header header

# # Sensor info
# int32[] start_ring_index
# int32[] end_ring_index
# int32[] point_col_index
# int32[] point_range

# # Original cloud
# sensor_msgs/PointCloud2 cloud_deskewed
# sensor_msgs/PointCloud2 cloud_corner
# sensor_msgs/PointCloud2 cloud_surface

# # IMU info
# int64 imu_available
# int64 odom_available

# # Initial guess from IMU preintegration
# float32 imu_roll_init
# float32 imu_pitch_init
# float32 imu_yaw_init

# # Initial position
# float64 initial_guess_x
# float64 initial_guess_y
# float64 initial_guess_z
# float64 initial_guess_roll
# float64 initial_guess_pitch
# float64 initial_guess_yaw

# # IMU odometry
# float64 odom_x
# float64 odom_y
# float64 odom_z
# float64 odom_roll
# float64 odom_pitch
# float64 odom_yaw