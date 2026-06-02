# Localization Package

This package contains all localization-related components of the rover, including sensor drivers and odometry estimation modules.

## Sensor Data

This package includes nodes responsible for reading and publishing raw sensor data:

IMU – Provides orientation and angular velocity data.

LiDAR – Provides distance measurements for mapping and obstacle detection.

All sensor topics are published in ROS-compatible message formats.

## Odometry

For position odometry; sog is utilized and coreected with gnss only data. Wheel odometry  might also be added. 

For rotation; Imu is utilized and fused with cog data with dynamic covariance matrice. Wheel data might be fused also in future.


