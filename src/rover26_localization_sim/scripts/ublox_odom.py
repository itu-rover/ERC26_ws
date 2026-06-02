#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, Vector3
from tf.transformations import quaternion_from_euler, euler_from_quaternion
import tf 
from sensor_msgs.msg import Imu, NavSatFix
from math import pi, sin, cos
from std_msgs.msg import Float64MultiArray, String, Float32, Int32
import numpy as np
import math
from ekf_rover import EKFRover 
from ekf_rover_yaw import EKFRoverYaw

class Ublox():
    def __init__(self):
        rospy.init_node("ublox_odom", anonymous=True)
        self.odom = Odometry()
        self.imu = Imu()
        

        self.odom_broadcaster = tf.TransformBroadcaster()

        self.rate = rospy.Rate(10)
        self.current_time = rospy.Time.now()
        self.last_time = rospy.Time.now()
        self.pos = Point(0,0,0)
        self.qua = [0,0,0,1]
        self.quat_cog = [0,0,0,1]
        self.lat = 0
        self.long = 0
        self.sog = 0 
        self.cog = 0
        self.yaw = 0
        self.current_cog = 0
        self.last_cog = 0
        self.direction = 1
        self.rpy = [0,0,0]
        self.listener = tf.TransformListener()

        self.can_go = rospy.wait_for_message("/odom_start", Float32) # to wait command from ara_gaz.py
        self.initial_cog = rospy.wait_for_message("/initial_cog", Float32).data # Same same
        self.init_lat = None
        self.init_long = None
        self.gps_ready = False

        self.last_gps_x = None
        self.last_gps_y = None
        self.min_dist_threshold = 0.25  

        rospy.Subscriber("/gnss_data", Float64MultiArray, self.gnss_cb)
        rospy.Subscriber("/imu/data", Imu, self.imu_cb) 
        # rospy.Subscriber("/drive_system/vcu_data", String, self.wheel_cb)
        rospy.Subscriber("/direction/data", Int32, self.direction_callback)

        self.odom_pub = rospy.Publisher("/ublox/odom", Odometry, queue_size=10)
        self.fixed_odom_pun = rospy.Publisher("/gps_fixed/odom", Odometry, queue_size=10)
        self.initial_yaw_pub = rospy.Publisher("/initial_yaw", Float32, queue_size=10)
        while not rospy.is_shutdown():
            try:
                self.listener.waitForTransform('/odom', '/base_link', rospy.Time(), rospy.Duration(5.0))
                break
            except:
                rospy.loginfo("waiting for this shii.")
                rospy.sleep(0.5)
    def direction_callback(self, data:Int32):
        self.direction = data.data


    def gnss_cb(self, msg:Float64MultiArray):
        self.lat = msg.data[0]
        self.long = msg.data[1]
        self.yaw = msg.data[2]
        # self.cog = msg.data[3] # + (0.72*180/3.14)   
        self.sog = msg.data[4] if msg.data[4] > 0.05 else 0

        # İlk GNSS verisini kaydet
        if self.init_lat is None or self.init_long is None:
            self.init_lat = self.lat
            self.init_long = self.long
            self.gps_ready = True

        

    def imu_cb(self, msg:Imu):        
        self.rpy = euler_from_quaternion([msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]) 
        self.accel_x = msg.linear_acceleration.x
        self.accel_y = msg.linear_acceleration.y
        self.accel_z = msg.linear_acceleration.z
        self.accel_vector = [self.accel_x, self.accel_y, self.accel_z]

    def run(self):
        initial_imu:Imu = rospy.wait_for_message("/imu/data", Imu)
        initial_rpy = self.rpy = euler_from_quaternion([initial_imu.orientation.x, initial_imu.orientation.y, initial_imu.orientation.z, initial_imu.orientation.w]) 
        yaw = Float32()
        yaw.data = initial_rpy[2]
        self.initial_yaw_pub.publish(yaw)
        ekfrover = EKFRover()
        ekfroveryaw = EKFRoverYaw()
        while not rospy.is_shutdown():
            rospy.loginfo(f"sog is:{self.sog}")
            self.current_time = rospy.Time.now()
            dt = (self.current_time - self.last_time).to_sec()
            self.current_cog = self.cog
            cog_as_degree = self.cog*3.14/180
            rot = self.listener.lookupTransform('/odom', '/base_link', rospy.Time(0))[1]
            theta = tf.transformations.euler_from_quaternion((rot[0], rot[1], rot[2], rot[3]))[2]  # looks for yaw

            self.pos.x += float(self.sog) * cos(theta) * float(self.direction) * dt
            self.pos.y += float(self.sog) * sin(theta) * float(self.direction) * dt

            w = (self.last_cog - self.current_cog) / dt  # w as angular velocity
            [self.qua[0], self.qua[1], self.qua[2], self.qua[3]] = quaternion_from_euler(0, 0, (self.rpy[2]-initial_rpy[2])) 

            self.odom.header.frame_id = "odom"
            self.odom.child_frame_id = "base_link"
            self.odom.header.stamp = self.current_time
            self.odom.pose.pose = Pose(self.pos, Quaternion(self.qua[0], self.qua[1], self.qua[2], self.qua[3]))
            self.odom.twist.twist = Twist(Vector3(self.sog * cos(theta) * self.direction, self.sog * sin(theta) * self.direction, 0), Vector3(0, 0, 0))
            self.odom_pub.publish(self.odom)
            # GPS tabanlı odom hesapla ve yayınla (theta ile yönelim)
            if self.gps_ready:
                R = 6378137  # Dünya yarıçapı (metre)
                dlat = np.deg2rad(self.lat - self.init_lat)
                dlon = np.deg2rad(self.long - self.init_long)
                mean_lat = np.deg2rad((self.lat + self.init_lat) / 2.0)

                curr_x = R * dlon * np.cos(mean_lat)
                curr_y = R * dlat

                if self.last_gps_x is not None:
                    diff_x = curr_x - self.last_gps_x
                    diff_y = curr_y - self.last_gps_y
                    dist = math.sqrt(diff_x**2 + diff_y**2)
                    
                    if dist > self.min_dist_threshold:
                        raw_angle_rad = math.atan2(diff_y, diff_x)
                        raw_angle_deg = math.degrees(raw_angle_rad)

                        # GPS format: (North=0, CW)
                        self.cog = (450 - raw_angle_deg) % 360

                self.last_gps_x = curr_x
                self.last_gps_y = curr_y
                dx = R * dlon * np.cos(mean_lat)
                dy = R * dlat
                # initial_cog'u harita eksenine göre döndür
                theta0 = math.radians(self.initial_cog)
                # 2D rotasyon matrisi ile döndür
                x_rot =  dx * math.cos(theta0 - math.pi/2) - dy * math.sin(theta0- math.pi/2)
                y_rot =  dx * math.sin(theta0- math.pi/2) + dy * math.cos(theta0- math.pi/2)
                # Yaw: Doğrudan self.cog değil, ROS için saat yönünün tersine (CCW) ve radian cinsinden olmalı

                z = np.array([[x_rot],
                            [y_rot],
                            [self.sog]])
                
                ekfrover.predict(self.accel_x, theta, self.direction)
                state_x, state_y = ekfrover.update(z)
                
                ekfroveryaw.update_imu(self.rpy[2]-initial_rpy[2])
                ekfroveryaw.update_cog(self.cog - self.initial_cog, self.sog)
                ekf_yaw_data= ekfroveryaw.get_yaw()
                ekf_yaw_data_quad = quaternion_from_euler(0, 0, (self.rpy[2]-initial_rpy[2])) 

                gps_odom = Odometry()
                gps_odom.header.stamp = rospy.Time.now()
                gps_odom.header.frame_id = "odom"
                gps_odom.child_frame_id = "base_link"
                gps_odom.pose.pose = Pose(Point(state_x, state_y, 0), Quaternion(*ekf_yaw_data_quad))
                gps_odom.twist.twist = Twist(Vector3(self.sog * cos(theta) * self.direction, self.sog * sin(theta) * self.direction, 0), Vector3(0, 0, 0))
                self.fixed_odom_pun.publish(gps_odom)

                

            self.last_cog = self.current_cog
            self.last_time = self.current_time
            self.rate.sleep()           




if __name__ == '__main__':
    node = Ublox()
    node.run()
