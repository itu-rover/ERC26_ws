#!/usr/bin/env python3

import rospy
import math
from sensor_msgs.msg import NavSatFix, JointState
from std_msgs.msg import Float64MultiArray, Int32

class DataHandler:
    def __init__(self):
        rospy.init_node("data_handler_node")

        self.prev_lat = None
        self.prev_lon = None
        self.prev_time = None
        self.cog = 0
        self.sog = 0

        self.wheel_speeds = [0,0,0,0]
        self.gnss = [0,0,0,0,0] # lat, long, yaw, cog, sog

        self.pub_gnss = rospy.Publisher("/gnss_data", Float64MultiArray, queue_size=10)
        self.direction_pub = rospy.Publisher("/direction/data", Int32, queue_size=10)
        self.rpm_publisher = rospy.Publisher("/drive_system/wheel_angular_velocities", Float64MultiArray, queue_size=10)

        rospy.Subscriber("/gps/fix", NavSatFix, self.gps_sub)
        rospy.Subscriber("/joint_states", JointState, self.joint_callback)
        

    def haversine(self, lat1, lon1, lat2, lon2):
        R = 6371000  # Earth radius (meters)

        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)

        a = math.sin(dphi/2)**2 + \
            math.cos(phi1) * math.cos(phi2) * math.sin(dlambda/2)**2

        return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1-a))

    def bearing(self, lat1, lon1, lat2, lon2):
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        dlambda = math.radians(lon2 - lon1)

        y = math.sin(dlambda) * math.cos(phi2)
        x = math.cos(phi1)*math.sin(phi2) - \
            math.sin(phi1)*math.cos(phi2)*math.cos(dlambda)

        brng = math.degrees(math.atan2(y, x))
        return (brng + 360) % 360  # 0-360°

    def gps_sub(self, data):
        lat = data.latitude
        lon = data.longitude
        current_time = data.header.stamp.to_sec()
        

        if self.prev_lat is not None:

            distance = self.haversine(self.prev_lat, self.prev_lon, lat, lon)
            dt = current_time - self.prev_time

            if dt > 0:
                self.sog = distance / dt  # m/s
                self.cog = self.bearing(self.prev_lat, self.prev_lon, lat, lon)

                # rospy.loginfo(f"SOG: {self.sog:.2f} m/s | COG: {self.cog:.2f} deg")

        self.prev_lat = lat
        self.prev_lon = lon
        self.prev_time = current_time
        self.gnss[0] = lat
        self.gnss[1] = lon
        self.gnss[2] = 0
        self.gnss[3] = self.cog
        self.gnss[4] = self.sog
        gnss_pub = Float64MultiArray()
        gnss_pub.data = self.gnss
        self.pub_gnss.publish(gnss_pub)

    def joint_callback(self, msg):
        names = msg.name
        velocities = msg.velocity  # rad/s

        wheel_data = dict(zip(names, velocities))

        # Angular velocities (rad/s)
        lf = wheel_data.get("left_front_joint", 0.0)
        lr = wheel_data.get("left_rear_joint", 0.0)
        rf = wheel_data.get("right_front_joint", 0.0)
        rr = wheel_data.get("right_rear_joint", 0.0)
        self.wheel_speeds[0] = lf
        self.wheel_speeds[1] = lr
        self.wheel_speeds[2] = rf
        self.wheel_speeds[3] = rr

        self.pubm = Float64MultiArray()
        self.pubm.data = self.wheel_speeds
        self.rpm_publisher.publish(self.pubm)

        if any(x >= 0 for x in self.wheel_speeds):
            self.direction = 1
        else:
            self.direction = -1

        self.direction_pub.publish(self.direction)




if __name__ == "__main__":
    DataHandler()
    rospy.spin()
