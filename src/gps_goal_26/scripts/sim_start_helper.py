#!/usr/bin/env python3
"""
Simülasyon için ara_gaz.py + publish_origin.py yerine geçen yardımcı node.
Yayınladıkları:
  /odom_start      → Float32(1.0)     (gps_goal_controller bekliyor)
  /initial_cog     → Float32(0.0)     (gps_goal_controller bekliyor)
  /local_xy_origin → PoseStamped      (gps_goal_controller bekliyor)
"""

import rospy
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix

class SimStartHelper:
    def __init__(self):
        rospy.init_node("sim_start_helper")

        self.gps_fix = None

        self.odom_start_pub  = rospy.Publisher("/odom_start",      Float32,      queue_size=5, latch=True)
        self.initial_cog_pub = rospy.Publisher("/initial_cog",     Float32,      queue_size=5, latch=True)
        self.origin_pub      = rospy.Publisher("/local_xy_origin",  PoseStamped,  queue_size=5, latch=True)

        rospy.loginfo("[sim_start_helper] GPS fix bekleniyor (/gps/fix)...")
        self.gps_fix = rospy.wait_for_message("/gps/fix", NavSatFix, timeout=10.0)

        self.publish_all()

        # Sürekli yayınlamaya devam et (latch olduğu için geç başlayanlar da alabilsin)
        rate = rospy.Rate(1)
        while not rospy.is_shutdown():
            self.publish_all()
            rate.sleep()

    def publish_all(self):
        # 1. odom_start: sürmeye hazır
        self.odom_start_pub.publish(Float32(1.0))

        # 2. initial_cog: simülasyonda başlangıçta kuzey yönü (0 derece)
        self.initial_cog_pub.publish(Float32(0.0))

        # 3. local_xy_origin: rover'ın GPS başlangıç konumu
        if self.gps_fix is not None:
            origin = PoseStamped()
            origin.header.stamp    = rospy.Time.now()
            origin.header.frame_id = "odom"
            origin.pose.position.x = self.gps_fix.latitude
            origin.pose.position.y = self.gps_fix.longitude
            origin.pose.position.z = 0.0
            origin.pose.orientation.w = 1.0
            self.origin_pub.publish(origin)
            rospy.loginfo_throttle(10, f"[sim_start_helper] Origin: lat={self.gps_fix.latitude:.6f}, lon={self.gps_fix.longitude:.6f}")


if __name__ == "__main__":
    try:
        SimStartHelper()
    except rospy.ROSInterruptException:
        pass
