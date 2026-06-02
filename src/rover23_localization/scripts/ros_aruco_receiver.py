#!/usr/bin/env python3

import rospy
import tf
from geometry_msgs.msg import Twist
import socket
import struct
import math

# Ana bilgisayarin dinleyecegi UDP ayari (0.0.0.0 tum ag arayuzlerini dinler)
UDP_IP = "192.168.1.66" 
UDP_PORT = 5555

class RosArucoReceiver:
    def __init__(self):
        rospy.init_node('aruco_receiver_node', anonymous=True)
        
        # UDP Soketini kur
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_IP, UDP_PORT))
        rospy.loginfo(f"UDP Soketi baslatildi. {UDP_PORT} portundan ArUco verileri bekleniyor...")

        # Transform (TF) dinleyicisi
        self.aruco_listener = tf.TransformListener()
        # Odom ile base_link arasindaki TF baginin kurulmasini bekle
        self.aruco_listener.waitForTransform('/odom', '/base_link', rospy.Time(), rospy.Duration(10.0))
        
        # Spiral Search ve diger node'lari tetikleyecek Publisher
        self.pub_position = rospy.Publisher('/konum/taha', Twist, queue_size=10)
        
        self.run()

    def run(self):
        while not rospy.is_shutdown():
            try:
                # Maksimum 1024 byte'lik bir paket al
                data, addr = self.sock.recvfrom(1024)
                
                # Gelen veriyi struct ile double (8-byte) dizisine cevir
                count = len(data) // 8  
                
                if count == 4:
                    doubles = struct.unpack(f'{count}d', data)
                    marker_id = int(doubles[0])
                    t_x = doubles[1]
                    t_y = doubles[2]
                    t_z = doubles[3]
                    
                    try:
                        # Robotun o anki donus (yaw - gamma) acisini ogren
                        rot = self.aruco_listener.lookupTransform('/odom', '/base_link', rospy.Time(0))[1]
                        gamma = tf.transformations.euler_from_quaternion((rot[0], rot[1], rot[2], rot[3]))[2]
                        
                        # (ArucoSheesh mantigi ile) Koordinatlari robotun onune gore dondur
                        z_distance = (t_z - 3.75) * 0.9
                        x_distance = -t_x
                        
                        x_tri = -(z_distance * math.cos(gamma) + x_distance * -math.sin(gamma))
                        y_tri = -(z_distance * math.sin(gamma) + x_distance * math.cos(gamma))
                        
                        # Twist mesaji uzerinden Spiral Search algoritmamiza gonder
                        konuma = Twist()
                        konuma.linear.x = x_tri
                        konuma.linear.y = y_tri
                        konuma.linear.z = t_z
                        konuma.angular.x = marker_id
                        
                        self.pub_position.publish(konuma)
                        rospy.logwarn(f"ArUco Alindi! ID: {marker_id} | Mesafe X: {x_tri:.3f}, Y: {y_tri:.3f}")
                    
                    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
                        rospy.logerr(f"TF hatasi, robotun odom->base_link tfi yok mu?: {e}")
                else:
                    rospy.logwarn("Bozuk veya eksik UDP paketi alindi!")
            
            except Exception as e:
                rospy.logerr(f"Soket hatasi: {e}")
                
        self.sock.close()

if __name__ == '__main__':
    try:
        RosArucoReceiver()
    except rospy.ROSInterruptException:
        pass
