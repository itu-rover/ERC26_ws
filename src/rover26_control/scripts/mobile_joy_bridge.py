#!/usr/bin/env python3
# @author ahmetuzoglu
import rospy
import socket
import json
import time
import sys
from sensor_msgs.msg import Joy

UDP_IP = "0.0.0.0"   
UDP_PORT = 4444      
TIMEOUT = 0.5        

class MobileJoyBridge:
    def __init__(self):
        rospy.init_node("mobile_joy_bridge", anonymous=True)
        self.joy_pub = rospy.Publisher("/joy", Joy, queue_size=10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_IP, UDP_PORT))
        self.sock.setblocking(False) 

        self.joy_msg = Joy()
        self.joy_msg.axes = [0.0] * 8
        self.joy_msg.buttons = [0] * 12
        
        self.last_packet_time = time.time()
        self.last_print_time = time.time()
        self.is_connected = False
        
        self.rate = rospy.Rate(30) # 

        print("\n" + "="*50)
        print("🚀 ITU ROVER - MOBILE BRIDGE (DRIVE + ARM)")
        print(f"📡 Port: {UDP_PORT} | Hız: 30Hz")
        print("Waiting for connection...")
        print("="*50 + "\n")
        
        self.run()

    def run(self):
        while not rospy.is_shutdown():
            try:
                got_data = False
                while True:
                    try:
                        data_raw, addr = self.sock.recvfrom(1024)
                        self.last_packet_time = time.time()
                        self.is_connected = True
                        
                        msg = json.loads(data_raw.decode('utf-8'))
                        self.update_joy_message(msg)
                        got_data = True
                    except BlockingIOError:
                        break 
                
            except Exception as e:
                rospy.logerr(f"Hata: {e}")

            if time.time() - self.last_packet_time > TIMEOUT:
                if self.is_connected:
                    print("\n⚠️  BAĞLANTI KESİLDİ! (Robot Durduruluyor)")
                    self.is_connected = False
                self.reset_joy_message()

            self.joy_msg.header.stamp = rospy.Time.now()
            self.joy_pub.publish(self.joy_msg)

            self.print_status()

            self.rate.sleep()

    def update_joy_message(self, msg):
        """Telefondan gelen JSON'ı ROS Joy mesajına çevirir"""
        
        lin = float(msg.get('lin', 0.0))
        ang = float(msg.get('ang', 0.0))
        is_turbo = msg.get('turbo', False)

        self.joy_msg.axes[0] = ang
        self.joy_msg.axes[1] = lin
        self.joy_msg.buttons = [0] * 12 
        
        if is_turbo:
            self.joy_msg.buttons[5] = 1 
        elif abs(lin) > 0.05 or abs(ang) > 0.05:
            self.joy_msg.buttons[4] = 1 

        arm_data = msg.get('arm', [0]*6)
        
        for i in range(6):
            if i < len(arm_data):
                self.joy_msg.axes[i+2] = float(arm_data[i])

    def reset_joy_message(self):
        """Bağlantı koparsa her şeyi sıfırlar"""
        self.joy_msg.axes = [0.0] * 8
        self.joy_msg.buttons = [0] * 12

    def print_status(self):
        """Terminale havalı bilgi çubuğu basar"""
        if time.time() - self.last_print_time < 0.2:
            return

        if self.is_connected:
            mode = "🚀 TURBO" if self.joy_msg.buttons[5] else "🐢 NORMAL"
            
            lin = self.joy_msg.axes[1]
            ang = self.joy_msg.axes[0]
            
            arm_vals = [int(self.joy_msg.axes[i]) for i in range(2, 8)]
            
            sys.stdout.write(f"\r[BAĞLI] {mode} | DRV: {lin:>5.2f} / {ang:>5.2f} | ARM: {arm_vals}   ")
            sys.stdout.flush()
        
        self.last_print_time = time.time()

if __name__ == "__main__":
    try:
        MobileJoyBridge()
    except rospy.ROSInterruptException:
        pass
