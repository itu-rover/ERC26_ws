#!/usr/bin/env python3

# Respect to ancestors: alpogant & berkay & chatgpt

# Yaw angle and x velocity are sending to embedded system via serial
# Wheel angular velocities ang gnss datas are receiving from embedded system via serial
# Handles the LED operation

import rospy 
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Float64MultiArray, String, Int32
from sensor_msgs.msg import Imu, NavSatFix
import serial
from binascii import unhexlify
import struct


class ControlVCU:
    def __init__(self):
        rospy.init_node("vcu_serial_node", anonymous=False)

        self.angular_z = 0.0
        self.linear_x = 0.0
        self.angular_dir = 0
        self.linear_dir = 0

        self.status = "TELEOP"
        self.led_color = "5"
        self.nav_lock = None
        self.success_timer = None
        self.last_auto_time = rospy.Time(0)

        self.serial = serial.Serial("/dev/ttyACM0", 115200, timeout=0.02) # Should have added a fixed name for microcontroller
        self.send_msg = ""
        self.recv_msg = ""
        self.wheel_speeds = [0,0,0,0]
        self.gnss = [0,0,0,0,0] # lat, long, yaw, cog, sog
        self.fix = NavSatFix()

        self.rate = rospy.Rate(10)
        rospy.loginfo("VCU communucation is established")

        rospy.Subscriber("/drive_system/twist", Twist, self.twist_cb)
        rospy.Subscriber("/drive_system/status", String, self.status_cb)

        # RViz'den goal geldiğinde LED'i otomatik AUTO'ya çevir
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.nav_goal_cb)
        # Navigasyon tamamlandığında LED'i SUCCESS'e çevir
        rospy.Subscriber("/locomove_base/is_reached", String, self.nav_reached_cb)

        self.rpm_publisher = rospy.Publisher("/drive_system/wheel_angular_velocities", Float64MultiArray, queue_size=10)
        self.pub_gnss = rospy.Publisher("/gnss_data", Float64MultiArray, queue_size=10)
        self.vcu_publisher = rospy.Publisher("/drive_system/vcu_data", String, queue_size=10)
        self.direction_pub = rospy.Publisher("/direction/data", Int32, queue_size=10)
        self.fix_pub = rospy.Publisher("/gps/fix", NavSatFix, queue_size=10)

        self.run()

    def run(self):
        rospy.loginfo("OPERATION Started")
        while not rospy.is_shutdown():
            self.rate.sleep()
            

            if self.angular_z is not None:
                self.send_msg = ""  # Clear send_msg before appending new message
                self.send_msg += "S"
                self.send_msg += str(self.angular_dir) # Yaw direction (0 or 1)
                self.send_msg += str(abs(int(float("{:.2f}".format(self.angular_z)) * 100))).zfill(3) # Yaw
                self.send_msg += str(self.linear_dir) # X direction (0 or 1)
                self.send_msg += str(abs(int(float("{:.3f}".format(self.linear_x)) * 1000))).zfill(4) # X
                self.send_msg += self.led_color  # Red "1" (AUTO), Blue "2" (TELEOP), Flashing Green "3" (SUCCESS), No led "4"
                self.send_msg += "F"
                print(f"message to stm: {self.send_msg}")
                self.serial.write(self.send_msg.encode())
            self.get_feedback()

    def get_feedback(self):
       # print("debud here")
        raw_data = 0
        raw_data = self.serial.read(1)
        if raw_data and raw_data[0] == 83:
            raw_data = raw_data + self.serial.read(58)
        # rospy.loginfo(raw_data)
        if(len(raw_data)==59):
            print("sufficant")
            if raw_data[0] == 83: #and raw_data[58] == 88:
                print("sufficant2")
                rospy.loginfo(f"rawdata: {raw_data}")
                try:
                    for i in range(4):
                        # Gömülü sistemden gelen veriler HEX string ("000000FF" vb.)
                        hex_str = raw_data[1 + i*8 : 9 + i*8].decode('ascii', errors='ignore').strip()
                        if not hex_str:
                            continue
                        
                        # Gömülü sistem Little Endian (LE) string yolladığı için string terstir ("41000000" gibi)
                        # Bu yüzden string'i ters çevirip ("00000014") okumamız gerekiyor:
                        hex_str_le = hex_str[::-1]
                        
                        # Hex string'i unsigned 32-bit integer olarak oku
                        val = int(hex_str_le, 16)
                        
                        # 32-bit Two's Complement (Negatif hızlar için)
                        if val >= 0x80000000:
                            val -= 0x100000000
                            
                        self.wheel_speeds[i] = float(val)
                except ValueError as e:
                    rospy.logwarn_throttle(1.0, f"VCU Serial Parse Error (HEX): {e}")
                    self.wheel_speeds = [0.0, 0.0, 0.0, 0.0]
                self.gnss[0] = struct.unpack("<i", raw_data[41:45])[0]* (1e-7)  #lat
                self.gnss[1] = struct.unpack("<i", raw_data[45:49])[0]* (1e-7)  #long
                self.gnss[2] = 0 #-int.from_bytes(data[21:23],byteorder='little') * (1e-4) #yaw
                self.gnss[3] = struct.unpack("<i", raw_data[49:53])[0]* (1e-5) #cog 
                self.gnss[4] = struct.unpack("<i", raw_data[53:57])[0]* (1e-3) #sog
                self.direction = 1 if (chr(raw_data[57]) == 'k') else -1
                #rospy.loginfo(f"wheel data: {self.wheel_speeds}")
                #rospy.loginfo(f"gnss data: {self.gnss}")
                self.pubm = Float64MultiArray()
                self.pubm.data = self.wheel_speeds
                self.rpm_publisher.publish(self.pubm)
                print(f"wheel speeds{self.wheel_speeds}")

                gnss_pub = Float64MultiArray()
                gnss_pub.data = self.gnss
                self.pub_gnss.publish(gnss_pub)
                print(f"gnss: {self.gnss}")

                vcu_data_pub = String()
                vcu_data_pub.data = self.recv_msg
                #self.vcu_publisher.publish(vcu_data_pub)   #To send the vcu data to ublox_odom.py
                #print(self.direction)
                self.direction_pub.publish(self.direction)

                self.fix.latitude = self.gnss[0] # lat
                self.fix.longitude = self.gnss[1] # long
                self.fix.header.frame_id = 'odom'
                self.current_time = rospy.Time.now()
                self.fix.header.stamp = self.current_time
                self.fix_pub.publish(self.fix)


    def twist_cb(self,data):
        self.linear_x = data.linear.x
        self.angular_z = data.angular.z

        if self.angular_z <= 0:
            self.angular_dir = 0
        else:
            self.angular_dir = 1

        if self.linear_x <= 0:
            self.linear_dir = 0
        else:
            self.linear_dir =1
    
    def status_cb(self,data:String):
        # Eger kilit "SUCCESS" ise ve yeni bir otonom veya manuel komut geldiyse kilidi kir:
        if self.nav_lock == "SUCCESS" and data.data in ["TELEOP", "OFF", "BLUE", "AUTO"]:
            self.nav_lock = None
            if self.success_timer:
                self.success_timer.shutdown()

        # "AUTO" komutu geldiginde her turlu otonom kilidini yenile! 
        if data.data == "AUTO":
            self.nav_lock = "AUTO"
            self.led_color = "1"
            self.last_auto_time = rospy.Time.now()

        # Eger kilit "AUTO" ise, TELEOP mesajlari kilidi kiramasin (spamlaniyor olabilir)
        # Sadece "OFF" veya "BLUE" kilidi kirabilir
        if self.nav_lock == "AUTO" and data.data in ["OFF", "BLUE"]:
            self.nav_lock = None

        if self.nav_lock is None:
            self.status = data.data
            if self.status == "TELEOP":
                self.led_color = "5"
            elif self.status == "AUTO":
                self.led_color = "1"
            elif self.status == "SUCCESS":
                self.led_color = "6"
            elif self.status == "BLUE":
                self.led_color = "2"
            elif self.status == "OFF":
                self.led_color = "4"

    def nav_goal_cb(self, data:PoseStamped):
        """RViz'den 2D Nav Goal gönderildiğinde LED'i AUTO (sarı) yap ve kilitle"""
        self.nav_lock = "AUTO"
        self.led_color = "1"
        rospy.loginfo("Nav goal received from RViz - LED locked to AUTO")

    def nav_reached_cb(self, data:String):
        """Navigasyon tamamlandığında LED'i SUCCESS (yeşil) yap ve 3 sn bekle"""
        # Eger son 1.5 saniye icinde yeni bir AUTO hedefi verildiyse (Race condition), 
        # bu eski SUCCESS mesajidir, yoksay!
        if rospy.Time.now() - self.last_auto_time < rospy.Duration(1.5):
            return

        if self.nav_lock == "AUTO" or self.nav_lock is None:
            self.nav_lock = "SUCCESS"
            self.led_color = "6"
            rospy.loginfo("Navigation completed - LED locked to SUCCESS for 3 seconds")
            
            if hasattr(self, 'success_timer') and self.success_timer is not None:
                self.success_timer.shutdown()
            
            # 3 saniye sonra normal moda (TELEOP) dön
            self.success_timer = rospy.Timer(rospy.Duration(3.0), self.clear_nav_lock, oneshot=True)

    def clear_nav_lock(self, event):
        self.nav_lock = None
        self.status = "TELEOP"
        self.led_color = "5"
        rospy.loginfo("Success timeout - LED returned to TELEOP")

if __name__ == "__main__":
    try:
        ControlVCU()
    except KeyboardInterrupt:
        rospy.signal_shutdown("Keyboard Interrupt")
