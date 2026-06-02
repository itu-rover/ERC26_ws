#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, MagneticField, JointState
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, Vector3
from std_msgs.msg import Float64MultiArray
from tf.transformations import quaternion_from_euler, euler_from_quaternion
import tf
from math import pi, sin, cos, atan2, degrees
import numpy as np

radius = 0.3

# calibration_params = np.load('/home/iturover/iturover23_ws/src/rover23_localization/scripts/calibration_params.npy', allow_pickle=True).item()

class ERC_Odometry():
    def __init__(self):
        rospy.init_node("erc_odom")

        self.odom = Odometry()
        self.imu = Imu()
        self.mag = MagneticField()

        self.odom_broadcaster = tf.TransformBroadcaster()

        self.pos = Point(0,0,0)
        self.vx = 0 
        self.vy = 0
        self.linear_accel = [0,0]
        self.roll = 0
        self.pitch = 0
        self.yaw = 0
        self.orientation = [0,0,0,1]
        self.wheels = [0.0,0.0,0.0,0.0]
        self.got_wheel_data = False  # Tekerlek verisi hiç geldi mi?
        self.debug_counter = 0
        self.open_loop_yaw = 0.0

        self.rate = rospy.Rate(10)
        self.current = rospy.Time.now()
        self.last = rospy.Time.now()

        self.imu_connected = False # IMU'dan veri gelip gelmediğini takip etmek için

        self.imu_sub = rospy.Subscriber("/imu/data", Imu, callback=self.imu_cb)
        # self.mag_sub = rospy.Subscriber("imu/mag", MagneticField, callback=self.mag_cb)

        # LIO-SAM ile çakışmayı önlemek için TF yayınlama opsiyonu
        self.publish_tf = rospy.get_param('~publish_tf', True)

        # Simülasyon: /joint_states'ten tekerlek hızı oku (Gazebo)
        # Gerçek rover: /drive_system/wheel_angular_velocities
        self.use_sim = rospy.get_param('~use_sim', True)
        if self.use_sim:
            rospy.loginfo("[erc_odom] SIM modu: /joint_states kullanılıyor")
            self.wheel_sub = rospy.Subscriber("/joint_states", JointState, callback=self.joint_state_cb)
        else:
            rospy.loginfo("[erc_odom] GERÇEK ROVER modu: /drive_system/wheel_angular_velocities kullanılıyor")
            self.wheel_sub = rospy.Subscriber("/drive_system/wheel_angular_velocities", Float64MultiArray, callback=self.wheel_cb)

        self.odom_pub = rospy.Publisher("/erc/odom", Odometry, queue_size=10)
        
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.cmd_sub = rospy.Subscriber("/cmd_vel", Twist, self.cmd_cb)
        self.cmd_sub2 = rospy.Subscriber("/drive_system/twist", Twist, self.cmd_cb)
        self.cmd_sub3 = rospy.Subscriber("/drive_systems/twist", Twist, self.cmd_cb)

        self.run()



    def imu_cb(self, msg:Imu):
        self.imu_connected = True
        self.imu = msg
        roll, pitch, _ = euler_from_quaternion([self.imu.orientation.x, self.imu.orientation.y, self.imu.orientation.z, self.imu.orientation.w])
        self.roll = roll
        self.pitch = pitch
        # YAW değerini pusuladan (quaternion) ALMIYORUZ!
        # Çünkü pusula bazen donuk kalıyor ve RViz'deki robot asla dönmüyor.
        # Gyro (angular_velocity.z) entegrasyonu yapacağız.
        self.orientation = quaternion_from_euler(self.roll, self.pitch, self.yaw)
        
    # def mag_cb(self, msg:MagneticField):
    #     self.mag = msg
    #     self.mag.magnetic_field.x = (msg.magnetic_field.x - calibration_params['offset_x']) / calibration_params['scale_x']
    #     self.mag.magnetic_field.y = (msg.magnetic_field.y - calibration_params['offset_y']) / calibration_params['scale_y']
        # rospy.loginfo(self.mag)

    def convert_rpm(self, rpm:float):          
        v_linear = (rpm/60) * (2*pi*radius)
        return v_linear

    def wheel_cb(self, msg:Float64MultiArray):
        """Gerçek rover: RPM cinsinden wheel angular velocities
        3 aşamalı filtre:
          1) Ham değer deadzone (abs < 50 → sıfırla)
          2) Dönüştürülmüş hız üst sınır (> 1.5 m/s → garbage, sıfırla)
          3) Dönüştürülmüş hız alt sınır (< 0.02 m/s → gürültü, sıfırla)
        """
        self.got_wheel_data = True
        vel = list(msg.data)
        for i in range(len(vel)):
            val = vel[i]
            
            # AŞAMA 1: Ham encoder deadzone — duruyorken gelen gürültüyü kes
            if abs(val) < 50: 
                self.wheels[i] = 0.0
                continue
            
            v_linear = self.convert_rpm(val / (64 * 7 * 10))
            
            # AŞAMA 2: Garbage filtresi — seri haberleşme çöpü (max 1.5 m/s)
            if abs(v_linear) > 1.5:
                rospy.logwarn_throttle(5, f"[erc_odom] Garbage tekerlek hızı filtrelendi: raw={val}, v={v_linear:.3f} m/s")
                self.wheels[i] = 0.0
                continue
                
            # AŞAMA 3: Minimum hız eşiği — duruyorken kalan ufak titreşimi kes
            if abs(v_linear) < 0.02:
                self.wheels[i] = 0.0
                continue
                
            self.wheels[i] = v_linear

    def joint_state_cb(self, msg:JointState):
        """Simülasyon: Gazebo /joint_states'ten wheel velocity oku (rad/s → m/s)"""
        self.got_wheel_data = True
        # Joint order: left_front, left_rear, right_front, right_rear
        joint_order = ['left_front_joint', 'left_rear_joint', 'right_front_joint', 'right_rear_joint']
        vel_map = dict(zip(msg.name, msg.velocity))
        for i, joint in enumerate(joint_order):
            if joint in vel_map:
                val = vel_map[joint]
                if np.isnan(val) or np.isinf(val):
                    val = 0.0
                # rad/s * radius = m/s
                v = val * radius
                # Simülasyonda da minimum eşik uygula
                if abs(v) < 0.01:
                    v = 0.0
                self.wheels[i] = v

    def cmd_cb(self, msg:Twist):
        self.cmd_vx = msg.linear.x
        self.cmd_wz = msg.angular.z

    def calculate_heading(self):
        heading = atan2(self.mag.magnetic_field.y, self.mag.magnetic_field.x)
        heading_degrees = degrees(heading)
        
        if heading_degrees < 0:
            heading_degrees += 130 #360

        return heading_degrees

    def negate_gravity(self):
        self.linear_accel[0] = self.imu.linear_acceleration.x - (9.81 * sin(self.pitch))
        self.linear_accel[1] = self.imu.linear_acceleration.y - (9.81 * sin(self.roll))
        
        # rospy.loginfo(f"\n roll = {self.roll:3f} \n pitch = {-self.pitch:.3f} \n yaw = {self.yaw:.3f}")\
        # rospy.loginfo(f"\n ax = {(self.linear_accel[0]):3f} --- {(self.imu.linear_acceleration.x):3f} \n ay = {self.linear_accel[1]:.3f} --- {(self.imu.linear_acceleration.y):3f}")
        


    def run(self):
        while not rospy.is_shutdown():
            self.current = rospy.Time.now()
            
            # Eğer saat henüz başlamadıysa bekle (sim_time kullanımı için)
            if self.current.to_sec() == 0:
                self.rate.sleep()
                continue
                
            # İlk döngüde dt'nin sıçramasını engellemek için
            if self.last.to_sec() == 0:
                self.last = self.current
                
            dt = (self.current - self.last).to_sec()
            
            # Zamanın geri gitmesi veya aşırı büyük dt durumlarında koruma
            if dt < 0 or dt > 1.0:
                rospy.logwarn(f"[erc_odom] Geçersiz dt algılandı: {dt}. Odom güncellenmiyor.")
                self.last = self.current
                self.rate.sleep()
                continue

            self.negate_gravity()

            v_avg = 0
            for vel in self.wheels:
                v_avg += vel
            v_avg /= 4

            # YAW ENTEGRASYONU (IMU veya OPEN LOOP FALLBACK):
            # Eğer IMU'dan '/imu/data' topiğine veri geliyorsa gyro kullan,
            # Eğer IMU kapalıysa veya kablosu koptuysa, planlayıcının dönüş komutunu (cmd_wz) kullan!
            if self.imu_connected and self.imu is not None:
                self.yaw += self.imu.angular_velocity.z * dt
                self.orientation = quaternion_from_euler(self.roll, self.pitch, self.yaw)
            else:
                # IMU'dan ses yok! Açık döngü (Open-Loop) dönüş tahmini yapıyoruz.
                self.yaw += self.cmd_wz * dt
                self.orientation = quaternion_from_euler(0, 0, self.yaw)

            self.vx = v_avg * cos(self.yaw)
            self.vy = v_avg * sin(self.yaw) 
            
            if np.isnan(self.vx) or np.isinf(self.vx): self.vx = 0.0
            if np.isnan(self.vy) or np.isinf(self.vy): self.vy = 0.0

            # Son aşama: çok küçük hızları sıfırla (drift koruması)
            if abs(self.vx) < 0.005: self.vx = 0.0
            if abs(self.vy) < 0.005: self.vy = 0.0

            # OPEN LOOP ODOMETRY KORUMASI (Sadece X/Y Ekseni İçin):
            # Eğer tekerlek hızları sıfır geliyorsa ama robot komut alıyorsa (cmd_vel),
            # tekerlek verisi bozuk demektir. Bu durumda odom'u komutlardan ilerlet.
            # YAW dönüşünü IMU'ya bırakıyoruz ki Lidar verileri haritada kaymasın!
            if self.vx == 0.0 and self.vy == 0.0 and (abs(self.cmd_vx) > 0.01 or abs(self.cmd_wz) > 0.01):
                self.vx = self.cmd_vx * cos(self.yaw)
                self.vy = self.cmd_vx * sin(self.yaw)

            # Maksimum hız sınırı
            self.vx = max(min(self.vx, 1.5), -1.5)
            self.vy = max(min(self.vy, 1.5), -1.5)

            self.pos.x += (self.vx * dt) 
            self.pos.y += (self.vy * dt)
            
            # Pos değerlerinin NaN olmasını engelle
            if np.isnan(self.pos.x) or np.isinf(self.pos.x): self.pos.x = 0.0
            if np.isnan(self.pos.y) or np.isinf(self.pos.y): self.pos.y = 0.0

            # Debug log: her 5 saniyede bir pozisyon ve hız durumunu yazdır
            self.debug_counter += 1
            if self.debug_counter % 50 == 0:
                rospy.loginfo(f"[erc_odom] pos=({self.pos.x:.3f}, {self.pos.y:.3f}) | "
                              f"v=({self.vx:.4f}, {self.vy:.4f}) | "
                              f"wheels={[f'{w:.4f}' for w in self.wheels]} | "
                              f"yaw={self.yaw:.3f} | got_data={self.got_wheel_data}")

            self.odom.header.frame_id = "odom"
            self.odom.child_frame_id = "base_link"
            self.odom.header.stamp = self.current

            self.odom.pose.pose = Pose(self.pos, Quaternion(self.orientation[0], self.orientation[1], self.orientation[2], self.orientation[3]))
            # self.odom.pose.pose = Pose(self.pos, Quaternion(self.imu.orientation.x, self.imu.orientation.y, self.imu.orientation.z, self.imu.orientation.w))
            self.odom.twist.twist = Twist(Vector3(self.vx, self.vy, 0), Vector3(self.imu.angular_velocity.x, self.imu.angular_velocity.y, self.imu.angular_velocity.z))

            self.odom_pub.publish(self.odom)

            # LIO-SAM çalışıyorsa kendi odom->base_link TF'ini yayınlar.
            # LIO-SAM çalışmıyorsa fallback olarak buradaki TF kullanılır.
            if self.publish_tf:
                self.odom_broadcaster.sendTransform((self.pos.x, self.pos.y, self.pos.z), 
                                                    self.orientation,
                                                    self.current,
                                                    "base_link",
                                                    "odom")

            self.last = self.current
            self.rate.sleep()



if __name__ == '__main__':
    ERC_Odometry()

