#!/usr/bin/env python3
"""
Monoküler Visual Odometry Node
- Ön kameradan (/camera_front/image_raw) feature tracking ile VO hesaplar
- nav_msgs/Odometry olarak /vo/odom topic'ine yayınlar
- EKF'e beslenecek şekilde incremental odometry üretir

Kullanım:
  rosrun rover23_localization visual_odom.py
"""

import rospy
import cv2  # type: ignore
import numpy as np
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, Vector3
from cv_bridge import CvBridge
from tf.transformations import quaternion_from_euler, euler_from_quaternion
import tf
from math import sin, cos


class VisualOdometry:
    def __init__(self):
        rospy.init_node("visual_odom")

        self.bridge = CvBridge()

        # VO parametreleri
        self.min_features = rospy.get_param("~min_features", 200)
        self.scale_factor = rospy.get_param("~scale_factor", 1.0)  # mono VO scale belirsiz, EKF düzeltir

        # Kamera intrinsic - CameraInfo'dan güncellenecek
        self.fx = 554.254  # varsayılan, 640x480 + hfov=1.089 rad → fx = 640/(2*tan(1.089/2))
        self.fy = 554.254
        self.cx = 320.0
        self.cy = 240.0
        self.camera_matrix = np.array([
            [self.fx, 0, self.cx],
            [0, self.fy, self.cy],
            [0, 0, 1]
        ], dtype=np.float64)
        self.camera_initialized = False

        # Feature tracking
        self.prev_gray = None
        self.prev_kp = None

        # Pozisyon takip
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0

        # Zaman takip
        self.last_time = None

        # ORB feature detector (FAST + BRIEF)
        self.orb = cv2.ORB_create(nfeatures=self.min_features)

        # Lucas-Kanade optical flow parametreleri
        self.lk_params = dict(
            winSize=(21, 21),
            maxLevel=3,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01)
        )

        # Publisher
        self.odom_pub = rospy.Publisher("/vo/odom", Odometry, queue_size=10)

        # Subscriber
        rospy.Subscriber("/camera_front/camera_info_front", CameraInfo, self.camera_info_cb)
        rospy.Subscriber("/camera_front/image_raw", Image, self.image_cb)

        rospy.loginfo("[VO] Visual Odometry node başlatıldı")
        rospy.loginfo("[VO] Kamera topic: /camera_front/image_raw")
        rospy.loginfo("[VO] Çıkış topic: /vo/odom")

    def camera_info_cb(self, msg):
        """Kamera intrinsic parametrelerini CameraInfo'dan al"""
        if not self.camera_initialized:
            self.fx = msg.K[0]
            self.fy = msg.K[4]
            self.cx = msg.K[2]
            self.cy = msg.K[5]
            self.camera_matrix = np.array([
                [self.fx, 0, self.cx],
                [0, self.fy, self.cy],
                [0, 0, 1]
            ], dtype=np.float64)
            self.camera_initialized = True
            rospy.loginfo(f"[VO] Kamera parametreleri alındı: fx={self.fx:.1f}, fy={self.fy:.1f}")

    def detect_features(self, gray):
        """ORB ile feature noktaları bul"""
        kp = self.orb.detect(gray, None)
        if kp is not None and len(kp) > 0:
            pts = np.array([k.pt for k in kp], dtype=np.float32).reshape(-1, 1, 2)
            return pts
        return None

    def image_cb(self, msg):
        """Her kare geldiğinde VO hesapla"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logwarn(f"[VO] Image conversion hatası: {e}")
            return

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        current_time = msg.header.stamp

        # İlk kare
        if self.prev_gray is None:
            self.prev_gray = gray
            self.prev_kp = self.detect_features(gray)
            self.last_time = current_time
            return

        # Feature tracking yeterli değilse yeniden detect et
        if self.prev_kp is None or len(self.prev_kp) < 20:
            self.prev_kp = self.detect_features(gray)
            if self.prev_kp is None:
                self.prev_gray = gray
                return

        # Optical flow ile feature'ları takip et
        curr_kp, status, err = cv2.calcOpticalFlowPyrLK(
            self.prev_gray, gray, self.prev_kp, None, **self.lk_params
        )

        if curr_kp is None or status is None:
            self.prev_gray = gray
            self.prev_kp = self.detect_features(gray)
            return

        # İyi eşleşen noktaları filtrele
        good_mask = status.flatten() == 1
        prev_good = self.prev_kp[good_mask]
        curr_good = curr_kp[good_mask]

        if len(prev_good) < 8:  # Essential matrix için min 8 nokta
            self.prev_gray = gray
            self.prev_kp = self.detect_features(gray)
            return

        # Essential Matrix hesapla
        E, mask = cv2.findEssentialMat(
            curr_good, prev_good,
            self.camera_matrix,
            method=cv2.RANSAC,
            prob=0.999,
            threshold=1.0
        )

        if E is None or mask is None:
            self.prev_gray = gray
            self.prev_kp = self.detect_features(gray)
            return

        # Essential Matrix'ten R ve t çıkar
        inliers = mask.flatten() == 1
        _, R, t, mask_pose = cv2.recoverPose(
            E, curr_good[inliers], prev_good[inliers], self.camera_matrix
        )

        # dt hesapla
        dt = (current_time - self.last_time).to_sec()
        if dt <= 0 or dt > 1.0:  # Saçma dt değerlerini atla
            self.prev_gray = gray
            self.prev_kp = self.detect_features(gray)
            self.last_time = current_time
            return

        # Mono VO'da scale belirsiz - scale_factor ile çarp
        # EKF diğer sensörlerle düzeltecek
        dx = t[2][0] * self.scale_factor  # kamera z ekseni = ileri
        dy = -t[0][0] * self.scale_factor  # kamera x ekseni = sağ (ROS'ta sol pozitif)

        # Rotation'dan yaw değişimi çıkar
        # R matrisinden euler açıları
        sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
        if sy > 1e-6:
            dyaw = np.arctan2(-R[2, 0], sy)
        else:
            dyaw = 0.0

        # Global frame'e dönüştür
        self.x += dx * cos(self.yaw) - dy * sin(self.yaw)
        self.y += dx * sin(self.yaw) + dy * cos(self.yaw)
        self.yaw += dyaw

        # Hız hesapla
        vx = dx / dt
        vy = dy / dt
        vyaw = dyaw / dt

        # Odometry mesajı oluştur
        odom = Odometry()
        odom.header.stamp = current_time
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        # Pozisyon
        q = quaternion_from_euler(0, 0, self.yaw)
        odom.pose.pose = Pose(
            Point(self.x, self.y, 0),
            Quaternion(*q)
        )

        # Pose covariance - mono VO güvenilirliği düşük, yüksek covariance
        # [x, y, z, roll, pitch, yaw] × [x, y, z, roll, pitch, yaw]
        odom.pose.covariance = [
            0.5, 0, 0, 0, 0, 0,    # x
            0, 0.5, 0, 0, 0, 0,    # y
            0, 0, 99, 0, 0, 0,     # z (mono'da güvenilmez)
            0, 0, 0, 99, 0, 0,     # roll
            0, 0, 0, 0, 99, 0,     # pitch
            0, 0, 0, 0, 0, 0.1     # yaw
        ]

        # Hız
        odom.twist.twist = Twist(
            Vector3(vx, vy, 0),
            Vector3(0, 0, vyaw)
        )

        # Twist covariance
        odom.twist.covariance = [
            0.5, 0, 0, 0, 0, 0,
            0, 0.5, 0, 0, 0, 0,
            0, 0, 99, 0, 0, 0,
            0, 0, 0, 99, 0, 0,
            0, 0, 0, 0, 99, 0,
            0, 0, 0, 0, 0, 0.1
        ]

        self.odom_pub.publish(odom)

        # Sonraki iterasyon için güncelle
        self.prev_gray = gray
        self.last_time = current_time

        # Feature sayısı düşerse yeniden detect et
        remaining = curr_good[inliers] if np.any(inliers) else None
        if remaining is not None and len(remaining) > 20:
            self.prev_kp = remaining.reshape(-1, 1, 2)
        else:
            self.prev_kp = self.detect_features(gray)


if __name__ == '__main__':
    try:
        VisualOdometry()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
