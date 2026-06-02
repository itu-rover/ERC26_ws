import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R
import math
import socket
import struct

# ======================================================================
# RASPBERRY PI ICIN SAF PYTHON ARUCO SENDER (ROS YOK)
# Bu dosyayi Raspberry Pi'ye kopyalayin ve calistirin.
# =============================================a=========================

# ANA BILGISAYARIN (ROS NOETIC OLAN BILGISAYARIN) IP ADRESI
# BURAYI KENDI AGINIZA GORE DEGISTIRIN
UDP_IP = "192.168.1.5" 
UDP_PORT = 5555

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
aruco_marker_side_length = 0.150   

class RaspiAruco:
    def __init__(self):
        # KAMERA PORTUNUZU SECIN (Genelde 0 veya 2 olur)
        self.cap = cv2.VideoCapture(2)
        
        # IMX Veya Logitech C922 Kamera Kalibrasyon Matrisi (ArucoSheesh'ten alindi)
        self.mtx = np.array([[435.103843, 0.0, 335.619927],
                                [0.0, 436.047543, 316.171525],
                                [0.0, 0.0, 1.0]], dtype=np.float32)
        
        self.dst = np.array([-0.324697 , 0.064736, -0.009324, -0.003908, 0.0], dtype=np.float32)

        # ArUco Tanımlamaları
        try:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
            self.aruco_params = cv2.aruco.DetectorParameters()
            # Ubuntu 24.04 OpenCV (4.9+) paketindeki Python Wrapper'da, parametrelere elle
            # mudahale etmek ARM64 islemcilerde memory corruption (Segfault) yapiyor!
            # Bu yuzden adaptiveThresh vs. ayarlarini sildik, varsayilan ayarlari kullanacagiz.
            # (Merak etme, varsayilan ayarlar 15cm'lik ArUco'yu rahatlikla gorur).
            
        except Exception as e:
            print("ArUco parametreleri ayarlanirken hata:", e)

    def euler_from_quaternion(self, x, y, z, w):
        """
        Convert a quaternion to Euler angles (roll, pitch, yaw)
        """
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = math.atan2(t0, t1)
        
        t2 = +2.0 * (w * y - z * x)
        t2 = min(max(t2, -1.0), 1.0)  # clamp t2 to the range [-1, 1]
        pitch_y = math.asin(t2)
        
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)
        
        return roll_x, pitch_y, yaw_z

    def aruco_tfFinder(self, img):
        if img is None or img.size == 0:
            return [False, 0.0, 0.0, 0.0, 0.0]

        try:
            img_undistorted = cv2.undistort(img, self.mtx, self.dst)
            
            # OpenCV 4.7+ ve altı için uyumluluk
            if hasattr(cv2.aruco, 'ArucoDetector'):
                detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
                corners, marker_ids, rejected = detector.detectMarkers(img_undistorted)
            else:
                corners, marker_ids, rejected = cv2.aruco.detectMarkers(
                    img_undistorted, self.aruco_dict, parameters=self.aruco_params)
            if marker_ids is not None:
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corners, aruco_marker_side_length, self.mtx, self.dst
                )
                if len(img.shape) == 2:
                    height, width = img.shape
                    channels = 1
                else:
                    height, width, channels = img.shape
                center_x = width // 2
                center_y = height // 2

                for i, marker_id in enumerate(marker_ids):
                    marker_corners = corners[i][0]  
                    aruco_center_x = int(np.mean(marker_corners[:, 0]))
                    aruco_center_y = int(np.mean(marker_corners[:, 1]))
                    ratio_x = aruco_center_x / width
                    ratio_y = aruco_center_y / height
                    ratio_y_extended = int(ratio_y * 1000)
                    
                    transform_translation_x = tvecs[i][0][0]
                    transform_translation_y = tvecs[i][0][1]
                    transform_translation_z = tvecs[i][0][2]

                    rotation_matrix = np.eye(4)
                    rotation_matrix[0:3, 0:3] = cv2.Rodrigues(np.array(rvecs[i][0]))[0]
                    r = R.from_matrix(rotation_matrix[0:3, 0:3])
                    quat = r.as_quat()   
                    
                    transform_rotation_x = quat[0] 
                    transform_rotation_y = quat[1] 
                    transform_rotation_z = quat[2] 
                    transform_rotation_w = quat[3] 

                    roll_x, pitch_y, yaw_z = self.euler_from_quaternion(
                        transform_rotation_x, transform_rotation_y, transform_rotation_z, transform_rotation_w
                    )
                    
                    roll_x = math.degrees(roll_x)
                    pitch_y = math.degrees(pitch_y)
                    yaw_z = math.degrees(yaw_z)
                    if marker_id != 0:
                        return [True, float(marker_id[0]), float(transform_translation_x), float(transform_translation_y), float(transform_translation_z)]
                    else:
                        return [False, 0.0, 0.0, 0.0, 0.0]
            else:
                return [False, 0.0, 0.0, 0.0, 0.0]
        except Exception as e:
            print(f"An error occurred: {e}")
            return [False, 0.0, 0.0, 0.0, 0.0]

    def run(self):
        print(f"Kamera basladi. Veriler ROS Bilgisayarina ({UDP_IP}:{UDP_PORT}) gonderiliyor...")
        while True:
            ret, frame = self.cap.read()
            if not ret:
                continue
                
            data = self.aruco_tfFinder(frame)
            if data[0]:
                marker_id = data[1]
                t_x = data[2]
                t_y = data[3]
                t_z = data[4]
                
                print(f"ArUco Bulundu! ID: {int(marker_id)} | X: {t_x:.3f}, Y: {t_y:.3f}, Z: {t_z:.3f}")
                
                # Veriyi struct ile 4 tane double (float64) olacak sekilde paketliyoruz (id, x, y, z)
                packed_data = struct.pack('4d', marker_id, t_x, t_y, t_z)
                
                # UDP uzerinden gonder
                sock.sendto(packed_data, (UDP_IP, UDP_PORT))
                
            # Ekranda goruntuyu gormek istersen alttaki 3 satirin yorumunu kaldirabilirsin:
            # cv2.imshow("Raspberry Pi Camera", frame)
            # if cv2.waitKey(1) & 0xFF == ord('q'):
            #     break

if __name__ == '__main__':
    raspi = RaspiAruco()
    raspi.run()
