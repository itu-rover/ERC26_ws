import numpy as np
import time

class EKFRoverYaw:
    def __init__(self, imu_noise=0.05, cog_noise=0.2):
        # Durum vektörü: [yaw]
        self.x = np.array([0.0])
        
        # Hata kovaryans matrisi (Güven seviyesi)
        self.P = np.array([1.0])
        
        # Sensörlerin gürültü karakteristikleri
        self.R_imu = imu_noise  # IMU ne kadar güvenilir?
        self.R_cog = cog_noise  # COG ne kadar güvenilir?
        
    def normalize_angle(self, angle):
        return (angle + np.pi) % (2 * np.pi) - np.pi

    def update_imu(self, imu_yaw):
        z = imu_yaw
        y = self.normalize_angle(z - self.x[0]) # İnovasyon
        
        # Kalman Kazancı ve Güncelleme
        S = self.P + self.R_imu
        K = self.P / S
        
        self.x[0] = self.normalize_angle(self.x[0] + K * y)
        self.P = (1 - K) * self.P

    def update_cog(self, cog_yaw, speed):

        if speed < 0.5: # 0.5 m/s altındaki hızlarda COG'u görmezden gel
            return

        z = cog_yaw
        y = self.normalize_angle(z - self.x[0])
        
        S = self.P + self.R_cog
        K = self.P / S
        
        self.x[0] = self.normalize_angle(self.x[0] + K * y)
        self.P = (1 - K) * self.P

    def get_yaw(self):
        return self.x[0]