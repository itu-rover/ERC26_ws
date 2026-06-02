import numpy as np
import time

class EKFRover:
    def __init__(self):
        # state: [x_pos, y_pos, speed, yaw]
        self.x = np.zeros((4, 1))
        self.t = time.time()
        
        # P: Covariance Matrice
        self.P = np.eye(4)
        
        # Q: Process Noice
        self.Q = np.diag([0.1, 0.1, 0.1, 0.05])
        
        # R: Measurement Noise
        self.R = np.diag([0.5, 0.5, 0.1])

    def predict(self, accel_x, yaw_input, direction):
        
        self.x[3, 0] = yaw_input
        v = self.x[2, 0]
        yaw = self.x[3, 0]
        dt = time.time() - self.t
        self.x[2, 0] += (accel_x * dt)
        self.x[0, 0] += v * np.cos(yaw) * dt
        self.x[1, 0] += v * np.sin(yaw) * dt

        # Jacobian Matrice (A)
        # Linearization
        A = np.array([
            [1, 0, np.cos(yaw) * dt * direction, 0],
            [0, 1, np.sin(yaw) * dt * direction, 0],
            [0, 0, 1,                0],
            [0, 0, 0,                1]
        ])
        self.P = A @ self.P @ A.T + self.Q
        self.t = time.time()

    def update(self, z):
        """Fix prediction with oobservation vector (z)"""
        # z: [measured_x, measured_y] 
        
        # 1. Ölçüm Matrisi Jacobian (H)
        # Sadece x ve y'yi ölçtüğümüzü varsayıyoruz
        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 1, 0]
        ])

        z_pred = H @ self.x
        y = z - z_pred

        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P

        return self.x[0, 0], self.x[1, 0]