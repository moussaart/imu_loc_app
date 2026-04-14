import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import navpy

def simulate_imu_data():
    # Parameters from test.py
    duration = 4 * np.pi
    num_points = 1000
    t = np.linspace(0, duration, num_points)
    dt = duration / num_points
    
    radius = 10
    pitch = 0.5
    
    # 1. Generate Ground Truth Trajectory (Exact match to test.py)
    pos_gt = np.zeros((len(t), 3))
    pos_gt[:, 0] = radius * np.cos(t)
    pos_gt[:, 1] = radius * np.sin(t)
    pos_gt[:, 2] = pitch * t
    
    # 2. Derive ideal velocity and acceleration in World Frame
    # Since we use 't' as time in test.py, omega is 1.0
    vel_gt = np.zeros((len(t), 3))
    vel_gt[:, 0] = -radius * np.sin(t)
    vel_gt[:, 1] = radius * np.cos(t)
    vel_gt[:, 2] = pitch
    
    acc_gt = np.zeros((len(t), 3))
    acc_gt[:, 0] = -radius * np.cos(t)
    acc_gt[:, 1] = -radius * np.sin(t)
    acc_gt[:, 2] = 0.0 # Constant vertical velocity means 0 vertical accel
    
    # 3. Simulate IMU body-frame measurements
    # We need orientation to transform world-accel to body-accel
    # For a circle, let's assume the device "faces" the tangent or remains aligned with world?
    # Let's keep it simple: Device align matches world frame for now, 
    # but we will add rotation to make it interesting.
    
    # Orientation: Heading follows circle, Pitch follows Z-derivative? 
    # Let's just use a fixed identity orientation for the "simplest" 3D movement test 
    # but include the gravity vector.
    
    g = 9.80665
    imu_acc = acc_gt + np.array([0, 0, g]) # Add gravity
    
    # Add some noise
    imu_acc += np.random.normal(0, 0.05, imu_acc.shape)
    
    # Simple Gyro (0 since orientation is constant in world frame for this test)
    imu_gyro = np.zeros_like(acc_gt) 
    imu_gyro += np.random.normal(0, 0.01, imu_gyro.shape)
    
    # Magnetometer (Fixed field)
    imu_mag = np.tile([18.0, 0.0, -45.0], (len(t), 1))
    imu_mag += np.random.normal(0, 0.5, imu_mag.shape)
    
    return t, imu_acc, imu_gyro, imu_mag, pos_gt

class PaperEkfTrackerPy:
    def __init__(self, dt):
        self.dt = dt
        self.g = 9.80665
        
        # States for X, Y, Z (Pos, Vel, Acc)
        self.X = [np.zeros(3), np.zeros(3), np.zeros(3)]
        self.P = [np.eye(3), np.eye(3), np.eye(3)]
        
        self.Q = np.eye(3) * 0.01
        self.R = np.eye(3) * 0.1
        
        self.prev_raw_acc_world = np.zeros(3)
        self.prev_filtered_acc_world = np.zeros(3)
        self.prev_vel_world = np.zeros(3)
        self.prev_disp_world = np.zeros(3)
        self.prev_jerk = np.zeros(3)
        
        # Integration logic needs the first pos to match sim maybe?
        # No, start at 0 and we'll compare shape/relative.
        
    def box_filter(self, val, prev, alpha=0.9):
        return alpha * prev + (1 - alpha) * val

    def update(self, raw_acc_body, gyro_body, dt):
        # Module 2: Gravity Removal (Assume identity rotation for now as per sim)
        # In real life DCM is used here.
        lax = raw_acc_body[0]
        lay = raw_acc_body[1]
        laz = raw_acc_body[2] - self.g
        
        world_acc_current = np.array([lax, lay, laz])
        
        # Module 3: Jerk Integration
        jerk = (world_acc_current - self.prev_raw_acc_world) / dt
        acc_mod3 = self.prev_filtered_acc_world + (self.prev_jerk + jerk) * 0.5 * dt
        vel_mod3 = self.prev_vel_world + (self.prev_filtered_acc_world + acc_mod3) * 0.5 * dt
        disp_mod3 = self.prev_disp_world + (self.prev_vel_world + vel_mod3) * 0.5 * dt
        
        # Module 4: EKF for each axis
        pos_out = np.zeros(3)
        for i in range(3):
            # i=0 (X), 1 (Y), 2 (Z)
            self.X[i], self.P[i] = self.apply_ekf(self.X[i], self.P[i], 
                                                disp_mod3[i], vel_mod3[i], acc_mod3[i])
            pos_out[i] = self.X[i][0]
            
        # Update prevs
        self.prev_raw_acc_world = world_acc_current.copy()
        self.prev_jerk = jerk.copy()
        self.prev_filtered_acc_world = acc_mod3.copy()
        self.prev_vel_world = vel_mod3.copy()
        self.prev_disp_world = disp_mod3.copy()
        
        return pos_out

    def apply_ekf(self, X, P, m_p, m_v, m_a):
        dt = self.dt
        F = np.array([
            [1, dt, 0.5*dt**2],
            [0, 1, dt],
            [0, 0, 1]
        ])
        
        # Predict
        x_pred = F @ X
        p_pred = F @ P @ F.T + self.Q
        
        # Update
        Z = np.array([m_p, m_v, m_a])
        Y = Z - x_pred
        S = p_pred + self.R
        K = p_pred @ np.linalg.inv(S)
        
        X_new = x_pred + K @ Y
        P_new = (np.eye(3) - K) @ p_pred
        
        return X_new, P_new

# Run simulation
times, imu_acc, imu_gyro, imu_mag, pos_gt = simulate_imu_data()
dt = times[1] - times[0]

# Process with Tracker
tracker = PaperEkfTrackerPy(dt=dt)
pos_est = np.zeros((len(times), 3))

# Align start
tracker.prev_disp_world = pos_gt[0].copy()
tracker.X[0][0] = pos_gt[0][0]
tracker.X[1][0] = pos_gt[0][1]
tracker.X[2][0] = pos_gt[0][2]

for i in range(len(times)):
    pos_est[i] = tracker.update(imu_acc[i], imu_gyro[i], dt)

# Plotting
fig = plt.figure(figsize=(12, 8))
ax = fig.add_subplot(111, projection='3d')

ax.plot(pos_gt[:, 0], pos_gt[:, 1], pos_gt[:, 2], 'g-', label='Ground Truth (World)')
ax.plot(pos_est[:, 0], pos_est[:, 1], pos_est[:, 2], 'r--', label='EKF Reconstructed')

ax.set_xlabel('X (m)')
ax.set_ylabel('Y (m)')
ax.set_zlabel('Z (m)')
ax.set_title('3D Position Reconstruction (Circle + Sinusoid Z)')
ax.legend()

plt.savefig('imu_reconstruction.png')
print("Simulation complete. Plot saved as imu_reconstruction.png")
plt.show() # Can't show in this environment, but will save.
