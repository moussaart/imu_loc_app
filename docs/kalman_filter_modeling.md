# Mathematical Modeling of the Adaptive ImuKalmanFilter

This document provides a formal mathematical description of the orientation estimation filter implemented in `lib/kalman_filter.dart`. The filter uses a multi-axis Adaptive Kalman Filter (AKF) to fuse data from a 3-axis accelerometer, 3-axis gyroscope, and 3-axis magnetometer.

## 1. Problem Formulation

The objective is to estimate the attitude (orientation) of a device—represented by Euler angles ($\phi, \theta, \psi$) for Roll, Pitch, and Yaw—while dynamically compensating for gyroscope bias and varying sensor noise conditions.

### 1.1 State Space Representation
For each axis (e.g., Pitch), we define a two-element state vector $\mathbf{x}_k$:

$$\mathbf{x}_k = \begin{bmatrix} \alpha_k \\ \beta_k \end{bmatrix}$$

Where:
- $\alpha_k$ is the estimated angle at time step $k$.
- $\beta_k$ is the estimated gyroscope bias at time step $k$.

## 2. Process Model (Prediction)

The filter assumes a kinematic model where the angle is the integral of the bias-corrected angular velocity.

### 2.1 State Prediction
The transition from step $k-1$ to $k$ is given by:

$$\hat{\mathbf{x}}_{k|k-1} = \mathbf{F} \hat{\mathbf{x}}_{k-1|k-1} + \mathbf{B} \omega_k$$

Where:
- $\mathbf{F} = \begin{bmatrix} 1 & -\Delta t \\ 0 & 1 \end{bmatrix}$ is the state transition matrix.
- $\mathbf{B} = \begin{bmatrix} \Delta t \\ 0 \end{bmatrix}$ is the control input matrix.
- $\omega_k$ is the raw angular velocity from the gyroscope.
- $\Delta t$ is the sampling interval.

Expanding this, we get:
$$\alpha_k = \alpha_{k-1} + (\omega_k - \beta_{k-1}) \Delta t$$
$$\beta_k = \beta_{k-1}$$

### 2.2 Covariance Prediction
The error covariance matrix $\mathbf{P}$ is propagated as:

$$\mathbf{P}_{k|k-1} = \mathbf{F} \mathbf{P}_{k-1|k-1} \mathbf{F}^T + \mathbf{Q}$$

The process noise covariance $\mathbf{Q}$ accounts for the uncertainty in the gyro measurement ($Q_{\text{angle}}$) and the bias drift ($Q_{\text{bias}}$):

$$\mathbf{Q} = \begin{bmatrix} Q_{\text{angle}} & 0 \\ 0 & Q_{\text{bias}} \end{bmatrix} \Delta t$$

## 3. Measurement Model (Correction)

The measurements are derived from the accelerometer (for $\phi, \theta$) and the magnetometer (for $\psi$).

### 3.1 Measurement Equation
The observation $\mathbf{z}_k$ relates to the state by:

$$\mathbf{z}_k = \mathbf{H} \mathbf{x}_k + v_k$$

Where:
- $\mathbf{H} = \begin{bmatrix} 1 & 0 \end{bmatrix}$ is the observation matrix.
- $v_k \sim \mathcal{N}(0, R)$ is the measurement noise.

### 3.2 Innovation (Residual)
The difference between the actual measurement and the predicted state:
$$y_k = z_k - \mathbf{H} \hat{\mathbf{x}}_{k|k-1}$$

### 3.3 Kalman Gain
The gain $\mathbf{K}$ determines how much we trust the measurement versus the prediction:
$$\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}^T (\mathbf{H} \mathbf{P}_{k|k-1} \mathbf{H}^T + R)^{-1}$$

### 3.4 State and Covariance Update
$$\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k y_k$$
$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}) \mathbf{P}_{k|k-1}$$

---

## 4. Adaptive Mechanisms

To handle non-gravitational acceleration and magnetic disturbances, the filter implements an **Adaptive Measurement Covariance $R$**.

### 4.1 Kinematic Adaptation
The measurement noise $R$ is scaled based on the magnitude of external acceleration $\mathbf{a}_{\text{ext}}$:

$$R_{\text{adaptive}} = R_{\text{nominal}} + \lambda \cdot \|\mathbf{a} - \mathbf{g}\|^2$$

- When the device is under heavy acceleration, $\|\mathbf{a} - \mathbf{g}\|$ is large, increasing $R$.
- This causes the filter to "ignore" the accelerometer and rely on the gyroscope until the motion stabilizes.

### 4.2 Innovation-based Adaptation (Robustness)
The filter further adjusts $R$ based on the innovation residual $y_k$:

$$R_{\text{final}} = R_{\text{adaptive}} + \gamma \cdot y_k^2$$

This prevents large jumps in the estimate if a signal becomes momentarily unreliable (e.g., a sudden magnetic spike).

---

## 5. Input and Output Specification

### Inputs
1. **$\vec{a}$ (3x1 Vector)**: Linear acceleration in $m/s^2$.
2. **$\vec{\omega}$ (3x1 Vector)**: Angular velocity in $rad/s$.
3. **$\vec{m}$ (3x1 Vector)**: Magnetic field strength (un-normalized).
4. **$\Delta t$ (Scalar)**: Time delta between samples.

### Outputs
1. **Estimated Attitude**: Roll ($\phi$), Pitch ($\theta$), Yaw ($\psi$).
2. **Estimated Biases**: Gyroscope zero-rate offsets for each axis.
3. **Stationary State**: Boolean flag indicating if the device is at rest (used for bias recalibration).

## 6. Implementation Notes
- **Yaw Reference**: Computed using tilt-compensation:
  $$m_x^h = m_x \cos\theta + m_y \sin\theta \sin\phi + m_z \sin\theta \cos\phi$$
  $$m_y^h = m_y \cos\phi - m_z \sin\phi$$
  $$\psi_{\text{mag}} = \text{atan2}(-m_y^h, m_x^h)$$
- **Angle Wrap**: All yaw residuals are wrapped to $(-\pi, \pi]$ to avoid discontinuities at the boundary.
- **Zero Velocity Update (ZUPT)**: When the "Stationary" condition is met, the filter applies a low-pass correction to the biases to track thermal drift.
