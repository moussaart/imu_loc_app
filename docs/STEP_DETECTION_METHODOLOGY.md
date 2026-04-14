# 3-Axis Orientation Step Detection Methodology

This document outlines the architecture and logic of the **3-Axis Orientation Step Detection** algorithm implemented in the `imu_loc_app`. This algorithm is designed to be orientation-agnostic and robust across multiple device placements (Hand, Pocket, or Strap) by monitoring rotational swings in all three Euler axes (Pitch, Roll, and Yaw).

---

## 1. System Overview

The system uses a **Multi-Axis Rotational Swing** approach. Instead of relying on linear impact forces (which can be erratic), it monitors the natural pendulum-like oscillations of the human body during gait as reflected in the device's orientation.

-   **Forward Swing**: Captured via the **Pitch** angle.
-   **Lateral Sway**: Captured via the **Roll** angle.
-   **Rotational Twist**: Captured via the **Yaw** angle.

---

## 2. Input / Output

### **Inputs**
1.  **Fused Euler Angles ($\theta, \phi, \psi$)**: Orientation angles (Pitch, Roll, Yaw) calculated using a high-fidelity Kalman Filter at 100Hz.
2.  **Timestamp ($t$)**: Precision time in milliseconds for interval validation and cooldown management.

### **Outputs**
1.  **Step Event**: A boolean trigger emitted whenever a valid swing cycle is completed on any axis.
2.  **Step Count**: An incremental integer representing the total steps detected.
3.  **Last Status**: Real-time diagnostic info (e.g., "STEP! (ROLL Trigger)", "Pitch Maxima Found").

---

## 3. The Methodology (Step-by-Step)

### **A. Feature Smoothing (UMA)**
To eliminate jitter and fabric noise, all three orientation signals pass through a **Low-Pass Filter (EMA)**:
*   $y[n] = \alpha \cdot x[n] + (1 - \alpha) \cdot y[n-1]$
*   *Default $\alpha$ is 0.15, tuned for human motion frequencies.*

### **B. Peak & Valley Detection (Per Axis)**
The algorithm independently searches for a **Maxima** followed by a **Minima** within the smoothed Pitch, Roll, and Yaw data.
1.  **Slope Transition**: A point is a candidate peak if the slope changes (e.g., $+ \to -$ for Maxima).
2.  **Adaptive Amplitude Filtering ($\Delta$):** 
    *   A Maxima is valid only if $Maxima > LastMinima + \Delta_{axis}$.
    *   A Minima is valid only if $Minima < LastMaxima - \Delta_{axis}$.
    *   *Each axis has a configurable threshold (e.g., Pitch $\Delta = 7.0^\circ$, Yaw $\Delta = 8.5^\circ$).*

### **C. Temporal Swing Validation**
Once a Maxima-Minima pair is identified, the duration ($\Delta t$) of the swing is checked:
*   **Validity Rule:** $110ms \le \Delta t \le 600ms$.
    *   This window filters out accidental rotations or slow orientation changes that are not part of a walking gait.

### **D. Multi-Axis "OR" Trigger**
Human gait involves complex 3D rotation. A step is confirmed if **any** of the three axes (Pitch, Roll, or Yaw) completes a valid swing cycle.
*   **Cooldown Manager:** To prevent "axis double-counting" for a single physical step, a **280ms cooldown** is enforced. Once any axis triggers a step, all other detector candidates are cleared and ignored until the cooldown expires.

---

## 4. Logic Flow Diagram

```mermaid
graph TD
    %% Input Layer
    subgraph Sensors
        IMU[Accelerometer & Gyroscope 100Hz]
    end

    %% Processing Layer
    subgraph Signal_Fusion
        KF[Kalman Filter]
        LPF[Low-Pass Filters x3]
    end

    IMU --> KF
    KF --> |Pitch, Roll, Yaw| LPF

    %% Detection Layer
    subgraph Multi_Axis_Detection
        D_P[Pitch Detector]
        D_R[Roll Detector]
        D_Y[Yaw Detector]
        SYNC[OR-Logic & Cooldown 280ms]
    end

    LPF --> |Filtered Pitch| D_P
    LPF --> |Filtered Roll| D_R
    LPF --> |Filtered Yaw| D_Y

    D_P --> |Swing Found| SYNC
    D_R --> |Swing Found| SYNC
    D_Y --> |Swing Found| SYNC

    %% Output Layer
    SYNC --> |Step Confirmed| OUT[Increment Step Count]
    OUT --> SLE[Step Length Estimator]
```

---

## 5. Summary of Confidence
| Placement | Primary Trigger Axis | Why? |
| :--- | :--- | :--- |
| **Hand-held** | **Pitch** | Natural arm swing creates high-amplitude pitch oscillations. |
| **Pocket (Side)** | **Roll** | Thigh rotation and lateral sway become the dominant periodic signals. |
| **Pocket (Front)** | **Yaw / Pitch** | Thigh lift (Pitch) and pelvic rotation (Yaw) both provide strong triggers. |
| **Strap (Body)** | **Yaw** | Torso counter-rotation during gait provides the most stable rotational signature. |
