# IMU Localization App (imu_loc_app)

A Flutter-based mobile application designed for researching, testing, and visualizing Inertial Measurement Unit (IMU) tracking algorithms. This app leverages smartphone sensors (accelerometer, gyroscope, and magnetometer) to estimate the user's trajectory in real-time through various localization techniques.
<p align="center">
  <img src="docs/app.png" alt="PULSE Panel" width="100%"/>
</p>

## 🎯 Purpose
The primary goal of this application is to provide a platform for testing and comparing different localization algorithms, specifically focusing on:
- **PDR (Pedestrian Dead Reckoning)**: Estimating position based on step detection, step length, and heading.
- **SINS (Strapdown Inertial Navigation System)**: Direct integration of angular velocity and acceleration.
- **EKF (Extended Kalman Filter)**: For sensor fusion and stabilizing state estimation.

## 🚀 Key Features
- **Real-time Trajectory Visualization**: Track movement on a 2D canvas with zoom capabilities.
- **Sensor Data Analytics**: Live dashboard for accelerometer, gyroscope, and orientation (pitch/roll/yaw) data.
- **Multiple Localization Modes**: Switch between PDR, SINS, and EKF-based trackers.
- **Advanced Filtering**: Includes Madgwick and Kalman filters for robust orientation estimation.
- **Step Analysis**: Dedicated dashboard for step detection and analysis.
- **Data Recording**: Export sensor data and calculated trajectories for offline analysis (e.g., Python simulations).

## 📂 Project Structure
The project follows a modular structure for better maintainability and research flexibility:

```bash
lib/
├── algorithms/             # Core tracking and filtering logic
│   ├── filters/           # Orientation filters (Madgwick, Kalman, etc.)
│   └── localization/      # Tracking methods (PDR, SINS, EKF, Step Detector)
├── pages/                  # Main application screens
│   ├── localization_page.dart   # Dashboard for real-time tracking visualization
│   └── step_counter_page.dart   # View for step detection diagnostics
├── services/               # Background services (Data recording)
└── widgets/                # Reusable UI components (Custom charts, 3D visualizations)
```

## 🛠️ How to Use
1.  **Installation**: Ensure you have [Flutter](https://docs.flutter.dev/get-started/install) installed.
2.  **Run**: Execute `flutter run` on your connected physical smartphone (Note: This app relies on real IMU sensors, so emulators may not provide realistic data).
3.  **Localization Page**:
    -   Select your preferred **Tracking Algorithm** from the settings.
    -   Adjust **Heading Source** or **Filter Type**.
    -   Press **Play/Start** to begin tracking.
    -   Use the reset button to return the trajectory to the origin $(0,0)$.
4.  **Step Counter Page**:
    -   Monitor live step detection accuracy.
    -   Analyze step frequency and magnitude.

## 🔬 Algorithms Included
- **Step Detector**: Robust threshold-based peak detection for walking and running.
- **Step Length Estimator**: Velocity-based and heuristic models for distance calculation.
- **PDR Tracker**: Traditional dead reckoning integrating step data with filtered orientation.
- **Sins Tracker**: High-frequency double integration for short-term inertial navigation.
- **EKF Localization**: Fuses IMU measurements to mitigate integration drift.

## 📄 License
This project is intended for educational and research purposes.

