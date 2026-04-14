import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';

/// Madgwick's implementation of the Gradient Descent Orientation Filter.
/// References:
/// - https://ahrs.readthedocs.io/en/latest/filters/madgwick.html
/// - http://www.x-io.co.uk/open-source-imu-and-ahrs-algorithms/
class MadgwickFilter {
  double beta; // Base algorithm gain
  Quaternion _q = Quaternion.identity();

  // --- Improvements for Stability ---
  Vector3 _gyroBias = Vector3.zero();
  double magneticDeclination = 0.0;
  
  // Stationary detection thresholds (similar to Kalman)
  final double _stationaryAccelThreshold = 0.4;
  final double _stationaryGyroThreshold = 0.15;
  final double _gravity = 9.81;

  // Adaptive beta settings
  static const double _betaStationary = 0.5; // High gain for fast convergence when still
  static const double _betaMotion = 0.041;   // Low gain for smooth tracking during motion
  
  MadgwickFilter({this.beta = 0.041});

  double get pitch {
    // Rotation around X (Madgwick's original 'roll')
    // We use the conjugate (Sensor-to-Earth) orientation
    Quaternion q = Quaternion.copy(_q)..conjugate();
    return math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
  }

  double get roll {
    // Rotation around Y (Madgwick's original 'pitch')
    Quaternion q = Quaternion.copy(_q)..conjugate();
    return math.asin((2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0));
  }

  double get yaw {
    // Rotation around Z (Heading)
    Quaternion q = Quaternion.copy(_q)..conjugate();
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  Quaternion get quaternion => Quaternion.copy(_q)..conjugate();

  /// Update with Gyroscope and Accelerometer (IMU only)
  void updateIMU(Vector3 accel, Vector3 gyro, double dt) {
    if (dt <= 0) return;

    // 1. Stationary Detection & Bias Estimation
    double accelMag = accel.length;
    double gyroMag = gyro.length;

    bool isStationary = (accelMag - _gravity).abs() < _stationaryAccelThreshold &&
        gyroMag < _stationaryGyroThreshold;

    if (isStationary) {
      // Estimate bias during stationary periods (simple low-pass)
      _gyroBias.x += (gyro.x - _gyroBias.x) * 0.1;
      _gyroBias.y += (gyro.y - _gyroBias.y) * 0.1;
      _gyroBias.z += (gyro.z - _gyroBias.z) * 0.1;
      
      // Use higher beta when stationary to lock orientation to gravity
      beta = _betaStationary;
    } else {
      // Trust the gyro more during motion
      beta = _betaMotion;
    }

    // 2. Subtract Bias
    double gx = gyro.x - _gyroBias.x;
    double gy = gyro.y - _gyroBias.y;
    double gz = gyro.z - _gyroBias.z;
    
    double q1 = _q.w, q2 = _q.x, q3 = _q.y, q4 = _q.z;
    double ax = accel.x, ay = accel.y, az = accel.z;

    // Normalise accelerometer measurement
    double norm = math.sqrt(ax * ax + ay * ay + az * az);
    if (norm < 1e-6) return; // Safeguard
    double recipNorm = 1.0 / norm;
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Gradient descent algorithm corrective step
    double f1 = 2.0 * (q2 * q4 - q1 * q3) - ax;
    double f2 = 2.0 * (q1 * q2 + q3 * q4) - ay;
    double f3 = 1.0 - 2.0 * (q2 * q2 + q3 * q3) - az;
    
    double j11or24 = 2.0 * q3;
    double j12or23 = 2.0 * q4;
    double j13or22 = 2.0 * q1;
    double j14or21 = 2.0 * q2;
    double j32 = 2.0 * j14or21;
    double j33 = 2.0 * j11or24;

    double hatDot1 = j14or21 * f2 - j11or24 * f1;
    double hatDot2 = j12or23 * f1 + j13or22 * f2 - j32 * f3;
    double hatDot3 = j13or22 * f1 - j12or23 * f2 + j33 * f3;
    double hatDot4 = j11or24 * f2 + j14or21 * f1;

    // Normalise step magnitude
    norm = math.sqrt(hatDot1 * hatDot1 + hatDot2 * hatDot2 + hatDot3 * hatDot3 + hatDot4 * hatDot4);
    if (norm > 1e-6) {
      recipNorm = 1.0 / norm;
      hatDot1 *= recipNorm;
      hatDot2 *= recipNorm;
      hatDot3 *= recipNorm;
      hatDot4 *= recipNorm;
    }

    // Compute rate of change of quaternion
    double qDot1 = 0.5 * (-q2 * gx - q3 * gy - q4 * gz) - beta * hatDot1;
    double qDot2 = 0.5 * (q1 * gx + q3 * gz - q4 * gy) - beta * hatDot2;
    double qDot3 = 0.5 * (q1 * gy - q2 * gz + q4 * gx) - beta * hatDot3;
    double qDot4 = 0.5 * (q1 * gz + q2 * gy - q3 * gx) - beta * hatDot4;

    // Integrate to yield quaternion
    _q.w += qDot1 * dt;
    _q.x += qDot2 * dt;
    _q.y += qDot3 * dt;
    _q.z += qDot4 * dt;
    _q.normalize();
  }

  /// Update with Gyroscope, Accelerometer and Magnetometer (AHRS)
  void updateAHRS(Vector3 accel, Vector3 gyro, Vector3 mag, double dt) {
    if (dt <= 0) return;
    if (mag.length < 1e-6) {
      updateIMU(accel, gyro, dt);
      return;
    }

    // 1. Stationary Detection & Bias Estimation
    double accelMag = accel.length;
    double gyroMag = gyro.length;

    bool isStationary = (accelMag - _gravity).abs() < _stationaryAccelThreshold &&
        gyroMag < _stationaryGyroThreshold;

    if (isStationary) {
      // Estimate bias during stationary periods (simple low-pass)
      _gyroBias.x += (gyro.x - _gyroBias.x) * 0.1;
      _gyroBias.y += (gyro.y - _gyroBias.y) * 0.1;
      _gyroBias.z += (gyro.z - _gyroBias.z) * 0.1;
      
      // Use higher beta when stationary to quickly correct drift
      beta = _betaStationary;
    } else {
      // Trust the gyro more during motion
      beta = _betaMotion;
    }

    // 2. Subtract Bias
    double gx = gyro.x - _gyroBias.x;
    double gy = gyro.y - _gyroBias.y;
    double gz = gyro.z - _gyroBias.z;

    double q1 = _q.w, q2 = _q.x, q3 = _q.y, q4 = _q.z;
    double ax = accel.x, ay = accel.y, az = accel.z;
    double mx = mag.x, my = mag.y, mz = mag.z;

    // Normalise accelerometer measurement
    double norm = math.sqrt(ax * ax + ay * ay + az * az);
    if (norm < 1e-6) return;
    double recipNorm = 1.0 / norm;
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Normalise magnetometer measurement
    norm = math.sqrt(mx * mx + my * my + mz * mz);
    if (norm < 1e-6) return;
    recipNorm = 1.0 / norm;
    mx *= recipNorm;
    my *= recipNorm;
    mz *= recipNorm;

    // Reference direction of Earth's magnetic field
    double hx = mx * (q1 * q1 + q2 * q2 - q3 * q3 - q4 * q4) + 2.0 * my * (q2 * q3 - q1 * q4) + 2.0 * mz * (q2 * q4 + q1 * q3);
    double hy = 2.0 * mx * (q2 * q3 + q1 * q4) + my * (q1 * q1 - q2 * q2 + q3 * q3 - q4 * q4) + 2.0 * mz * (q3 * q4 - q1 * q2);
    double bx = math.sqrt(hx * hx + hy * hy);
    double bz = 2.0 * mx * (q2 * q4 - q1 * q3) + 2.0 * my * (q3 * q4 + q1 * q2) + mz * (q1 * q1 - q2 * q2 - q3 * q3 + q4 * q4);

    // Gradient descent algorithm corrective step
    double f1 = 2.0 * (q2 * q4 - q1 * q3) - ax;
    double f2 = 2.0 * (q1 * q2 + q3 * q4) - ay;
    double f3 = 1.0 - 2.0 * (q2 * q2 + q3 * q3) - az;
    double f4 = 2.0 * bx * (0.5 - q3 * q3 - q4 * q4) + 2.0 * bz * (q2 * q4 - q1 * q3) - mx;
    double f5 = 2.0 * bx * (q2 * q3 - q1 * q4) + 2.0 * bz * (q1 * q2 + q3 * q4) - my;
    double f6 = 2.0 * bx * (q1 * q3 + q2 * q4) + 2.0 * bz * (0.5 - q2 * q2 - q3 * q3) - mz;

    double j11or24 = 2.0 * q3;
    double j12or23 = 2.0 * q4;
    double j13or22 = 2.0 * q1;
    double j14or21 = 2.0 * q2;
    double j32 = 2.0 * j14or21;
    double j33 = 2.0 * j11or24;
    double j41 = 2.0 * bz * q3;
    double j42 = 2.0 * bz * q4;
    double j43 = 2.0 * bx * 2.0 * q3 + 2.0 * bz * q1;
    double j44 = 2.0 * bx * 2.0 * q4 - 2.0 * bz * q2;
    double j51 = 2.0 * bx * q4 - 2.0 * bz * q2;
    double j52 = 2.0 * bx * q3 + 2.0 * bz * q1;
    double j53 = 2.0 * bx * q2 + 2.0 * bz * q4;
    double j54 = 2.0 * bx * q1 - 2.0 * bz * q3;
    double j61 = 2.0 * bx * q3;
    double j62 = 2.0 * bx * q4 - 2.0 * bz * 2.0 * q2;
    double j63 = 2.0 * bx * q1 - 2.0 * bz * 2.0 * q3;
    double j64 = 2.0 * bx * q2;

    double hatDot1 = j14or21 * f2 - j11or24 * f1 + j51 * f5 + j61 * f6 - j41 * f4;
    double hatDot2 = j12or23 * f1 + j13or22 * f2 - j32 * f3 + j52 * f5 + j62 * f6 + j42 * f4;
    double hatDot3 = j13or22 * f1 - j12or23 * f2 + j33 * f3 + j53 * f5 + j43 * f4 - j63 * f6;
    double hatDot4 = j11or24 * f2 + j14or21 * f1 + j54 * f5 + j64 * f6 - j44 * f4;

    // Normalise step magnitude
    norm = math.sqrt(hatDot1 * hatDot1 + hatDot2 * hatDot2 + hatDot3 * hatDot3 + hatDot4 * hatDot4);
    if (norm > 1e-6) {
      recipNorm = 1.0 / norm;
      hatDot1 *= recipNorm;
      hatDot2 *= recipNorm;
      hatDot3 *= recipNorm;
      hatDot4 *= recipNorm;
    }

    // Compute rate of change of quaternion
    double qDot1 = 0.5 * (-q2 * gx - q3 * gy - q4 * gz) - beta * hatDot1;
    double qDot2 = 0.5 * (q1 * gx + q3 * gz - q4 * gy) - beta * hatDot2;
    double qDot3 = 0.5 * (q1 * gy - q2 * gz + q4 * gx) - beta * hatDot3;
    double qDot4 = 0.5 * (q1 * gz + q2 * gy - q3 * gx) - beta * hatDot4;

    // Integrate to yield quaternion
    _q.w += qDot1 * dt;
    _q.x += qDot2 * dt;
    _q.y += qDot3 * dt;
    _q.z += qDot4 * dt;
    _q.normalize();
  }

  void reset() {
    _q = Quaternion.identity();
    _gyroBias = Vector3.zero();
  }
}
