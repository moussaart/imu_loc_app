import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';

/// Fast Kalman Filter (FKF) for orientation estimation.
/// Reference: "Novel MARG-Sensor Orientation Algorithm Using Fast Kalman Filter"
/// 
/// This filter provide dynamic noise adaptation to maintain stability
/// even during rapid motion or magnetic interference.
class FkfFilter {
  // --- Constants ---
  static const double gravity = 9.81;

  // --- State ---
  Quaternion _q = Quaternion.identity();
  // Error covariance matrix (4x4)
  Matrix4 _p = Matrix4.identity() * 0.1;

  // --- Base Noise Parameters (Tunable) ---
  final double sigmaGyro = 0.005; // rad/s
  final double sigmaAccel = 0.05; // m/s^2
  final double sigmaMag = 0.01;   // Normalized mag

  // Getters for Euler angles (Radians)
  // Mapping to phone convention (Y-forward, X-right, Z-up)
  double get pitch {
    // Rotation around X-axis
    return math.atan2(2.0 * (_q.w * _q.x + _q.y * _q.z), 1.0 - 2.0 * (_q.x * _q.x + _q.y * _q.y));
  }

  double get roll {
    // Rotation around Y-axis
    return math.asin((2.0 * (_q.w * _q.y - _q.z * _q.x)).clamp(-1.0, 1.0));
  }

  double get yaw {
    // Rotation around Z-axis (Heading)
    return math.atan2(2.0 * (_q.w * _q.z + _q.x * _q.y), 1.0 - 2.0 * (_q.y * _q.y + _q.z * _q.z));
  }

  Quaternion get quaternion => Quaternion.copy(_q);

  /// Main Update call
  void update(Vector3 accel, Vector3 gyro, Vector3 mag, double dt) {
    if (dt <= 0) return;

    // 1. Prediction Model: State Propagation
    _predict(gyro, dt);

    // 2. Correction Model: Sensor Fusion
    // We only correct if the accelerometer reading is "sane"
    double accelMag = accel.length;
    if (accelMag > 0.1) {
      _correct(accel, mag, gyro, dt);
    }
    
    // Ensure the quaternion remains on the unit sphere
    _q.normalize();
  }

  void _predict(Vector3 gyro, double dt) {
    // Update state through quaternion integration: q_new = q_old + 0.5 * q_old * Omega * dt
    final double wx = gyro.x;
    final double wy = gyro.y;
    final double wz = gyro.z;

    final double halfDt = dt * 0.5;
    
    // Manual Matrix-vector multiplication for Phi * q is faster than full Matrix4 * Vector4
    // Phi = I + 0.5 * dt * Omega
    final double qw = _q.w, qx = _q.x, qy = _q.y, qz = _q.z;
    _q.w = qw - halfDt * (wx * qx + wy * qy + wz * qz);
    _q.x = qx + halfDt * (wx * qw + wz * qy - wy * qz);
    _q.y = qy + halfDt * (wy * qw - wz * qx + wx * qz);
    _q.z = qz + halfDt * (wz * qw + wy * qx - wx * qy);

    // Update error covariance: P = Phi * P * Phi^T + Q
    // Simplified Process Noise Q (usually tuned to gyro bias/drift)
    final double qVal = sigmaGyro * sigmaGyro * dt;
    final Matrix4 qMatrix = Matrix4.identity() * qVal;

    // Numerical approximation of Phi for covariance propagation
    final Matrix4 phi = Matrix4.identity();
    phi.setEntry(0, 1, -wx * halfDt);
    phi.setEntry(0, 2, -wy * halfDt);
    phi.setEntry(0, 3, -wz * halfDt);
    phi.setEntry(1, 0, wx * halfDt);
    phi.setEntry(1, 2, wz * halfDt);
    phi.setEntry(1, 3, -wy * halfDt);
    phi.setEntry(2, 0, wy * halfDt);
    phi.setEntry(2, 1, -wz * halfDt);
    phi.setEntry(2, 3, wx * halfDt);
    phi.setEntry(3, 0, wz * halfDt);
    phi.setEntry(3, 1, wy * halfDt);
    phi.setEntry(3, 2, -wx * halfDt);

    final Matrix4 pPredict = phi * _p * Matrix4.copy(phi)..transpose();
    pPredict.add(qMatrix);
    _p = pPredict;
  }

  void _correct(Vector3 accel, Vector3 mag, Vector3 gyro, double dt) {
    // 1. Compute measurement quaternion q_am using current orientation as reference for mag compensation
    final Quaternion qAM = _computeMeasurementQuaternion(accel, mag);

    // Handle quaternion hemisphere (ensure shortest path)
    double dot = _q.w * qAM.w + _q.x * qAM.x + _q.y * qAM.y + _q.z * qAM.z;
    if (dot < 0.0) {
      qAM.w = -qAM.w; qAM.x = -qAM.x; qAM.y = -qAM.y; qAM.z = -qAM.z;
    }

    // 2. Innovation Y = q_am - q_pred
    final Vector4 y = Vector4(
      qAM.w - _q.w,
      qAM.x - _q.x,
      qAM.y - _q.y,
      qAM.z - _q.z
    );

    // 3. Adaptive Measurement Noise R
    // When external acceleration is high, trust accel less
    double extAccel = (accel.length - gravity).abs();
    double adaptiveSigmaAccel = sigmaAccel + (extAccel * 2.0);
    
    // When rotating fast, trust mag less (heading can be noisy)
    double gyroMag = gyro.length;
    double adaptiveSigmaMag = sigmaMag + (gyroMag * 0.1);

    final double rVal = (adaptiveSigmaAccel * adaptiveSigmaAccel) + (adaptiveSigmaMag * adaptiveSigmaMag); 
    final Matrix4 rMatrix = Matrix4.identity() * rVal;

    // 4. Kalman Gain: G = P * inv(P + R)
    final Matrix4 s = _p + rMatrix;
    final Matrix4 sInv = Matrix4.copy(s)..invert();
    final Matrix4 g = _p * sInv;

    // 5. Update state: x = x + G * y
    final Vector4 correction = g * y;
    _q.w += correction.x;
    _q.x += correction.y;
    _q.y += correction.z;
    _q.z += correction.w;

    // 6. Update covariance: P = (I - G) * P
    final Matrix4 iMinusG = Matrix4.identity()..sub(g);
    _p = iMinusG * _p;
    
    // Numerical cleanup: Ensure P remains symmetric-ish (using column-major storage)
    // storage[col*4 + row]
    _p.storage[4] = _p.storage[1]; // P(0,1) = P(1,0)
    _p.storage[8] = _p.storage[2]; // P(0,2) = P(2,0)
    _p.storage[12] = _p.storage[3]; // P(0,3) = P(3,0)
  }

  /// Calculates a static orientation from Accel/Mag readings (the "Observation").
  Quaternion _computeMeasurementQuaternion(Vector3 accel, Vector3 mag) {
    // Standard phone tilt calculation (using Accel for Pitch/Roll)
    // Pitch (theta): Rotation around X
    double theta = math.atan2(accel.y, accel.z);
    
    // Roll (phi): Rotation around Y
    double phi = math.atan2(-accel.x, math.sqrt(accel.y * accel.y + accel.z * accel.z));

    // Yaw (psi): Rotation around Z (Heading)
    double psi = 0.0;
    if (mag.length > 1e-6) {
      // Tilt-compensate magnetometer
      final double cp = math.cos(theta), sp = math.sin(theta);
      final double cr = math.cos(phi), sr = math.sin(phi);
      
      // Compute magnetic field in horizontal plane
      final double mx = mag.x * cr + mag.y * sr * sp + mag.z * sr * cp;
      final double my = mag.y * cp - mag.z * sp;
      psi = math.atan2(-my, mx);
    }

    // Convert Euler angles to quaternion (intrinsic ZYX convention)
    final double cy = math.cos(psi * 0.5);
    final double sy = math.sin(psi * 0.5);
    final double cp = math.cos(theta * 0.5);
    final double sp = math.sin(theta * 0.5);
    final double cr = math.cos(phi * 0.5);
    final double sr = math.sin(phi * 0.5);

    return Quaternion(
      cr * cp * cy + sr * sp * sy, // w
      sr * cp * cy - cr * sp * sy, // x
      cr * sp * cy + sr * cp * sy, // y
      cr * cp * sy - sr * sp * cy  // z
    );
  }

  void reset() {
    _q = Quaternion.identity();
    _p = Matrix4.identity() * 0.1;
  }
}
