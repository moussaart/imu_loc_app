import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';
import 'madgwick_filter.dart';
import 'fkf_filter.dart';

enum FusionMethod { kalman, madgwick, fkf }

/// Implements the two-phase Kalman Filter orientation fusion from the paper.
/// 
/// Phase 1: Tilt Estimation (Pitch & Roll) fusing Accelerometer + Gyroscope.
/// Phase 2: Heading Estimation (Azimuth/Yaw) fusing Magnetometer + Gyroscope.
class OrientationFusion {
  // --- Constants ---
  static const double _g = 9.80665;
  
  // --- Method Selection ---
  FusionMethod method = FusionMethod.kalman;
  final MadgwickFilter _madgwick = MadgwickFilter();
  final FkfFilter _fkf = FkfFilter();
  
  double _magneticDeclination = 0.0;
  double get magneticDeclination => _magneticDeclination;
  set magneticDeclination(double val) {
    _magneticDeclination = val;
    _madgwick.magneticDeclination = val;
  }
  
  // --- State ---
  Quaternion _q = Quaternion.identity();
  double _fusedHeading = 0.0; // Azimuth in radians
  
  // --- Kalman Filter 1 (Tilt) Parameters ---
  // We use a simplified 4D state for the quaternion measurement update
  final double _qTiltProcessNoise = 0.001;
  final double _rTiltMeasureNoise = 0.05;
  double _pTilt = 1.0; // Simplified error covariance for tilt
  
  // --- Kalman Filter 2 (Heading) Parameters ---
  final double _qHeadingProcessNoise = 0.005;
  final double _rHeadingMeasureNoise = 0.1;
  double _pHeading = 1.0; // Error covariance for heading
  
  // Latest values for extraction
  double _pitch = 0.0;
  double _roll = 0.0;

  double get pitch => _pitch;
  double get roll => _roll;
  double get heading => _fusedHeading;
  Quaternion get quaternion => _q;

  /// Main update loop for orientation logic.
  void update({
    required Vector3 accel,
    required Vector3 gyro,
    required Vector3 mag,
    required double dt,
  }) {
    if (dt <= 0) return;

    if (method == FusionMethod.madgwick) {
      _madgwick.updateAHRS(accel, gyro, mag, dt);
      _q = _madgwick.quaternion;
      _pitch = _madgwick.pitch;
      _roll = _madgwick.roll;
      _fusedHeading = _madgwick.yaw;
      return;
    }

    if (method == FusionMethod.fkf) {
      _fkf.update(accel, gyro, mag, dt);
      _q = _fkf.quaternion;
      _pitch = _fkf.pitch;
      _roll = _fkf.roll;
      _fusedHeading = _fkf.yaw;
      return;
    }

    // --- PHASE 1: TILT (PITCH/ROLL) FUSION ---
    _updateTilt(accel, gyro, dt);

    // --- PHASE 2: HEADING FUSION ---
    _updateHeading(mag, gyro, dt);
  }

  /// Step 1: Tilt Estimation
  void _updateTilt(Vector3 accel, Vector3 gyro, double dt) {
    // 1A: Calculate base angles from Accelerometer
    // Using the paper's formulas:
    // Pitch_acc = asin(ay / 9.8)
    // Roll_acc = atan(ax / az)
    double accPitch = math.asin((accel.y / _g).clamp(-1.0, 1.0));
    double accRoll = math.atan2(accel.x, accel.z);

    // 1B: Convert to Quaternions (Measurement)
    // Create a measurement quaternion Z_k from accelerometer-only Euler angles
    final qAcc = _eulerToQuaternion(accPitch, accRoll, 0.0);

    // 1C: Update State using Gyroscope (Prediction)
    // Predict rotation based on angular velocity (wx, wy, wz)
    // dq/dt = 0.5 * q * [0, wx, wy, wz]
    final double qw = _q.w, qx = _q.x, qy = _q.y, qz = _q.z;
    final double gx = gyro.x, gy = gyro.y, gz = gyro.z;

    _q.w += 0.5 * (-qx * gx - qy * gy - qz * gz) * dt;
    _q.x += 0.5 * ( qw * gx + qy * gz - qz * gy) * dt;
    _q.y += 0.5 * ( qw * gy - qx * gz + qz * gx) * dt;
    _q.z += 0.5 * ( qw * gz + qx * gy - qy * gx) * dt;
    _q.normalize();

    // 1D: Kalman Filter Fusion (Simplified 4D correction)
    // Predict covariance
    _pTilt += _qTiltProcessNoise;

    // Innovation (Wait, we need to ensure quaternions are in the same hemisphere)
    double dot = _q.w * qAcc.w + _q.x * qAcc.x + _q.y * qAcc.y + _q.z * qAcc.z;
    if (dot < 0) {
      qAcc.w = -qAcc.w;
      qAcc.x = -qAcc.x;
      qAcc.y = -qAcc.y;
      qAcc.z = -qAcc.z;
    }

    // Kalman Gain
    double k = _pTilt / (_pTilt + _rTiltMeasureNoise);
    
    // Update state correctly
    _q.w = _q.w + k * (qAcc.w - _q.w);
    _q.x = _q.x + k * (qAcc.x - _q.x);
    _q.y = _q.y + k * (qAcc.y - _q.y);
    _q.z = _q.z + k * (qAcc.z - _q.z);
    _q.normalize();

    // Update covariance
    _pTilt = (1 - k) * _pTilt;

    // Extract fused Pitch and Roll
    _extractEuler();
  }

  /// Step 2: Heading Estimation
  void _updateHeading(Vector3 mag, Vector3 gyro, double dt) {
    // 2A: Tilt-Compensate the Magnetometer
    // Flatten the magnetometer readings using the Fused Pitch and Roll
    // Hx = hx*cos(phi) + hy*sin(phi)sin(theta) - hz*sin(phi)cos(theta)
    // Hy = hy*cos(theta) + hz*sin(theta)
    // Note: In our coordinate system, phi is Roll and theta is Pitch.
    double headX = mag.x * math.cos(_roll) + 
                  mag.y * math.sin(_roll) * math.sin(_pitch) - 
                  mag.z * math.sin(_roll) * math.cos(_pitch);
    double headY = mag.y * math.cos(_pitch) + mag.z * math.sin(_pitch);

    // 2B: Calculate Absolute Magnetic Heading (gamma)
    double gamma = math.atan2(headY, headX);

    // 2C: Calculate Gyroscope Heading (O_t) from Quaternion
    // Ot = atan( 2(q0q3 + q1q2) / (1 - 2(q2^2 + q3^2)) )
    double ot = math.atan2(
      2 * (_q.w * _q.z + _q.x * _q.y),
      1 - 2 * (_q.y * _q.y + _q.z * _q.z)
    );

    // 2D: Kalman Filter Fusion for Heading
    // Predict covariance (for Ot, which drifts)
    _pHeading += _qHeadingProcessNoise;

    // Innovation: Wrap the difference to [-pi, pi]
    double innovation = _wrapAngle(gamma - ot);

    // Kalman Gain
    double k = _pHeading / (_pHeading + _rHeadingMeasureNoise);

    // Update fused heading
    _fusedHeading = _wrapAngle(ot + k * innovation);

    // Update covariance
    _pHeading = (1 - k) * _pHeading;
    
    // Sync the Yaw of our quaternion back to this fused heading to maintain 3D consistency
    _q = _eulerToQuaternion(_pitch, _roll, _fusedHeading);
  }

  Quaternion _eulerToQuaternion(double pitch, double roll, double yaw) {
    double cy = math.cos(yaw * 0.5);
    double sy = math.sin(yaw * 0.5);
    double cp = math.cos(pitch * 0.5);
    double sp = math.sin(pitch * 0.5);
    double cr = math.cos(roll * 0.5);
    double sr = math.sin(roll * 0.5);

    return Quaternion(
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
      cr * cp * cy + sr * sp * sy,
    )..normalize();
  }

  void _extractEuler() {
    // Standard ZYX extraction (Roll about X, Pitch about Y, Yaw about Z)
    // Note: VectorMath Euler extraction can be ambiguous, using manual formulas
    _roll = math.atan2(2*(_q.w*_q.x + _q.y*_q.z), 1-2*(_q.x*_q.x + _q.y*_q.y));
    _pitch = math.asin((2*(_q.w*_q.y - _q.z*_q.x)).clamp(-1.0, 1.0));
  }

  double _wrapAngle(double a) {
    while (a > math.pi) a -= 2 * math.pi;
    while (a < -math.pi) a += 2 * math.pi;
    return a;
  }

  void reset() {
    _madgwick.reset();
    _fkf.reset();
    _q = Quaternion.identity();
    _fusedHeading = 0.0;
    _pTilt = 1.0;
    _pHeading = 1.0;
    _pitch = 0.0;
    _roll = 0.0;
  }

  void calibrate() {
    // Keep current tilt, reset heading to match magnetometer
    _pHeading = 1.0;
  }
}
