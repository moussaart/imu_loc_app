import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';

class ImuKalmanFilter {
  // Q: Process noise variance for the gyroscope
  final double qAngle = 0.001;
  final double qBias = 0.003;
  
  // R: Measurement noise variance for the accelerometer
  final double rMeasure = 0.01;

  // R: Measurement noise for magnetometer yaw
  final double rMagYaw = 0.05;

  double pitch = 0.0;
  double roll = 0.0;
  double yaw = 0.0;

  double _pitchBias = 0.0;
  double _rollBias = 0.0;
  double _yawBias = 0.0;

  // Error covariance matrix diagonals
  late final List<List<double>> _pPitch;
  late final List<List<double>> _pRoll;
  late final List<List<double>> _pYaw;

  final double _stationaryAccelThreshold = 0.4;
  final double _stationaryGyroThreshold = 0.15;
  final double gravity = 9.81;

  // Magnetometer data
  Vector3 _lastMag = Vector3.zero();
  bool _hasMag = false;

  // Magnetic declination offset (can be set for your location)
  double magneticDeclination = 0.0;

  ImuKalmanFilter() {
    _pPitch = [[0.0, 0.0], [0.0, 0.0]];
    _pRoll = [[0.0, 0.0], [0.0, 0.0]];
    _pYaw = [[0.0, 0.0], [0.0, 0.0]];
  }

  /// Update magnetometer reading (call from magnet stream)
  void updateMag(Vector3 mag) {
    _lastMag = mag;
    _hasMag = true;
  }

  void update(Vector3 accel, Vector3 gyro, double dt) {
    if (dt <= 0) return;

    // Standard phone tilt calculation
    double accPitch = math.atan2(accel.y, accel.z);
    double accRoll = math.atan2(-accel.x, math.sqrt(accel.y * accel.y + accel.z * accel.z));

    // Compute tilt-compensated magnetometer heading (yaw reference)
    double? magYaw;
    if (_hasMag) {
      magYaw = _computeTiltCompensatedHeading(accPitch, accRoll, _lastMag);
    }

    double accelMag = accel.length;
    double gyroMag = gyro.length;

    bool isStationary = (accelMag - gravity).abs() < _stationaryAccelThreshold &&
        gyroMag < _stationaryGyroThreshold;

    if (isStationary) {
      _yawBias += (gyro.z - _yawBias) * 0.1;
      _pitchBias += (gyro.x - _pitchBias) * 0.1;
      _rollBias += (gyro.y - _rollBias) * 0.1;
      // When flat, gently force toward accelerometer reading to kill drift
      pitch += (accPitch - pitch) * 0.1;
      roll += (accRoll - roll) * 0.1;

      // When stationary, strongly correct yaw from magnetometer
      if (magYaw != null) {
        double yawError = _wrapAngle(magYaw - yaw);
        yaw += yawError * 0.15; // stronger correction when still
        yaw = _wrapAngle(yaw);
      }
    } else {
      // Compute adaptive measurement weights
      // 1. External acceleration increases pitch/roll uncertainty (we trust accelerometer less)
      double extAccel = (accelMag - gravity).abs();
      double adaptiveRAccel = rMeasure + (extAccel * extAccel * 2.0);

      // 2. High rotation speeds or external acceleration increase magnetometer uncertainty
      double adaptiveRMagYaw = rMagYaw + (gyroMag * gyroMag * 0.5) + (extAccel * 0.5);

      // 1. Pitch (X-axis)
      _runFilterPitch(gyro.x, accPitch, dt, adaptiveRAccel);

      // 2. Roll (Y-axis)
      _runFilterRoll(gyro.y, accRoll, dt, adaptiveRAccel);

      // 3. Yaw (Z-axis) — Kalman fused with magnetometer
      double gyroYawRate = gyro.z - _yawBias;
      if (magYaw != null) {
        _runFilterYaw(gyroYawRate, magYaw, dt, adaptiveRMagYaw);
      } else {
        // Fallback: gyro-only integration (old behaviour)
        yaw += gyroYawRate * dt;
      }
    }
  }

  /// Compute tilt-compensated heading from magnetometer.
  /// Returns heading in radians (0 = magnetic North, CW positive).
  double _computeTiltCompensatedHeading(double p, double r, Vector3 mag) {
    // Tilt-compensate the magnetometer reading using pitch and roll
    double cosPitch = math.cos(p);
    double sinPitch = math.sin(p);
    double cosRoll = math.cos(r);
    double sinRoll = math.sin(r);

    // Compensated magnetic field in the horizontal plane
    double magX = mag.x * cosRoll + mag.y * sinRoll * sinPitch + mag.z * sinRoll * cosPitch;
    double magY = mag.y * cosPitch - mag.z * sinPitch;

    // Heading (atan2 gives angle from magnetic North)
    double heading = math.atan2(-magY, magX) + magneticDeclination;

    return _wrapAngle(heading);
  }

  /// Wraps angle to [-pi, pi]
  double _wrapAngle(double a) {
    while (a > math.pi) a -= 2 * math.pi;
    while (a < -math.pi) a += 2 * math.pi;
    return a;
  }

  /// Resets the current orientation to the current magnetometer heading.
  void calibrate() {
    pitch = 0.0;
    roll = 0.0;
    // If we have magnetometer, yaw is already absolute — just reset biases
    if (!_hasMag) {
      yaw = 0.0;
    }
    _pitchBias = 0.0;
    _rollBias = 0.0;
    _yawBias = 0.0;
    _pPitch[0][0] = 1.0; _pPitch[0][1] = 0.0; _pPitch[1][0] = 0.0; _pPitch[1][1] = 1.0;
    _pRoll[0][0] = 1.0; _pRoll[0][1] = 0.0; _pRoll[1][0] = 0.0; _pRoll[1][1] = 1.0;
    _pYaw[0][0] = 1.0; _pYaw[0][1] = 0.0; _pYaw[1][0] = 0.0; _pYaw[1][1] = 1.0;
  }

  void _runFilterPitch(double gyroRate, double accAngle, double dt, double adaptiveR) {
    double rate = gyroRate - _pitchBias;
    pitch += rate * dt;

    _pPitch[0][0] += dt * (dt * _pPitch[1][1] - _pPitch[0][1] - _pPitch[1][0] + qAngle);
    _pPitch[0][1] -= dt * _pPitch[1][1];
    _pPitch[1][0] -= dt * _pPitch[1][1];
    _pPitch[1][1] += qBias * dt;

    double y = accAngle - pitch;
    
    // Innovation-based adjustment: optionally increase R further if innovation is unexpectedly large
    double innovationVariance = y * y * 0.5;
    double finalR = adaptiveR + innovationVariance;
    
    double s = _pPitch[0][0] + finalR;
    double k0 = _pPitch[0][0] / s;
    double k1 = _pPitch[1][0] / s;

    pitch += k0 * y;
    _pitchBias += k1 * y;

    double p00Temp = _pPitch[0][0];
    double p01Temp = _pPitch[0][1];
    _pPitch[0][0] -= k0 * p00Temp;
    _pPitch[0][1] -= k0 * p01Temp;
    _pPitch[1][0] -= k1 * p00Temp;
    _pPitch[1][1] -= k1 * p01Temp;
  }

  void _runFilterRoll(double gyroRate, double accAngle, double dt, double adaptiveR) {
    double rate = gyroRate - _rollBias;
    roll += rate * dt;

    _pRoll[0][0] += dt * (dt * _pRoll[1][1] - _pRoll[0][1] - _pRoll[1][0] + qAngle);
    _pRoll[0][1] -= dt * _pRoll[1][1];
    _pRoll[1][0] -= dt * _pRoll[1][1];
    _pRoll[1][1] += qBias * dt;

    double y = accAngle - roll;

    // Innovation-based adjustment
    double innovationVariance = y * y * 0.5;
    double finalR = adaptiveR + innovationVariance;

    double s = _pRoll[0][0] + finalR;
    double k0 = _pRoll[0][0] / s;
    double k1 = _pRoll[1][0] / s;

    roll += k0 * y;
    _rollBias += k1 * y;

    double p00Temp = _pRoll[0][0];
    double p01Temp = _pRoll[0][1];
    _pRoll[0][0] -= k0 * p00Temp;
    _pRoll[0][1] -= k0 * p01Temp;
    _pRoll[1][0] -= k1 * p00Temp;
    _pRoll[1][1] -= k1 * p01Temp;
  }

  /// Kalman filter for Yaw, using magnetometer heading as measurement
  void _runFilterYaw(double gyroRate, double magHeading, double dt, double adaptiveR) {
    double rate = gyroRate - _yawBias;
    yaw += rate * dt;

    _pYaw[0][0] += dt * (dt * _pYaw[1][1] - _pYaw[0][1] - _pYaw[1][0] + qAngle);
    _pYaw[0][1] -= dt * _pYaw[1][1];
    _pYaw[1][0] -= dt * _pYaw[1][1];
    _pYaw[1][1] += qBias * dt;

    // Innovation: wrap the angle difference to handle ±π boundary
    double y = _wrapAngle(magHeading - yaw);
    
    // Innovation-based measurement noise increase
    double innovationVariance = y * y * 0.5;
    double finalR = adaptiveR + innovationVariance;

    double s = _pYaw[0][0] + finalR;
    double k0 = _pYaw[0][0] / s;
    double k1 = _pYaw[1][0] / s;

    yaw += k0 * y;
    yaw = _wrapAngle(yaw);
    _yawBias += k1 * y;

    double p00Temp = _pYaw[0][0];
    double p01Temp = _pYaw[0][1];
    _pYaw[0][0] -= k0 * p00Temp;
    _pYaw[0][1] -= k0 * p01Temp;
    _pYaw[1][0] -= k1 * p00Temp;
    _pYaw[1][1] -= k1 * p01Temp;
  }
}
