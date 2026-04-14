import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';
import 'sins_tracker.dart' show SinsOutput;

/// State for 1D Kalman Filter
class KalmanState1D {
  Vector3 X; // [pos, vel, accel]
  Matrix3 P; // Covariance

  KalmanState1D(this.X, this.P);
}

class PaperEkfTracker {
  static const double _g = 9.80665;

  // Attitude
  double _qw = 1.0, _qx = 0.0, _qy = 0.0, _qz = 0.0;
  bool _initialized = false;
  
  // Magnetometer latest
  double _mx = 0.0, _my = 0.0, _mz = 0.0;

  // Module 3 previous states
  Vector3 _prevRawAccel = Vector3.zero();
  Vector3 _prevAccel = Vector3.zero();
  Vector3 _prevVel = Vector3.zero();
  Vector3 _prevDisp = Vector3.zero();
  Vector3 _prevDeltaAcc = Vector3.zero();

  // Module 4 Kalman States for X, Y, Z axes
  late KalmanState1D _stateX;
  late KalmanState1D _stateY;
  late KalmanState1D _stateZ;

  // Process Noise Covariance (Q)
  final Matrix3 _Q = Matrix3.identity()..scale(0.01);
  
  // Measurement Noise Covariance (R)
  // Tuned to trust Module 3's velocity and accel slightly more
  final Matrix3 _R = Matrix3.identity()..scale(0.1);

  // ZUPT Buffers
  final List<double> _aNorms = [];
  final List<double> _gNorms = [];
  static const int _win = 15;

  PaperEkfTracker() {
    _resetStates();
  }

  void _resetStates() {
    _stateX = KalmanState1D(Vector3.zero(), Matrix3.identity());
    _stateY = KalmanState1D(Vector3.zero(), Matrix3.identity());
    _stateZ = KalmanState1D(Vector3.zero(), Matrix3.identity());
  }

  void reset() {
    _qw = 1; _qx = 0; _qy = 0; _qz = 0;
    _initialized = false;
    _prevRawAccel = Vector3.zero();
    _prevAccel = Vector3.zero();
    _prevVel = Vector3.zero();
    _prevDisp = Vector3.zero();
    _prevDeltaAcc = Vector3.zero();
    _aNorms.clear();
    _gNorms.clear();
    _resetStates();
  }

  void updateMag(double x, double y, double z) {
    _mx = x;
    _my = y;
    _mz = z;
  }

  SinsOutput update({
    required double ax, required double ay, required double az,
    required double gx, required double gy, required double gz,
    required double dt,
  }) {
    if (!_initialized) {
      _initAttitude(ax, ay, az);
      _initialized = true;
    }

    // ZUPT detection
    final an = math.sqrt(ax * ax + ay * ay + az * az);
    final gn = math.sqrt(gx * gx + gy * gy + gz * gz);
    _aNorms.add(an);
    _gNorms.add(gn);
    if (_aNorms.length > _win) {
      _aNorms.removeAt(0);
      _gNorms.removeAt(0);
    }
    bool stationary = _isStill();

    // Module 1: Calibration (Assume pre-calibrated or 0 bias for this implementation)
    // Module 2: Sensor Fusion & Gravity Removal
    _mahonyUpdate(ax, ay, az, gx, gy, gz, dt);
    final worldAcc = _bodyToWorld(ax, ay, az);
    
    // Gravity Compensation
    double lax = worldAcc.x;
    double lay = worldAcc.y;
    double laz = worldAcc.z - _g;

    Vector3 currentAccel = Vector3(lax, lay, laz);

    // Filter extremely small accelerations when stationary
    if (stationary) {
      currentAccel.setZero();
    }

    // Module 3: Displacement Calculation (Jerk Integration)
    // 1. Calculate Acceleration Change (Jerk * dt) to avoid dt-fluctuation noise amplification
    Vector3 deltaAcc = currentAccel - _prevRawAccel;

    // 2. Trapeze Integration for Acceleration (filtered without division/multiplication by fluctuating dt)
    Vector3 accelMod3 = _prevAccel + (_prevDeltaAcc + deltaAcc) * 0.5;

    // 3. Double Integration for Velocity
    Vector3 velMod3 = _prevVel + ((_prevAccel + accelMod3) * 0.5) * dt;

    // Apply high-pass (leaky integrator) behavior to strictly bound velocity drift
    velMod3.scale(0.95);

    // Apply ZUPT to Velocity if stationary
    if (stationary) {
      velMod3.setZero();
      accelMod3.setZero();
      deltaAcc.setZero();
    }

    // 4. Triple Integration for Displacement
    Vector3 dispMod3 = _prevDisp + ((_prevVel + velMod3) * 0.5) * dt;
    
    // Also softly constrain displacement from endless random wandering
    dispMod3.scale(0.99);

    // Module 4: Position Estimation (Extended Kalman Filter)
    _applyEKF(_stateX, dispMod3.x, velMod3.x, accelMod3.x, dt);
    _applyEKF(_stateY, dispMod3.y, velMod3.y, accelMod3.y, dt);
    _applyEKF(_stateZ, dispMod3.z, velMod3.z, accelMod3.z, dt);

    // Force stationary states in EKF if ZUPT triggered
    if (stationary) {
      _stateX.X.y = 0; _stateX.X.z = 0; // vel, acc = 0
      _stateY.X.y = 0; _stateY.X.z = 0;
      _stateZ.X.y = 0; _stateZ.X.z = 0;
    }

    // State Updates for next iteration
    _prevRawAccel = currentAccel;
    _prevDeltaAcc = deltaAcc;
    _prevAccel = accelMod3;
    _prevVel = velMod3;
    _prevDisp = dispMod3;

    return SinsOutput(
      x: _stateX.X.x,
      y: _stateY.X.x,
      z: _stateZ.X.x,
      roll: roll,
      pitch: pitch,
      yaw: yaw,
      zuptTriggered: stationary,
    );
  }

  void _applyEKF(KalmanState1D state, double measDisp, double measVel, double measAcc, double dt) {
    // 1. Predicted State Estimate
    // X_pred = F * X_prev
    // F = [1, dt, 0.5*dt^2]
    //     [0,  1,       dt]
    //     [0,  0,        1]
    Matrix3 F = Matrix3(
      1.0, 0.0, 0.0,
      dt, 1.0, 0.0,
      0.5 * dt * dt, dt, 1.0,
    ); // note vector_math Matrix3 is transposed in constructor (col-major), so:
    // col 0: 1, 0, 0
    // col 1: dt, 1, 0
    // col 2: 0.5*dt^2, dt, 1

    Vector3 xPred = F.transform(state.X.clone());

    // 2. Predicted Covariance Estimate: P_pred = F * P_prev * F^T + Q
    Matrix3 Ft = F.clone()..transpose();
    Matrix3 F_P = F * state.P;
    Matrix3 PPred = (F_P * Ft) + _Q;

    // 3. Innovation
    // H = I (3x3)
    Vector3 Z = Vector3(measDisp, measVel, measAcc);
    Vector3 Y = Z - xPred;

    // 4. Innovation Covariance: S = H * P_pred * H^T + R => S = P_pred + R
    Matrix3 S = PPred + _R;

    // 5. Kalman Gain: K = P_pred * H^T * S^-1 => K = P_pred * S^-1
    Matrix3 SInv = S.clone();
    SInv.invert();
    Matrix3 K = PPred * SInv;

    // 6. Updated State Estimate: X_upd = X_pred + K * Y
    state.X = xPred + K.transform(Y);

    // 7. Updated Covariance Estimate: P_upd = (I - K*H) * P_pred => (I - K) * P_pred
    Matrix3 I_minus_K = Matrix3.identity() - K;
    state.P = I_minus_K * PPred;
  }

  // Same orientation helpers as SinsTracker
  void _initAttitude(double ax, double ay, double az) {
    double norm = math.sqrt(ax * ax + ay * ay + az * az);
    if (norm < 0.1) return;
    double r = math.atan2(ay, az);
    double p = math.atan2(-ax, math.sqrt(ay * ay + az * az));
    double cp = math.cos(p * 0.5), sp = math.sin(p * 0.5);
    double cr = math.cos(r * 0.5), sr = math.sin(r * 0.5);
    _qw = cr * cp;
    _qx = sr * cp;
    _qy = cr * sp;
    _qz = -sr * sp;
  }

  void _mahonyUpdate(double ax, double ay, double az, double gx, double gy, double gz, double dt) {
    double recipNorm = 1.0 / math.sqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

    double ex = 0, ey = 0, ez = 0;
    double mMag = math.sqrt(_mx * _mx + _my * _my + _mz * _mz);
    if (mMag > 0.1) {
      double mx = _mx / mMag; double my = _my / mMag; double mz = _mz / mMag;
      double hx = mx * (_qw * _qw + _qx * _qx - _qy * _qy - _qz * _qz) + 2 * my * (_qx * _qy - _qw * _qz) + 2 * mz * (_qx * _qz + _qw * _qy);
      double hy = 2 * mx * (_qx * _qy + _qw * _qz) + my * (_qw * _qw - _qx * _qx + _qy * _qy - _qz * _qz) + 2 * mz * (_qy * _qz - _qw * _qx);
      double bx = math.sqrt(hx * hx + hy * hy);
      double bz = 2 * mx * (_qx * _qz - _qw * _qy) + 2 * my * (_qy * _qz + _qw * _qx) + mz * (_qw * _qw - _qx * _qx - _qy * _qy + _qz * _qz);
      double wx = bx * (1.0 - 2.0 * (_qy * _qy + _qz * _qz)) + bz * (2.0 * (_qx * _qz - _qw * _qy));
      double wy = bx * (2.0 * (_qx * _qy - _qw * _qz)) + bz * (2.0 * (_qw * _qx + _qy * _qz));
      double wz = bx * (2.0 * (_qx * _qz + _qw * _qy)) + bz * (1.0 - 2.0 * (_qx * _qx + _qy * _qy));
      ex += (my * wz - mz * wy); ey += (mz * wx - mx * wz); ez += (mx * wy - my * wx);
    }

    double vx = 2.0 * (_qx * _qz - _qw * _qy);
    double vy = 2.0 * (_qw * _qx + _qy * _qz);
    double vz = _qw * _qw - _qx * _qx - _qy * _qy + _qz * _qz;
    ex += (ay * vz - az * vy); ey += (az * vx - ax * vz); ez += (ax * vy - ay * vx);

    gx += 0.5 * ex; gy += 0.5 * ey; gz += 0.5 * ez;

    double pa = _qx, pb = _qy, pc = _qz;
    _qw += (-pa * gx - pb * gy - pc * gz) * (0.5 * dt);
    _qx += (_qw * gx + pb * gz - pc * gy) * (0.5 * dt);
    _qy += (_qw * gy - pa * gz + pc * gx) * (0.5 * dt);
    _qz += (_qw * gz + pa * gy - pb * gx) * (0.5 * dt);

    recipNorm = 1.0 / math.sqrt(_qw * _qw + _qx * _qx + _qy * _qy + _qz * _qz);
    _qw *= recipNorm; _qx *= recipNorm; _qy *= recipNorm; _qz *= recipNorm;
  }

  Vector3 _bodyToWorld(double ax, double ay, double az) {
    double r00 = 1.0 - 2.0 * (_qy * _qy + _qz * _qz);
    double r01 = 2.0 * (_qx * _qy - _qw * _qz);
    double r02 = 2.0 * (_qx * _qz + _qw * _qy);
    double r10 = 2.0 * (_qx * _qy + _qw * _qz);
    double r11 = 1.0 - 2.0 * (_qx * _qx + _qz * _qz);
    double r12 = 2.0 * (_qy * _qz - _qw * _qx);
    double r20 = 2.0 * (_qx * _qz - _qw * _qy);
    double r21 = 2.0 * (_qy * _qz + _qw * _qx);
    double r22 = 1.0 - 2.0 * (_qx * _qx + _qy * _qy);
    return Vector3(
      r00 * ax + r01 * ay + r02 * az,
      r10 * ax + r11 * ay + r12 * az,
      r20 * ax + r21 * ay + r22 * az,
    );
  }

  bool _isStill() {
    if (_aNorms.length < _win) return false;
    double meanA = _aNorms.reduce((a, b) => a + b) / _win;
    double varA = _aNorms.map((e) => (e - meanA) * (e - meanA)).reduce((a, b) => a + b) / _win;
    double meanG = _gNorms.reduce((a, b) => a + b) / _win;
    return varA < 0.04 && meanG < 0.1 && (meanA - _g).abs() < 0.5;
  }

  double get roll => math.atan2(2 * (_qw * _qx + _qy * _qz), 1 - 2 * (_qx * _qx + _qy * _qy));
  double get pitch => math.asin((2 * (_qw * _qy - _qz * _qx)).clamp(-1.0, 1.0));
  double get yaw => math.atan2(2 * (_qw * _qz + _qx * _qy), 1 - 2 * (_qy * _qy + _qz * _qz));
}
