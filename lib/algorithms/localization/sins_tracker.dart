import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';

class SinsOutput {
  final double x, y, z; // position (m)
  final double roll, pitch, yaw; // attitude (rad)
  final bool zuptTriggered;
  const SinsOutput({
    required this.x,
    required this.y,
    required this.z,
    required this.roll,
    required this.pitch,
    required this.yaw,
    required this.zuptTriggered,
  });
}

class SinsTracker {
  static const double _g = 9.80665;

  // State
  double _qw = 1.0, _qx = 0.0, _qy = 0.0, _qz = 0.0;
  double _vx = 0.0, _vy = 0.0, _vz = 0.0;
  double _px = 0.0, _py = 0.0, _pz = 0.0;

  // Magnetometer latest
  double _mx = 0.0, _my = 0.0, _mz = 0.0;
  bool _initialized = false;

  // ZUPT Buffers
  final List<double> _aNorms = [];
  final List<double> _gNorms = [];
  static const int _win = 15;

  void reset() {
    _qw = 1;
    _qx = _qy = _qz = 0;
    _vx = _vy = _vz = 0;
    _px = _py = _pz = 0;
    _aNorms.clear();
    _gNorms.clear();
    _initialized = false;
  }

  void updateMag(double x, double y, double z) {
    _mx = x;
    _my = y;
    _mz = z;
  }

  SinsOutput update({
    required double ax,
    required double ay,
    required double az,
    required double gx,
    required double gy,
    required double gz,
    required double dt,
  }) {
    if (!_initialized) {
      _initAttitude(ax, ay, az);
      _initialized = true;
    }

    // 1. ZUPT detection
    final an = math.sqrt(ax * ax + ay * ay + az * az);
    final gn = math.sqrt(gx * gx + gy * gy + gz * gz);
    _aNorms.add(an);
    _gNorms.add(gn);
    if (_aNorms.length > _win) {
      _aNorms.removeAt(0);
      _gNorms.removeAt(0);
    }
    bool stationary = _isStill();

    // 2. Attitude Update (Mahony style)
    _mahonyUpdate(ax, ay, az, gx, gy, gz, dt);

    // 3. Body to World transform
    final worldAcc = _bodyToWorld(ax, ay, az);

    // 4. Gravity Compensation
    double lax = worldAcc.x;
    double lay = worldAcc.y;
    double laz = worldAcc.z - _g;

    // 5. Integration
    if (stationary) {
      _vx = 0;
      _vy = 0;
      _vz = 0;
    } else {
      _vx += lax * dt;
      _vy += lay * dt;
      _vz += laz * dt;
      // High-pass behavior for noise suppression
      _vx *= 0.97;
      _vy *= 0.97;
      _vz *= 0.97;
    }

    _px += _vx * dt;
    _py += _vy * dt;
    _pz += _vz * dt;

    return SinsOutput(
      x: _px,
      y: _py,
      z: _pz,
      roll: roll,
      pitch: pitch,
      yaw: yaw,
      zuptTriggered: stationary,
    );
  }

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

  void _mahonyUpdate(
    double ax,
    double ay,
    double az,
    double gx,
    double gy,
    double gz,
    double dt,
  ) {
    // 1. Normalize accelerometer
    double recipNorm = 1.0 / math.sqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // 2. Compass correction (Magnetometer)
    double ex = 0, ey = 0, ez = 0;

    // Normalize magnetometer
    double mMag = math.sqrt(_mx * _mx + _my * _my + _mz * _mz);
    if (mMag > 0.1) {
      double mx = _mx / mMag;
      double my = _my / mMag;
      double mz = _mz / mMag;

      // Reference direction of Earth's magnetic field
      double hx =
          mx * (_qw * _qw + _qx * _qx - _qy * _qy - _qz * _qz) +
          2 * my * (_qx * _qy - _qw * _qz) +
          2 * mz * (_qx * _qz + _qw * _qy);
      double hy =
          2 * mx * (_qx * _qy + _qw * _qz) +
          my * (_qw * _qw - _qx * _qx + _qy * _qy - _qz * _qz) +
          2 * mz * (_qy * _qz - _qw * _qx);
      double bx = math.sqrt(hx * hx + hy * hy);
      double bz =
          2 * mx * (_qx * _qz - _qw * _qy) +
          2 * my * (_qy * _qz + _qw * _qx) +
          mz * (_qw * _qw - _qx * _qx - _qy * _qy + _qz * _qz);

      // Estimated direction of magnetic field
      double wx =
          bx * (1.0 - 2.0 * (_qy * _qy + _qz * _qz)) +
          bz * (2.0 * (_qx * _qz - _qw * _qy));
      double wy =
          bx * (2.0 * (_qx * _qy - _qw * _qz)) +
          bz * (2.0 * (_qw * _qx + _qy * _qz));
      double wz =
          bx * (2.0 * (_qx * _qz + _qw * _qy)) +
          bz * (1.0 - 2.0 * (_qx * _qx + _qy * _qy));

      // Error is cross product between estimated and measured magnetic field
      ex += (my * wz - mz * wy);
      ey += (mz * wx - mx * wz);
      ez += (mx * wy - my * wx);
    }

    // 3. Gravity correction
    double vx = 2.0 * (_qx * _qz - _qw * _qy);
    double vy = 2.0 * (_qw * _qx + _qy * _qz);
    double vz = _qw * _qw - _qx * _qx - _qy * _qy + _qz * _qz;

    ex += (ay * vz - az * vy);
    ey += (az * vx - ax * vz);
    ez += (ax * vy - ay * vx);

    // Apply feedback
    gx += 0.5 * ex;
    gy += 0.5 * ey;
    gz += 0.5 * ez;

    // 4. Integrate quaternion
    double pa = _qx, pb = _qy, pc = _qz;
    _qw += (-pa * gx - pb * gy - pc * gz) * (0.5 * dt);
    _qx += (_qw * gx + pb * gz - pc * gy) * (0.5 * dt);
    _qy += (_qw * gy - pa * gz + pc * gx) * (0.5 * dt);
    _qz += (_qw * gz + pa * gy - pb * gx) * (0.5 * dt);

    recipNorm = 1.0 / math.sqrt(_qw * _qw + _qx * _qx + _qy * _qy + _qz * _qz);
    _qw *= recipNorm;
    _qx *= recipNorm;
    _qy *= recipNorm;
    _qz *= recipNorm;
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
    double varA =
        _aNorms.map((e) => (e - meanA) * (e - meanA)).reduce((a, b) => a + b) /
        _win;
    double meanG = _gNorms.reduce((a, b) => a + b) / _win;
    return varA < 0.04 && meanG < 0.1 && (meanA - _g).abs() < 0.5;
  }

  double get roll =>
      math.atan2(2 * (_qw * _qx + _qy * _qz), 1 - 2 * (_qx * _qx + _qy * _qy));
  double get pitch => math.asin((2 * (_qw * _qy - _qz * _qx)).clamp(-1.0, 1.0));
  double get yaw =>
      math.atan2(2 * (_qw * _qz + _qx * _qy), 1 - 2 * (_qy * _qy + _qz * _qz));
}
