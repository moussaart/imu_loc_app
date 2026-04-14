import 'dart:async';
import 'dart:math' as math;
import 'package:flutter/material.dart';
import 'package:sensors_plus/sensors_plus.dart';
import 'package:vector_math/vector_math_64.dart' as v64;
import 'package:imu_loc_app/algorithms/localization/pdr_tracker.dart';
import 'package:imu_loc_app/algorithms/localization/sins_tracker.dart';
import 'package:imu_loc_app/algorithms/localization/paper_ekf_tracker.dart';
import 'package:imu_loc_app/algorithms/filters/orientation_fusion.dart'
    show FusionMethod;

// ── 3-D point ─────────────────────────────────────────────────────────────

class Point3D {
  final double x, y, z;
  const Point3D(this.x, this.y, this.z);
  static const zero = Point3D(0, 0, 0);
}

// ── Output ────────────────────────────────────────────────────────────────
// Removed SinsOutput as PdrTracker state is accessed directly

// ── Page ──────────────────────────────────────────────────────────────────

class LocalizationPage extends StatefulWidget {
  const LocalizationPage({super.key});

  @override
  State<LocalizationPage> createState() => _LocalizationPageState();
}

enum TrackingMode { pdr, sins, ekf }

class _LocalizationPageState extends State<LocalizationPage> {
  final PdrTracker _tracker = PdrTracker();
  final SinsTracker _sinsTracker = SinsTracker();
  final PaperEkfTracker _ekfTracker = PaperEkfTracker();
  TrackingMode _mode = TrackingMode.pdr;
  FusionMethod _orientationMethod = FusionMethod.kalman;

  final List<Point3D> _trajectory = [Point3D.zero];

  StreamSubscription<AccelerometerEvent>? _accelSub;
  StreamSubscription<GyroscopeEvent>? _gyroSub;
  StreamSubscription<MagnetometerEvent>? _magSub;

  List<double>? _latestAccel;
  v64.Vector3? _lastMag;
  DateTime? _lastTs;
  bool _isRunning = false;
  bool _zupt = false;
  double _roll = 0.0, _pitch = 0.0, _yaw = 0.0;

  // ── Camera angles (Fixed Elevation, Rotatable Azimuth) ───────────────
  double _azimuth = math.pi / 4; // 45 degrees
  final double _elevation = math.asin(1 / math.sqrt(3)); // ~35.26 degrees

  double _scale = 120.0;
  double _scaleStart = 120.0;

  // ── Controls ─────────────────────────────────────────────────────────

  void _start() {
    _tracker.reset();
    setState(() {
      _trajectory.clear();
      _trajectory.add(Point3D.zero);
      _isRunning = true;
      _zupt = false;
    });
    const dt = Duration(milliseconds: 10);

    _accelSub = accelerometerEventStream(samplingPeriod: dt).listen((e) {
      _latestAccel = [e.x, e.y, e.z];
    });

    _magSub = magnetometerEventStream(samplingPeriod: dt).listen((e) {
      // _tracker.orientation handles the mag vector
      _tracker.stepDetector.lastStatus = "Orientation: Active";
      // We'll pass the mag data in the main update loop if we want to be synchronous,
      // or the tracker can store it. Let's make the tracker store it.
      _lastMag = v64.Vector3(e.x, e.y, e.z);
    });

    _gyroSub = gyroscopeEventStream(samplingPeriod: dt).listen((e) {
      if (_latestAccel == null) return;
      final now = DateTime.now();
      if (_lastTs != null) {
        final dtVal = now.difference(_lastTs!).inMilliseconds / 1000.0;
        if (dtVal > 0 && dtVal < 0.5) {
          final a = _latestAccel!;

          if (_mode == TrackingMode.pdr) {
            _tracker.orientation.method = _orientationMethod;
            _tracker.update(
              accel: v64.Vector3(a[0], a[1], a[2]),
              gyro: v64.Vector3(e.x, e.y, e.z),
              mag: _lastMag ?? v64.Vector3(0, 0, 0),
              dt: dtVal,
              timestampMs: now.millisecondsSinceEpoch,
            );

            if (mounted) {
              setState(() {
                _trajectory.add(Point3D(_tracker.x, _tracker.y, _tracker.z));
                _zupt = !_tracker.stepDetector.lastStatus.contains("STEP");
                _roll = _tracker.orientation.roll;
                _pitch = _tracker.orientation.pitch;
                _yaw = _tracker.orientation.heading;
              });
            }
          } else if (_mode == TrackingMode.sins) {
            if (_lastMag != null) {
              _sinsTracker.updateMag(_lastMag!.x, _lastMag!.y, _lastMag!.z);
            }
            final output = _sinsTracker.update(
              ax: a[0],
              ay: a[1],
              az: a[2],
              gx: e.x,
              gy: e.y,
              gz: e.z,
              dt: dtVal,
            );

            if (mounted) {
              setState(() {
                _trajectory.add(Point3D(output.x, output.y, output.z));
                _zupt = output.zuptTriggered;
                _roll = output.roll;
                _pitch = output.pitch;
                _yaw = output.yaw;
              });
            }
          } else if (_mode == TrackingMode.ekf) {
            if (_lastMag != null) {
              _ekfTracker.updateMag(_lastMag!.x, _lastMag!.y, _lastMag!.z);
            }
            final output = _ekfTracker.update(
              ax: a[0],
              ay: a[1],
              az: a[2],
              gx: e.x,
              gy: e.y,
              gz: e.z,
              dt: dtVal,
            );

            if (mounted) {
              setState(() {
                _trajectory.add(Point3D(output.x, output.y, output.z));
                _zupt = output.zuptTriggered;
                _roll = output.roll;
                _pitch = output.pitch;
                _yaw = output.yaw;
              });
            }
          }
        }
      }
      _lastTs = now;
    });
  }

  void _stop() {
    _accelSub?.cancel();
    _gyroSub?.cancel();
    _magSub?.cancel();
    if (mounted) {
      setState(() {
        _isRunning = false;
        _lastTs = null;
      });
    }
  }

  void _reset() {
    _tracker.reset();
    _sinsTracker.reset();
    _ekfTracker.reset();
    _lastMag = null;
    if (mounted) {
      setState(() {
        _trajectory.clear();
        _trajectory.add(Point3D.zero);
        _zupt = false;
      });
    }
  }

  @override
  void dispose() {
    _accelSub?.cancel();
    _gyroSub?.cancel();
    _magSub?.cancel();
    _tracker.dispose();
    super.dispose();
  }

  // ── Build ─────────────────────────────────────────────────────────────

  @override
  Widget build(BuildContext context) {
    final cur = _trajectory.last;

    return Scaffold(
      backgroundColor: const Color(0xFF07070F),
      appBar: AppBar(
        title: const Text(
          'Pedestrian 3D Localization',
          style: TextStyle(fontWeight: FontWeight.bold),
        ),
        backgroundColor: const Color(0xFF0F0F1A),
        foregroundColor: Colors.white,
        elevation: 0,
        actions: [
          if (_mode == TrackingMode.pdr)
            Padding(
              padding: const EdgeInsets.only(right: 16.0),
              child: DropdownButtonHideUnderline(
                child: DropdownButton<FusionMethod>(
                  value: _orientationMethod,
                  dropdownColor: const Color(0xFF0F0F1A),
                  icon: const Icon(Icons.tune, color: Colors.white70, size: 20),
                  style: const TextStyle(
                    color: Colors.white,
                    fontSize: 12,
                    fontWeight: FontWeight.bold,
                  ),
                  onChanged: (FusionMethod? newValue) {
                    if (newValue != null) {
                      setState(() {
                        _orientationMethod = newValue;
                        _tracker.orientation.method = _orientationMethod;
                      });
                    }
                  },
                  items: FusionMethod.values.map((FusionMethod method) {
                    return DropdownMenuItem<FusionMethod>(
                      value: method,
                      child: Text(method.name.toUpperCase()),
                    );
                  }).toList(),
                ),
              ),
            ),
        ],
      ),
      body: Column(
        children: [
          // ── Method Selector ───────────────────────────────────────────
          Padding(
            padding: const EdgeInsets.fromLTRB(16, 16, 16, 0),
            child: SegmentedButton<TrackingMode>(
              segments: const [
                ButtonSegment(
                  value: TrackingMode.pdr,
                  label: Text('PDR (Step-based)'),
                  icon: Icon(Icons.directions_walk_rounded),
                ),
                ButtonSegment(
                  value: TrackingMode.sins,
                  label: Text('SINS (Inertial)'),
                  icon: Icon(Icons.rocket_launch_rounded),
                ),
                ButtonSegment(
                  value: TrackingMode.ekf,
                  label: Text('EKF (Jerk)'),
                  icon: Icon(Icons.filter_center_focus),
                ),
              ],
              selected: {_mode},
              onSelectionChanged: (Set<TrackingMode> newSelection) {
                setState(() {
                  _mode = newSelection.first;
                  _reset();
                });
              },
              style: ButtonStyle(
                backgroundColor: WidgetStateProperty.resolveWith<Color?>(
                  (states) => states.contains(WidgetState.selected)
                      ? Colors.blueAccent.withAlpha(40)
                      : Colors.transparent,
                ),
                foregroundColor: WidgetStateProperty.resolveWith<Color?>(
                  (states) => states.contains(WidgetState.selected)
                      ? Colors.blueAccent
                      : Colors.white54,
                ),
                side: WidgetStateProperty.all(
                  BorderSide(color: Colors.blueAccent.withAlpha(80)),
                ),
              ),
            ),
          ),

          // ── 3D Viewport ───────────────────────────────────────────────
          Expanded(
            child: GestureDetector(
              onScaleStart: (d) {
                _scaleStart = _scale;
              },
              onScaleUpdate: (d) {
                if (mounted) {
                  setState(() {
                    _azimuth += d.focalPointDelta.dx * 0.005;
                    if (d.scale != 1.0) {
                      _scale = (_scaleStart * d.scale).clamp(20.0, 800.0);
                    }
                  });
                }
              },
              child: Container(
                margin: const EdgeInsets.fromLTRB(16, 16, 16, 8),
                decoration: BoxDecoration(
                  gradient: const RadialGradient(
                    colors: [Color(0xFF151525), Color(0xFF080812)],
                    radius: 0.8,
                  ),
                  borderRadius: BorderRadius.circular(20),
                  border: Border.all(
                    color: Colors.blueAccent.withAlpha(40),
                    width: 1.5,
                  ),
                  boxShadow: [
                    BoxShadow(
                      color: Colors.blueAccent.withAlpha(20),
                      blurRadius: 15,
                      spreadRadius: 2,
                    ),
                  ],
                ),
                child: ClipRRect(
                  borderRadius: BorderRadius.circular(20),
                  child: RepaintBoundary(
                    child: CustomPaint(
                      size: Size.infinite,
                      painter: Trajectory3DPainter(
                        trajectory: List.unmodifiable(_trajectory),
                        azimuth: _azimuth,
                        elevation: _elevation,
                        zoomScale: _scale,
                        zuptActive: _zupt,
                        roll: _roll,
                        pitch: _pitch,
                        yaw: _yaw,
                      ),
                    ),
                  ),
                ),
              ),
            ),
          ),

          // ── Hint ─────────────────────────────────────────────────────
          const Padding(
            padding: EdgeInsets.only(bottom: 8),
            child: Text(
              'Drag to Orbit  |  Pinch to Zoom',
              style: TextStyle(
                color: Colors.white54,
                fontSize: 13,
                letterSpacing: 1.1,
              ),
            ),
          ),

          // ── Position stats ────────────────────────────────────────────
          Padding(
            padding: const EdgeInsets.symmetric(horizontal: 20, vertical: 8),
            child: Container(
              padding: const EdgeInsets.symmetric(vertical: 12),
              decoration: BoxDecoration(
                color: Colors.white.withAlpha(10),
                borderRadius: BorderRadius.circular(16),
              ),
              child: Row(
                mainAxisAlignment: MainAxisAlignment.spaceEvenly,
                children: [
                  _StatChip('X', cur.x, Colors.redAccent),
                  _StatChip('Y', cur.y, Colors.greenAccent),
                  _StatChip('Z', cur.z, Colors.blueAccent),
                  Container(
                    padding: const EdgeInsets.symmetric(
                      horizontal: 14,
                      vertical: 8,
                    ),
                    decoration: BoxDecoration(
                      color: (_zupt ? Colors.greenAccent : Colors.orangeAccent)
                          .withAlpha(20),
                      borderRadius: BorderRadius.circular(20),
                      border: Border.all(
                        color: _zupt ? Colors.greenAccent : Colors.orangeAccent,
                        width: 1.5,
                      ),
                    ),
                    child: Text(
                      _zupt ? 'STILL' : 'MOTION',
                      style: TextStyle(
                        color: _zupt ? Colors.greenAccent : Colors.orangeAccent,
                        fontWeight: FontWeight.w900,
                        letterSpacing: 1.2,
                        fontSize: 12,
                      ),
                    ),
                  ),
                ],
              ),
            ),
          ),

          // ── Controls ──────────────────────────────────────────────────
          Padding(
            padding: const EdgeInsets.fromLTRB(20, 4, 20, 24),
            child: Row(
              children: [
                Expanded(
                  child: _isRunning
                      ? ElevatedButton.icon(
                          onPressed: _stop,
                          icon: const Icon(Icons.waves),
                          label: const Text('STOP TRACKING'),
                          style: ElevatedButton.styleFrom(
                            backgroundColor: Colors.redAccent.shade700,
                            foregroundColor: Colors.white,
                            padding: const EdgeInsets.symmetric(vertical: 16),
                            shape: RoundedRectangleBorder(
                              borderRadius: BorderRadius.circular(16),
                            ),
                          ),
                        )
                      : ElevatedButton.icon(
                          onPressed: _start,
                          icon: const Icon(Icons.radar_rounded),
                          label: const Text('BEGIN TRACKING'),
                          style: ElevatedButton.styleFrom(
                            backgroundColor: Colors.blueAccent.shade700,
                            foregroundColor: Colors.white,
                            padding: const EdgeInsets.symmetric(vertical: 16),
                            shape: RoundedRectangleBorder(
                              borderRadius: BorderRadius.circular(16),
                            ),
                          ),
                        ),
                ),
                const SizedBox(width: 12),
                Container(
                  decoration: BoxDecoration(
                    color: Colors.white.withAlpha(15),
                    borderRadius: BorderRadius.circular(16),
                  ),
                  child: IconButton(
                    onPressed: _reset,
                    icon: const Icon(
                      Icons.restart_alt_rounded,
                      color: Colors.cyanAccent,
                    ),
                    iconSize: 28,
                    padding: const EdgeInsets.all(14),
                    tooltip: 'Reset Map',
                  ),
                ),
              ],
            ),
          ),
        ],
      ),
    );
  }
}

// ── Stat chip ─────────────────────────────────────────────────────────────

class _StatChip extends StatelessWidget {
  final String label;
  final double value;
  final Color color;
  const _StatChip(this.label, this.value, this.color);

  @override
  Widget build(BuildContext context) => Column(
    mainAxisSize: MainAxisSize.min,
    children: [
      Text(
        label,
        style: TextStyle(
          color: color,
          fontWeight: FontWeight.bold,
          fontSize: 13,
        ),
      ),
      const SizedBox(height: 2),
      Text(
        '${value.toStringAsFixed(2)}m',
        style: const TextStyle(
          color: Colors.white,
          fontSize: 15,
          fontWeight: FontWeight.w500,
        ),
      ),
    ],
  );
}

// ── 3-D Painter ───────────────────────────────────────────────────────────

class Trajectory3DPainter extends CustomPainter {
  final List<Point3D> trajectory;
  final double azimuth, elevation, zoomScale;
  final bool zuptActive;
  final double roll, pitch, yaw;

  const Trajectory3DPainter({
    required this.trajectory,
    required this.azimuth,
    required this.elevation,
    required this.zoomScale,
    required this.zuptActive,
    required this.roll,
    required this.pitch,
    required this.yaw,
  });

  Point3D _rotateBodyToWorld(Point3D v) {
    // Rotation sequence: Yaw -> Pitch -> Roll (Z-Y-X)
    final cy = math.cos(yaw), sy = math.sin(yaw);
    final cp = math.cos(pitch), sp = math.sin(pitch);
    final cr = math.cos(roll), sr = math.sin(roll);

    double x = v.x, y = v.y, z = v.z;

    // Rx (Roll)
    double y1 = cr * y - sr * z;
    double z1 = sr * y + cr * z;
    y = y1;
    z = z1;

    // Ry (Pitch)
    double x2 = cp * x + sp * z;
    double z2 = -sp * x + cp * z;
    x = x2;
    z = z2;

    // Rz (Yaw)
    double x3 = cy * x - sy * y;
    double y3 = sy * x + cy * y;
    x = x3;
    y = y3;

    return Point3D(x * 0.5, y * 0.5, z * 0.5);
  }

  Offset _project(Point3D p, Offset centre, double fov) {
    double cx = p.x;
    double cy = p.z; // Z is UP
    double cz = p.y; // Y is Depth

    final ca = math.cos(azimuth), sa = math.sin(azimuth);
    double rx = ca * cx - sa * cz;
    double rz = sa * cx + ca * cz;
    double ry = cy;

    final ce = math.cos(elevation), se = math.sin(elevation);
    double ey = ce * ry + se * rz;
    double ez = -se * ry + ce * rz;

    final dist = fov + ez;
    if (dist < 0.1) return centre;
    final projScale = zoomScale * fov / dist;

    return Offset(centre.dx + rx * projScale, centre.dy - ey * projScale);
  }

  @override
  void paint(Canvas canvas, Size size) {
    final centre = Offset(size.width / 2, size.height / 2);
    const fov = 5.0;
    const gridR = 5.0;
    const gridStep = 0.5;

    // 1. Grid
    final gridPaint = Paint()..strokeWidth = 1.0;
    for (double v = -gridR; v <= gridR; v += gridStep) {
      for (double u = -gridR; u < gridR; u += gridStep) {
        double r1 = math.sqrt(v * v + u * u);
        if (r1 < gridR) {
          double opacity = (1.0 - (r1 / gridR)).clamp(0.0, 1.0) * 0.3;
          gridPaint.color = Colors.blueAccent.withAlpha(
            (opacity * 255).toInt(),
          );
          final a1 = _project(Point3D(u, v, 0), centre, fov);
          final a2 = _project(Point3D(u + gridStep, v, 0), centre, fov);
          canvas.drawLine(a1, a2, gridPaint);
          final b1 = _project(Point3D(v, u, 0), centre, fov);
          final b2 = _project(Point3D(v, u + gridStep, 0), centre, fov);
          canvas.drawLine(b1, b2, gridPaint);
        }
      }
    }

    // 2. Fixed Frame at Origin
    _drawFixedFrame(canvas, centre, fov);

    // 3. Trajectory
    if (trajectory.length > 1) {
      final path = Path();
      bool first = true;
      for (final p in trajectory) {
        final proj = _project(p, centre, fov);
        if (first) {
          path.moveTo(proj.dx, proj.dy);
          first = false;
        } else {
          path.lineTo(proj.dx, proj.dy);
        }
      }
      canvas.drawPath(
        path,
        Paint()
          ..color = Colors.cyanAccent.withAlpha(80)
          ..style = PaintingStyle.stroke
          ..strokeWidth = 6.0
          ..maskFilter = const MaskFilter.blur(BlurStyle.normal, 3.0),
      );
      canvas.drawPath(
        path,
        Paint()
          ..color = Colors.cyanAccent
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2.0,
      );
    }

    // 3. Current Head
    if (trajectory.isNotEmpty) {
      final cur = trajectory.last;
      final pos3D = _project(cur, centre, fov);
      final dotColor = zuptActive ? Colors.greenAccent : Colors.orangeAccent;

      canvas.drawCircle(
        pos3D,
        15,
        Paint()
          ..color = dotColor.withAlpha(100)
          ..maskFilter = const MaskFilter.blur(BlurStyle.normal, 5.0),
      );
      canvas.drawCircle(pos3D, 6, Paint()..color = dotColor);
      canvas.drawCircle(
        pos3D,
        8,
        Paint()
          ..color = Colors.white
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2,
      );

      // Orientation axis
      const double len = 0.6;
      final bx = _rotateBodyToWorld(const Point3D(len, 0, 0));
      final by = _rotateBodyToWorld(const Point3D(0, len, 0));
      final bz = _rotateBodyToWorld(const Point3D(0, 0, len));

      _drawVec(canvas, centre, fov, cur, bx, Colors.redAccent);
      _drawVec(canvas, centre, fov, cur, by, Colors.greenAccent);
      _drawVec(canvas, centre, fov, cur, bz, Colors.blueAccent);
    }
  }

  void _drawVec(
    Canvas c,
    Offset ctr,
    double fov,
    Point3D origin,
    Point3D v,
    Color col,
  ) {
    final a = _project(origin, ctr, fov);
    final b = _project(
      Point3D(origin.x + v.x, origin.y + v.y, origin.z + v.z),
      ctr,
      fov,
    );
    c.drawLine(
      a,
      b,
      Paint()
        ..color = col
        ..strokeWidth = 2.5,
    );
  }

  void _drawFixedFrame(Canvas canvas, Offset centre, double fov) {
    const double len = 1.0;
    final origin = Point3D.zero;

    // X Axis (Red)
    _drawAxis(
      canvas,
      centre,
      fov,
      origin,
      const Point3D(len, 0, 0),
      Colors.redAccent,
      "X",
    );
    // Y Axis (Green)
    _drawAxis(
      canvas,
      centre,
      fov,
      origin,
      const Point3D(0, len, 0),
      Colors.greenAccent,
      "Y",
    );
    // Z Axis (Blue)
    _drawAxis(
      canvas,
      centre,
      fov,
      origin,
      const Point3D(0, 0, len),
      Colors.blueAccent,
      "Z",
    );

    // Origin Point
    final p0 = _project(origin, centre, fov);
    canvas.drawCircle(p0, 3, Paint()..color = Colors.white70);
  }

  void _drawAxis(
    Canvas canvas,
    Offset centre,
    double fov,
    Point3D origin,
    Point3D direction,
    Color color,
    String label,
  ) {
    final a = _project(origin, centre, fov);
    final target = Point3D(
      origin.x + direction.x,
      origin.y + direction.y,
      origin.z + direction.z,
    );
    final b = _project(target, centre, fov);

    final paint = Paint()
      ..color = color
      ..strokeWidth = 2.0
      ..strokeCap = StrokeCap.round;

    // Draw axis line
    canvas.drawLine(a, b, paint);

    // Draw label
    final textPainter = TextPainter(
      text: TextSpan(
        text: label,
        style: TextStyle(
          color: color,
          fontSize: 10,
          fontWeight: FontWeight.bold,
        ),
      ),
      textDirection: TextDirection.ltr,
    );
    textPainter.layout();
    textPainter.paint(canvas, b + const Offset(5, -5));
  }

  @override
  bool shouldRepaint(covariant Trajectory3DPainter old) => true;
}
