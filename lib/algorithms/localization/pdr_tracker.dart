import 'dart:async';
import 'dart:math' as math;
import 'package:vector_math/vector_math_64.dart';
import 'package:imu_loc_app/algorithms/filters/orientation_fusion.dart';
import 'package:imu_loc_app/algorithms/localization/step_detector.dart';

/// Predicts position using Pedestrian Dead Reckoning (PDR).
///
/// Coordinates:
/// - OrientationFusion: Fused Pitch/Roll/Yaw (Heading)
/// - StepDetector: Event-based step trigger
/// - StepLengthEstimator: Internal to StepDetector, provides SL
class PdrTracker {
  final OrientationFusion orientation = OrientationFusion();
  final StepDetector stepDetector = StepDetector(
    deltaPitch: 0.12,
    deltaRoll: 0.12,
    deltaYaw: 0.15,
    alpha: 0.15,
  );

  // Position (Relative to start)
  double _x = 0.0;
  double _y = 0.0;
  double _z = 0.0;

  double get x => _x;
  double get y => _y;
  double get z => _z;

  StreamSubscription<int>? _stepSub;

  PdrTracker() {
    _stepSub = stepDetector.stepStream.listen((_) => _onStepDetected());
  }

  void update({
    required Vector3 accel,
    required Vector3 gyro,
    required Vector3 mag,
    required double dt,
    required int timestampMs,
  }) {
    // 1. Update orientation (Phase 1 & 2)
    orientation.update(accel: accel, gyro: gyro, mag: mag, dt: dt);

    // 2. Feed orientation to step detector (Phase 3 detection)
    stepDetector.addSensorData(
      orientation.pitch,
      orientation.roll,
      orientation.heading,
      timestampMs,
    );
  }

  void _onStepDetected() {
    // Phase 3: Position Update
    // X_new = X_old + SL * cos(HD)
    // Y_new = Y_old - SL * sin(HD)  // Flutter Y is down, but in world coords usually Y is North?
    // Let's stick to standard math: X is East (cos), Y is North (sin).

    double sl = stepDetector.lastStepLength;
    double hd = orientation.heading;

    // Displacement
    _x += sl * math.cos(hd);
    _y += sl * math.sin(hd);

    // Z is usually kept at 0 in PDR unless we use barometer/elevation models
    _z = 0.0;
  }

  void reset() {
    orientation.reset();
    stepDetector.reset();
    _x = 0.0;
    _y = 0.0;
    _z = 0.0;
  }

  void dispose() {
    _stepSub?.cancel();
    stepDetector.dispose();
  }
}
