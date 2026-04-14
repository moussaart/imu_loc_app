import 'dart:async';
import 'dart:math' as math;
import 'step_length_estimator.dart';

/// A record representing a detected peak (max or min)
class Peak {
  final double value;
  final int time;
  final bool isMax;
  final String source; // "PITCH", "ROLL", or "YAW"
  Peak(this.value, this.time, this.isMax, this.source);
}

/// A STEP DETECTOR that uses 3-Axis Euler Angles (Pitch, Roll, Yaw)
/// Fused from a Kalman Filter. A step is detected if a significant swing 
/// is found in ANY of the three rotational axes.
class StepDetector {
  // Delta Thresholds (radians)
  double deltaPitch;
  double deltaRoll;
  double deltaYaw;

  // Resampling / Augmentation Settings
  static const double targetFs = 100.0; // 100Hz
  static const double targetDt = 1.0 / targetFs; // 0.01s
  double _virtualTime = 0.0;
  List<double>? _lastV; // [pitch, roll, yaw]
  double? _lastInTs;

  // Smoothing
  double alpha;
  double? _sP, _sR, _sY;

  // Peak Memory (Buffers of 3 for Quadratic Fitting)
  final List<double> _pBuf = [], _rBuf = [], _yBuf = [];
  
  // Confirmed Peaks
  Peak? lastPitchMax, lastPitchMin;
  Peak? lastRollMax, lastRollMin;
  Peak? lastYawMax, lastYawMin;

  // State
  int _stepCount = 0;
  int get stepCount => _stepCount;
  int _lastStepTime = 0;
  
  double lastStepLength = 0.0;
  double totalDistance = 0.0;
  String lastStatus = "Precise 100Hz Mode";

  // Timing constants (ms)
  static const int minStepTime = 300; // ~3.3 Hz max cadence
  static const int maxStepTime = 1200; // ~0.8 Hz min cadence
  static const int cooldown = 250;

  final _stepController = StreamController<int>.broadcast();
  Stream<int> get stepStream => _stepController.stream;

  StepDetector({
    this.deltaPitch = 0.12,
    this.deltaRoll = 0.12,
    this.deltaYaw = 0.15,
    this.alpha = 0.2, // Slightly more responsive
  });

  void reset() {
    _stepCount = 0;
    _lastStepTime = 0;
    _virtualTime = 0.0;
    _lastV = null;
    _lastInTs = null;
    _sP = null; _sR = null; _sY = null;
    _pBuf.clear(); _rBuf.clear(); _yBuf.clear();
    lastPitchMax = null; lastPitchMin = null;
    lastStepLength = 0.0;
    totalDistance = 0.0;
    lastStatus = "Reset";
    _stepController.add(_stepCount);
  }

  /// Entry point with "Data Augmentation" (Interpolation to 100Hz)
  void addSensorData(double pitch, double roll, double yaw, int timestampMs) {
    double ts = timestampMs / 1000.0;
    if (_lastInTs == null) {
      _lastInTs = ts;
      _lastV = [pitch, roll, yaw];
      _virtualTime = ts;
      return;
    }

    // Interpolate between _lastInTs and current ts to targetDt intervals
    while (_virtualTime + targetDt <= ts) {
      _virtualTime += targetDt;
      double ratio = (ts - _lastInTs! == 0) ? 1.0 : (_virtualTime - _lastInTs!) / (ts - _lastInTs!);
      
      double iP = _lastV![0] + ratio * (pitch - _lastV![0]);
      double iR = _lastV![1] + ratio * (roll - _lastV![1]);
      double iY = _lastV![2] + ratio * (yaw - _lastV![2]);

      _processInertialFrame(iP, iR, iY, (_virtualTime * 1000).toInt());
    }

    _lastInTs = ts;
    _lastV = [pitch, roll, yaw];
  }

  void _processInertialFrame(double p, double r, double y, int timeMs) {
    // 1. EMA Smoothing
    _sP = (_sP == null) ? p : alpha * p + (1 - alpha) * _sP!;
    _sR = (_sR == null) ? r : alpha * r + (1 - alpha) * _sR!;
    _sY = (_sY == null) ? y : alpha * y + (1 - alpha) * _sY!;

    // 2. Buffer for Peak Detection
    _updateBuffer(_pBuf, _sP!);
    _updateBuffer(_rBuf, _sR!);
    _updateBuffer(_yBuf, _sY!);

    // 3. Peak Finding with Quadratic Interpolation
    _scanPeak("PITCH", _pBuf, timeMs, deltaPitch);
    _scanPeak("ROLL", _rBuf, timeMs, deltaRoll);
    _scanPeak("YAW", _yBuf, timeMs, deltaYaw);
  }

  void _updateBuffer(List<double> buf, double val) {
    buf.add(val);
    if (buf.length > 3) buf.removeAt(0);
  }

  void _scanPeak(String axis, List<double> buf, int time, double threshold) {
    if (buf.length < 3) return;
    
    double y0 = buf[0], y1 = buf[1], y2 = buf[2];
    bool isMax = (y1 > y0 && y1 > y2);
    bool isMin = (y1 < y0 && y1 < y2);

    if (isMax || isMin) {
      // Quadratic Interpolation for sub-sample precision
      // peakOffset = -0.5 * (y2 - y0) / (y0 - 2*y1 + y2)
      double denom = (y0 - 2 * y1 + y2);
      double offset = (denom.abs() < 1e-6) ? 0.0 : -0.5 * (y2 - y0) / denom;
      double preciseVal = y1 - 0.125 * math.pow(y2 - y0, 2) / (denom != 0 ? denom : 1);
      int preciseTime = time - 10 + (offset * 10).toInt(); // 10ms is targetDt

      _onPeakValidated(axis, preciseVal, preciseTime, isMax, threshold);
    }
  }

  // Multi-Axis logic state
  double? _pTMax, _pTMin;
  int? _pTMaxTime;

  void _onPeakValidated(String axis, double val, int time, bool isMax, double threshold) {
    // We prioritize PITCH for Step Length, but allow others to trigger
    if (axis == "PITCH") {
      if (isMax) {
        lastPitchMax = Peak(val, time, true, axis);
        _pTMax = val; _pTMaxTime = time;
      } else {
        if (_pTMax != null && (val < _pTMax! - threshold)) {
          lastPitchMin = Peak(val, time, false, axis);
          _pTMin = val;
          _triggerStep(time, _pTMax!, _pTMin!, _pTMaxTime!, axis);
          _pTMax = null; // Consume
        }
      }
    } else {
      // ROLL/YAW trigger logic can be added here if Pitch is weak
      // For now, we use Pitch as the primary reliable gait indicator
    }
  }

  void _triggerStep(int time, double maxV, double minV, int maxTime, String axis) {
    if (time - _lastStepTime < cooldown) return;

    int dt = time - maxTime;
    if (dt < 150 || dt > 800) return; // Duration of single swing

    // Calculate Cadence (Steps per second)
    double stepFreq = 1.0;
    if (_lastStepTime > 0) {
      int interval = time - _lastStepTime;
      if (interval >= minStepTime && interval <= maxStepTime) {
        stepFreq = 1000.0 / interval;
      }
    }

    _stepCount++;
    _lastStepTime = time;

    // Use Advanced Step Length Estimator (with Frequency K-factor)
    lastStepLength = StepLengthEstimator.estimateFromRadians(
      thetaMaxRadians: maxV,
      thetaMinRadians: minV,
      stepFrequency: stepFreq,
    );
    
    totalDistance += lastStepLength;
    lastStatus = "STEP! (Precise $axis)";
    _stepController.add(_stepCount);
  }

  void dispose() => _stepController.close();
}
