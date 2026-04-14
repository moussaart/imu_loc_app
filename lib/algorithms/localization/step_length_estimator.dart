import 'dart:math' as math;

/// A utility class for estimating step length based on pitch amplitude.
/// 
/// This algorithm uses a first-order linear regression model:
/// SL = a * Δθ + b
/// 
/// Where:
/// - SL: Step Length (meters)
/// - Δθ: Pitch Amplitude (degrees) - the difference between Maxima and Minima
/// - a: Scaling constant (multiplier)
/// - b: Baseline offset (offset)
class StepLengthEstimator {
  /// Default calibration constants for an average user.
  static const double defaultA = 0.005; // Scaling factor (meters per degree)
  static const double defaultB = 0.45;  // Baseline step length (meters) at 1.0 Hz

  /// Estimates the length of a step in meters.
  /// 
  /// [thetaMaxDegrees] - The highest pitch angle during the step (in degrees).
  /// [thetaMinDegrees] - The lowest pitch angle during the step (in degrees).
  /// [stepFrequency] - The cadence in Hz (steps per second).
  static double estimate({
    required double thetaMaxDegrees,
    required double thetaMinDegrees,
    double stepFrequency = 1.0,
    double a = defaultA,
    double b = defaultB,
  }) {
    // 1. Calculate the pitch amplitude (Δθ)
    final double deltaTheta = (thetaMaxDegrees - thetaMinDegrees).abs();

    // 2. Frequency correction factor (K)
    // Faster cadence generally means longer steps for the same amplitude.
    // Empirical relation: K = f^(1/4)
    final double k = math.pow(stepFrequency.clamp(0.5, 3.0), 0.25).toDouble();

    // 3. Calculate the step length using the linear regression model with frequency correction
    // Formula: SL = (a * Δθ + b) * K
    final double stepLength = ((a * deltaTheta) + b) * k;

    return stepLength.clamp(0.2, 1.2); // Safety clamp
  }

  /// Estimates the length of a step in meters using radian inputs.
  static double estimateFromRadians({
    required double thetaMaxRadians,
    required double thetaMinRadians,
    double stepFrequency = 1.0,
    double a = defaultA,
    double b = defaultB,
  }) {
    return estimate(
      thetaMaxDegrees: thetaMaxRadians * 180 / math.pi,
      thetaMinDegrees: thetaMinRadians * 180 / math.pi,
      stepFrequency: stepFrequency,
      a: a,
      b: b,
    );
  }
}
