import 'dart:async';
import 'dart:math' as math;
import 'dart:ui';
import 'package:flutter/material.dart';
import 'package:sensors_plus/sensors_plus.dart';
import 'package:fl_chart/fl_chart.dart';
import 'package:vector_math/vector_math_64.dart' hide Colors;

import 'package:imu_loc_app/algorithms/filters/kalman_filter.dart';
import 'package:imu_loc_app/algorithms/filters/madgwick_filter.dart';
import 'package:imu_loc_app/algorithms/filters/fkf_filter.dart';
import 'package:imu_loc_app/algorithms/localization/step_detector.dart';
import 'package:imu_loc_app/services/data_recorder.dart';

enum OrientationMethod { kalman, madgwick, fkf }

class StepCounterPage extends StatefulWidget {
  const StepCounterPage({super.key});

  @override
  State<StepCounterPage> createState() => _StepCounterPageState();
}

class _StepCounterPageState extends State<StepCounterPage> {
  // Sensor and Algorithm logic
  OrientationMethod _selectedMethod = OrientationMethod.kalman;
  final ImuKalmanFilter _kalmanFilter = ImuKalmanFilter();
  final MadgwickFilter _madgwickFilter = MadgwickFilter(beta: 0.1);
  final FkfFilter _fkfFilter = FkfFilter();
  final StepDetector _stepDetector = StepDetector(
    deltaPitch: 0.12,
    deltaRoll: 0.12,
    deltaYaw: 0.15,
    alpha: 0.15,
  );

  StreamSubscription<AccelerometerEvent>? _accelSubscription;
  StreamSubscription<GyroscopeEvent>? _gyroSubscription;

  Vector3 _lastAccel = Vector3.zero();
  Vector3 _lastGyro = Vector3.zero();
  Vector3 _lastMag = Vector3.zero();
  DateTime? _lastGyroTime;
  final Stopwatch _stopwatch = Stopwatch();

  // Recording State
  final DataRecorder _recorder = DataRecorder();
  Timer? _recordUiTimer;

  // UI state
  int _steps = 0;
  double _totalDistance = 0.0;
  double _lastStepLength = 0.0;

  final List<FlSpot> _pitchSpots = [];
  final List<FlSpot> _rollSpots = [];
  final List<FlSpot> _yawSpots = [];
  static const int maxVisibleSpots = 200;

  double _currentDeltaPitch = 7.0;
  double _currentDeltaRoll = 7.0;
  double _currentDeltaYaw = 8.5;
  double _currentSmoothing = 0.15;

  @override
  void initState() {
    super.initState();
    _stopwatch.start();
    _stepDetector.deltaPitch = _currentDeltaPitch * math.pi / 180;
    _stepDetector.deltaRoll = _currentDeltaRoll * math.pi / 180;
    _stepDetector.deltaYaw = _currentDeltaYaw * math.pi / 180;
    _stepDetector.alpha = _currentSmoothing;

    if (_recorder.isRecording) {
      _recordUiTimer = Timer.periodic(const Duration(milliseconds: 500), (
        timer,
      ) {
        if (mounted) setState(() {});
      });
    }

    const dt = Duration(milliseconds: 10);
    _accelSubscription = accelerometerEventStream(samplingPeriod: dt).listen((
      event,
    ) {
      _lastAccel = Vector3(event.x, event.y, event.z);

      // Update step detector with current fused orientation
      final double p = _selectedMethod == OrientationMethod.kalman
          ? _kalmanFilter.pitch
          : (_selectedMethod == OrientationMethod.madgwick
                ? _madgwickFilter.pitch
                : _fkfFilter.pitch);
      final double r = _selectedMethod == OrientationMethod.kalman
          ? _kalmanFilter.roll
          : (_selectedMethod == OrientationMethod.madgwick
                ? _madgwickFilter.roll
                : _fkfFilter.roll);
      final double y = _selectedMethod == OrientationMethod.kalman
          ? _kalmanFilter.yaw
          : (_selectedMethod == OrientationMethod.madgwick
                ? _madgwickFilter.yaw
                : _fkfFilter.yaw);

      _stepDetector.addSensorData(p, r, y, _stopwatch.elapsedMilliseconds);

      if (_recorder.isRecording) {
        _recorder.addEntry(
          accel: _lastAccel,
          gyro: _lastGyro,
          mag: _lastMag,
          pitch: p,
          roll: r,
          yaw: y,
          method: _selectedMethod.name.toUpperCase(),
        );
      }

      setState(() {
        final double time = _stopwatch.elapsedMilliseconds / 1000.0;
        _pitchSpots.add(FlSpot(time, p * 180 / math.pi));
        _rollSpots.add(FlSpot(time, r * 180 / math.pi));
        _yawSpots.add(FlSpot(time, y * 180 / math.pi));

        if (_pitchSpots.length > maxVisibleSpots) {
          _pitchSpots.removeAt(0);
          _rollSpots.removeAt(0);
          _yawSpots.removeAt(0);
        }
        _steps = _stepDetector.stepCount;
        _totalDistance = _stepDetector.totalDistance;
        _lastStepLength = _stepDetector.lastStepLength;
      });
    });

    _gyroSubscription = gyroscopeEventStream(samplingPeriod: dt).listen((
      event,
    ) {
      _lastGyro = Vector3(event.x, event.y, event.z);
      final now = DateTime.now();
      if (_lastGyroTime != null) {
        final double dtVal =
            now.difference(_lastGyroTime!).inMilliseconds / 1000.0;
        final Vector3 currentGyro = Vector3(event.x, event.y, event.z);
        _kalmanFilter.update(_lastAccel, currentGyro, dtVal);
        _madgwickFilter.updateAHRS(_lastAccel, currentGyro, _lastMag, dtVal);
        _fkfFilter.update(_lastAccel, currentGyro, _lastMag, dtVal);
      }
      _lastGyroTime = now;
    });

    // Magnetometer for Step Counter
    magnetometerEventStream(samplingPeriod: dt).listen((event) {
      _lastMag = Vector3(event.x, event.y, event.z);
    });
  }

  @override
  void dispose() {
    _accelSubscription?.cancel();
    _gyroSubscription?.cancel();
    _stepDetector.dispose();
    _recordUiTimer?.cancel();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      backgroundColor: Colors.black,
      extendBodyBehindAppBar: true,
      appBar: AppBar(
        title: const Text(
          'STEP COUNTER',
          style: TextStyle(letterSpacing: 2, fontWeight: FontWeight.w900),
        ),
        centerTitle: true,
        backgroundColor: Colors.transparent,
        elevation: 0,
        actions: [
          // Recording Button
          IconButton(
            onPressed: () async {
              try {
                if (_recorder.isRecording) {
                  final ready = await _recorder.stopRecording();
                  _recordUiTimer?.cancel();
                  if (ready && mounted) {
                    _showSaveDialog(context);
                  }
                } else {
                  await _recorder.startRecording();
                  _recordUiTimer = Timer.periodic(const Duration(seconds: 1), (
                    timer,
                  ) {
                    if (mounted) setState(() {});
                  });
                }
              } catch (e) {
                if (mounted) {
                  ScaffoldMessenger.of(context).showSnackBar(
                    SnackBar(
                      content: Text('Storage Error: $e'),
                      backgroundColor: Colors.redAccent,
                    ),
                  );
                }
              }
              if (mounted) setState(() {});
            },
            icon: Icon(
              _recorder.isRecording
                  ? Icons.stop_circle
                  : Icons.fiber_manual_record,
              color: _recorder.isRecording ? Colors.redAccent : Colors.white70,
              size: 28,
            ),
            tooltip: _recorder.isRecording
                ? 'Stop Recording'
                : 'Start Recording',
          ),
          if (_recorder.isRecording)
            Padding(
              padding: const EdgeInsets.symmetric(horizontal: 8),
              child: Center(
                child: Text(
                  '${_recorder.elapsedTime.inMinutes}:${(_recorder.elapsedTime.inSeconds % 60).toString().padLeft(2, '0')}',
                  style: const TextStyle(
                    color: Colors.redAccent,
                    fontSize: 12,
                    fontWeight: FontWeight.bold,
                    fontFamily: 'monospace',
                  ),
                ),
              ),
            ),
          const SizedBox(width: 8),
          Padding(
            padding: const EdgeInsets.only(right: 16.0),
            child: DropdownButtonHideUnderline(
              child: DropdownButton<OrientationMethod>(
                value: _selectedMethod,
                dropdownColor: Colors.indigo.shade900,
                icon: const Icon(Icons.tune, color: Colors.white70, size: 20),
                style: const TextStyle(
                  color: Colors.white,
                  fontSize: 12,
                  fontWeight: FontWeight.bold,
                ),
                onChanged: (OrientationMethod? newValue) {
                  if (newValue != null) {
                    setState(() {
                      _selectedMethod = newValue;
                    });
                  }
                },
                items: OrientationMethod.values.map((OrientationMethod method) {
                  return DropdownMenuItem<OrientationMethod>(
                    value: method,
                    child: Text(method.name.toUpperCase()),
                  );
                }).toList(),
              ),
            ),
          ),
        ],
      ),
      body: Container(
        decoration: BoxDecoration(
          gradient: LinearGradient(
            begin: Alignment.topLeft,
            end: Alignment.bottomRight,
            colors: [
              Colors.indigo.shade900,
              Colors.black,
              Colors.blueGrey.shade900,
            ],
          ),
        ),
        child: SafeArea(
          child: Column(
            children: [
              _buildStepHeader(),
              Expanded(
                child: Padding(
                  padding: const EdgeInsets.symmetric(horizontal: 16),
                  child: ListView(
                    physics: const BouncingScrollPhysics(),
                    children: [
                      _buildGlassCard(
                        title: '1. DEVICE PITCH (FORWARD SWING)',
                        subtitle: 'PRIMARY GESTURE SOURCE',
                        unit: '°',
                        value: _pitchSpots.isNotEmpty ? _pitchSpots.last.y : 0,
                        spots: _pitchSpots,
                        minY: -90,
                        maxY: 90,
                        color: Colors.cyanAccent,
                        maxPeak: _stepDetector.lastPitchMax,
                        minPeak: _stepDetector.lastPitchMin,
                        valMultiplier: 180 / math.pi,
                        height: 180,
                      ),
                      const SizedBox(height: 16),
                      _buildGlassCard(
                        title: '2. DEVICE ROLL (LATERAL SWING)',
                        subtitle: 'SIDE-TO-SIDE BALANCE',
                        unit: '°',
                        value: _rollSpots.isNotEmpty ? _rollSpots.last.y : 0,
                        spots: _rollSpots,
                        minY: -90,
                        maxY: 90,
                        color: Colors.orangeAccent,
                        maxPeak: _stepDetector.lastRollMax,
                        minPeak: _stepDetector.lastRollMin,
                        valMultiplier: 180 / math.pi,
                        height: 180,
                      ),
                      const SizedBox(height: 16),
                      _buildGlassCard(
                        title: '3. DEVICE YAW (ROTATIONAL SWING)',
                        subtitle: 'TORSO / LIMB ROTATION',
                        unit: '°',
                        value: _yawSpots.isNotEmpty ? _yawSpots.last.y : 0,
                        spots: _yawSpots,
                        minY: -180,
                        maxY: 180,
                        color: Colors.purpleAccent,
                        maxPeak: _stepDetector.lastYawMax,
                        minPeak: _stepDetector.lastYawMin,
                        valMultiplier: 180 / math.pi,
                        height: 180,
                      ),
                      const SizedBox(height: 16),
                    ],
                  ),
                ),
              ),
              _buildControlPanel(),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildStepHeader() {
    return Container(
      padding: const EdgeInsets.symmetric(vertical: 24),
      child: Column(
        children: [
          Container(
            padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 6),
            decoration: BoxDecoration(
              color: _stepDetector.lastStatus.contains('STEP')
                  ? Colors.green.withAlpha(40)
                  : Colors.white10,
              borderRadius: BorderRadius.circular(20),
              border: Border.all(
                color: _stepDetector.lastStatus.contains('STEP')
                    ? Colors.greenAccent
                    : Colors.white24,
              ),
            ),
            child: Text(
              _stepDetector.lastStatus.toUpperCase(),
              style: TextStyle(
                color: _stepDetector.lastStatus.contains('STEP')
                    ? Colors.greenAccent
                    : Colors.white70,
                fontSize: 10,
                fontWeight: FontWeight.bold,
                letterSpacing: 1,
              ),
            ),
          ),
          const SizedBox(height: 10),
          Stack(
            alignment: Alignment.center,
            children: [
              Text(
                '$_steps',
                style: TextStyle(
                  fontSize: 100,
                  height: 1,
                  fontWeight: FontWeight.w100,
                  fontFamily: 'monospace',
                  color: Colors.white,
                  shadows: [
                    Shadow(
                      color: Colors.blueAccent.withAlpha(100),
                      blurRadius: 40,
                    ),
                  ],
                ),
              ),
              if (_stepDetector.lastStatus.contains('STEP'))
                const Positioned(
                  right: -30,
                  top: 0,
                  child: Icon(
                    Icons.flash_on,
                    color: Colors.yellowAccent,
                    size: 40,
                  ),
                ),
            ],
          ),
          const SizedBox(height: 10),
          Row(
            mainAxisAlignment: MainAxisAlignment.center,
            children: [
              _buildMetricSubHeader(
                'DISTANCE',
                '${_totalDistance.toStringAsFixed(2)} m',
                Icons.directions_walk,
              ),
              const SizedBox(width: 40),
              _buildMetricSubHeader(
                'LAST STEP',
                '${_lastStepLength.toStringAsFixed(2)} m',
                Icons.straighten,
              ),
            ],
          ),
          const SizedBox(height: 16),
          const Text(
            'STEPS TODAY',
            style: TextStyle(
              color: Colors.white54,
              fontSize: 12,
              letterSpacing: 4,
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildMetricSubHeader(String label, String value, IconData icon) {
    return Column(
      children: [
        Row(
          children: [
            Icon(icon, color: Colors.white38, size: 12),
            const SizedBox(width: 4),
            Text(
              label,
              style: const TextStyle(
                color: Colors.white38,
                fontSize: 10,
                letterSpacing: 1,
              ),
            ),
          ],
        ),
        Text(
          value,
          style: const TextStyle(
            color: Colors.white,
            fontSize: 18,
            fontWeight: FontWeight.bold,
            fontFamily: 'monospace',
          ),
        ),
      ],
    );
  }

  Widget _buildGlassCard({
    required String title,
    required String subtitle,
    required String unit,
    required double value,
    required List<FlSpot> spots,
    required double minY,
    required double maxY,
    required Color color,
    Peak? maxPeak,
    Peak? minPeak,
    required double valMultiplier,
    double height = 200,
  }) {
    List<FlSpot> maxMarkers = [];
    double minX = spots.isNotEmpty ? spots.first.x : 0;
    double maxX = spots.isNotEmpty ? math.max(minX + 0.5, spots.last.x) : 1.0;

    if (maxPeak != null) {
      double peakTime = maxPeak.time / 1000.0;
      if (peakTime >= minX && peakTime <= maxX) {
        maxMarkers.add(FlSpot(peakTime, maxPeak.value * valMultiplier));
      }
    }

    List<FlSpot> minMarkers = [];
    if (minPeak != null) {
      double peakTime = minPeak.time / 1000.0;
      if (peakTime >= minX && peakTime <= maxX) {
        minMarkers.add(FlSpot(peakTime, minPeak.value * valMultiplier));
      }
    }

    return ClipRRect(
      borderRadius: BorderRadius.circular(24),
      child: BackdropFilter(
        filter: ImageFilter.blur(sigmaX: 15, sigmaY: 15),
        child: Container(
          height: height,
          padding: const EdgeInsets.all(20),
          decoration: BoxDecoration(
            color: Colors.white.withAlpha(10),
            borderRadius: BorderRadius.circular(24),
            border: Border.all(color: Colors.white.withAlpha(20)),
          ),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.stretch,
            children: [
              Row(
                mainAxisAlignment: MainAxisAlignment.spaceBetween,
                children: [
                  Column(
                    crossAxisAlignment: CrossAxisAlignment.start,
                    children: [
                      Text(
                        title,
                        style: TextStyle(
                          color: color,
                          fontSize: 10,
                          fontWeight: FontWeight.w900,
                        ),
                      ),
                      Text(
                        subtitle,
                        style: const TextStyle(
                          color: Colors.white38,
                          fontSize: 8,
                        ),
                      ),
                    ],
                  ),
                  Text(
                    '${value.toStringAsFixed(1)}$unit',
                    style: const TextStyle(
                      color: Colors.white,
                      fontSize: 14,
                      fontWeight: FontWeight.bold,
                    ),
                  ),
                ],
              ),
              const SizedBox(height: 20),
              Expanded(
                child: LineChart(
                  LineChartData(
                    minX: minX,
                    maxX: maxX,
                    minY: minY,
                    maxY: maxY,
                    gridData: FlGridData(
                      show: true,
                      horizontalInterval: (maxY - minY) / 4,
                      drawVerticalLine: false,
                      getDrawingHorizontalLine: (v) =>
                          FlLine(color: Colors.white10, strokeWidth: 1),
                    ),
                    titlesData: const FlTitlesData(show: false),
                    borderData: FlBorderData(show: false),
                    lineBarsData: [
                      LineChartBarData(
                        spots: spots,
                        isCurved: true,
                        color: color,
                        barWidth: 2,
                        dotData: const FlDotData(show: false),
                        belowBarData: BarAreaData(
                          show: true,
                          color: color.withAlpha(20),
                        ),
                      ),
                      // Max Marker
                      LineChartBarData(
                        spots: maxMarkers,
                        color: Colors.greenAccent,
                        barWidth: 0,
                        dotData: const FlDotData(show: true),
                      ),
                      // Min Marker
                      LineChartBarData(
                        spots: minMarkers,
                        color: Colors.redAccent,
                        barWidth: 0,
                        dotData: const FlDotData(show: true),
                      ),
                    ],
                  ),
                  duration: const Duration(milliseconds: 0),
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildControlPanel() {
    return Container(
      padding: const EdgeInsets.all(20),
      margin: const EdgeInsets.all(16),
      decoration: BoxDecoration(
        color: Colors.white.withAlpha(15),
        borderRadius: BorderRadius.circular(24),
      ),
      child: Column(
        children: [
          Row(
            children: [
              Expanded(
                child: _buildSlider(
                  'PITCH Δ',
                  _currentDeltaPitch,
                  2.0,
                  30.0,
                  (v) {
                    setState(() {
                      _currentDeltaPitch = v;
                      _stepDetector.deltaPitch = v * math.pi / 180;
                    });
                  },
                  '°',
                  Colors.cyanAccent,
                ),
              ),
              const SizedBox(width: 15),
              Expanded(
                child: _buildSlider(
                  'ROLL Δ',
                  _currentDeltaRoll,
                  2.0,
                  30.0,
                  (v) {
                    setState(() {
                      _currentDeltaRoll = v;
                      _stepDetector.deltaRoll = v * math.pi / 180;
                    });
                  },
                  '°',
                  Colors.orangeAccent,
                ),
              ),
              const SizedBox(width: 15),
              Expanded(
                child: _buildSlider(
                  'YAW Δ',
                  _currentDeltaYaw,
                  2.0,
                  30.0,
                  (v) {
                    setState(() {
                      _currentDeltaYaw = v;
                      _stepDetector.deltaYaw = v * math.pi / 180;
                    });
                  },
                  '°',
                  Colors.purpleAccent,
                ),
              ),
            ],
          ),
          const SizedBox(height: 16),
          Row(
            children: [
              Expanded(
                child: ElevatedButton.icon(
                  onPressed: () {
                    setState(() {
                      _stepDetector.reset();
                      _steps = 0;
                    });
                  },
                  label: const Text('CALIBRATE'),
                  style: ElevatedButton.styleFrom(
                    backgroundColor: Colors.blueAccent.withAlpha(100),
                    foregroundColor: Colors.white,
                    shape: RoundedRectangleBorder(
                      borderRadius: BorderRadius.circular(12),
                    ),
                  ),
                ),
              ),
              const SizedBox(width: 12),
              Expanded(
                child: ElevatedButton.icon(
                  onPressed: () {
                    _madgwickFilter.reset();
                  },
                  icon: const Icon(Icons.restart_alt),
                  label: const Text('RESET MADG'),
                  style: ElevatedButton.styleFrom(
                    backgroundColor: Colors.orangeAccent.withAlpha(60),
                    foregroundColor: Colors.white,
                    shape: RoundedRectangleBorder(
                      borderRadius: BorderRadius.circular(12),
                    ),
                  ),
                ),
              ),
            ],
          ),
        ],
      ),
    );
  }

  Widget _buildSlider(
    String label,
    double value,
    double min,
    double max,
    Function(double) onChanged,
    String unit,
    Color color,
  ) {
    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        Row(
          mainAxisAlignment: MainAxisAlignment.spaceBetween,
          children: [
            Text(
              label,
              style: const TextStyle(
                color: Colors.white54,
                fontSize: 10,
                fontWeight: FontWeight.bold,
              ),
            ),
            Text(
              '${value.toStringAsFixed(1)}$unit',
              style: TextStyle(
                color: color,
                fontSize: 10,
                fontWeight: FontWeight.bold,
              ),
            ),
          ],
        ),
        SliderTheme(
          data: SliderThemeData(
            trackHeight: 2,
            activeTrackColor: color,
            inactiveTrackColor: Colors.white10,
            thumbColor: Colors.white,
            thumbShape: const RoundSliderThumbShape(enabledThumbRadius: 6),
            overlayShape: const RoundSliderOverlayShape(overlayRadius: 10),
          ),
          child: Slider(
            value: value,
            min: min,
            max: max,
            onChanged: (v) => onChanged(v),
          ),
        ),
      ],
    );
  }

  void _showSaveDialog(BuildContext context) {
    final TextEditingController nameController = TextEditingController(
      text: 'imu_data_${DateTime.now().millisecondsSinceEpoch}',
    );

    showDialog(
      context: context,
      barrierDismissible: false,
      builder: (context) => AlertDialog(
        backgroundColor: Colors.grey[900],
        title: const Text(
          'Save Recording',
          style: TextStyle(color: Colors.white),
        ),
        content: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            const Text(
              'Enter a name for your CSV file:',
              style: TextStyle(color: Colors.white70, fontSize: 13),
            ),
            const SizedBox(height: 16),
            TextField(
              controller: nameController,
              autofocus: true,
              style: const TextStyle(color: Colors.white),
              decoration: InputDecoration(
                filled: true,
                fillColor: Colors.black26,
                hintText: 'filename',
                hintStyle: const TextStyle(color: Colors.white30),
                suffixText: '.csv',
                suffixStyle: const TextStyle(color: Colors.white30),
                border: OutlineInputBorder(
                  borderRadius: BorderRadius.circular(8),
                ),
              ),
            ),
          ],
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(context),
            child: const Text('Later', style: TextStyle(color: Colors.white30)),
          ),
          ElevatedButton.icon(
            onPressed: () async {
              final messenger = ScaffoldMessenger.of(context);
              Navigator.pop(context);
              final success = await _recorder.shareLastRecording();
              if (!success) {
                messenger.showSnackBar(
                  const SnackBar(
                    content: Text('Failed to share recording.'),
                    backgroundColor: Colors.redAccent,
                  ),
                );
              }
            },
            icon: const Icon(Icons.share, size: 18),
            label: const Text('Share / Export'),
            style: ElevatedButton.styleFrom(
              backgroundColor: Colors.blueGrey[700],
              foregroundColor: Colors.white,
            ),
          ),
          ElevatedButton.icon(
            onPressed: () async {
              final name = nameController.text.trim();
              // Capture messenger and context reference safely
              final messenger = ScaffoldMessenger.of(context);
              Navigator.pop(context);
              final path = await _recorder.exportLastRecording(
                customName: name,
              );
              if (path != null) {
                messenger.showSnackBar(
                  SnackBar(
                    content: Text('Saved to: $path'),
                    backgroundColor: Colors.green[800],
                  ),
                );
              } else {
                messenger.showSnackBar(
                  const SnackBar(
                    content: Text(
                      'Folder selection skipped. File remains in temporary storage.',
                    ),
                    backgroundColor: Colors.blueGrey,
                  ),
                );
              }
            },
            icon: const Icon(Icons.folder, size: 18),
            label: const Text('Save to Folder'),
            style: ElevatedButton.styleFrom(
              backgroundColor: Colors.blueAccent,
              foregroundColor: Colors.white,
            ),
          ),
        ],
      ),
    );
  }
}
