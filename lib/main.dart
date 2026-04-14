import 'dart:async';
import 'dart:math' as math;
import 'package:flutter/material.dart';
import 'package:sensors_plus/sensors_plus.dart';
import 'package:fl_chart/fl_chart.dart';
import 'package:vector_math/vector_math_64.dart' hide Colors;

import 'package:imu_loc_app/algorithms/filters/kalman_filter.dart';
import 'package:imu_loc_app/algorithms/filters/madgwick_filter.dart';
import 'package:imu_loc_app/algorithms/filters/fkf_filter.dart';
import 'package:imu_loc_app/widgets/cube_painter.dart';
import 'package:imu_loc_app/pages/localization_page.dart';
import 'package:imu_loc_app/pages/step_counter_page.dart';
import 'package:imu_loc_app/services/data_recorder.dart';

void main() {
  runApp(const MyApp());
}

class MyApp extends StatelessWidget {
  const MyApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'IMU Sensor Data',
      theme: ThemeData(
        colorScheme: ColorScheme.fromSeed(
          seedColor: Colors.blue,
          brightness: Brightness.dark,
        ),
        useMaterial3: true,
      ),
      home: const SensorDataPage(),
    );
  }
}

class SensorDataPage extends StatefulWidget {
  const SensorDataPage({super.key});

  @override
  State<SensorDataPage> createState() => _SensorDataPageState();
}

enum OrientationMethod { kalman, madgwick, fkf }

class _SensorDataPageState extends State<SensorDataPage> {
  final List<FlSpot> _accelX = [];
  final List<FlSpot> _accelY = [];
  final List<FlSpot> _accelZ = [];

  final List<FlSpot> _gyroX = [];
  final List<FlSpot> _gyroY = [];
  final List<FlSpot> _gyroZ = [];

  final List<FlSpot> _anglePitch = [];
  final List<FlSpot> _angleRoll = [];
  final List<FlSpot> _angleYaw = [];

  final Stopwatch _stopwatch = Stopwatch();
  static const double windowSize = 5.0; // Show 5 seconds of data

  StreamSubscription<AccelerometerEvent>? _accelSubscription;
  StreamSubscription<GyroscopeEvent>? _gyroSubscription;
  StreamSubscription<MagnetometerEvent>? _magSubscription;

  // Live stats for display
  double _currAccelX = 0, _currAccelY = 0, _currAccelZ = 0;
  double _currGyroX = 0, _currGyroY = 0, _currGyroZ = 0;

  // IMU tracking and orientation filters
  OrientationMethod _selectedMethod = OrientationMethod.kalman;
  final ImuKalmanFilter _kalmanFilter = ImuKalmanFilter();
  final MadgwickFilter _madgwickFilter = MadgwickFilter();
  final FkfFilter _fkfFilter = FkfFilter();

  Vector3 _lastAccel = Vector3.zero();
  Vector3 _lastMagRaw = Vector3.zero();
  DateTime? _lastGyroTime;

  // Compass heading for display
  double _compassHeading = 0.0;
  bool _hasMagData = false;

  // 3D View Orbit Controls
  double _azimuth = 0.8;
  double _elevation = 0.4;
  bool _isOrbiting = false;

  // Recording State
  final DataRecorder _recorder = DataRecorder();
  Timer? _recordUiTimer;

  @override
  void initState() {
    super.initState();
    const dt = Duration(milliseconds: 10);
    _stopwatch.start();

    _accelSubscription = accelerometerEventStream(samplingPeriod: dt).listen((
      AccelerometerEvent event,
    ) {
      _lastAccel = Vector3(event.x, event.y, event.z);
      final double time = _stopwatch.elapsedMilliseconds / 1000.0;

      if (_recorder.isRecording) {
        final currentGyro = Vector3(_currGyroX, _currGyroY, _currGyroZ);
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

        _recorder.addEntry(
          accel: _lastAccel,
          gyro: currentGyro,
          mag: _lastMagRaw,
          pitch: p,
          roll: r,
          yaw: y,
          method: _selectedMethod.name.toUpperCase(),
        );
      }

      setState(() {
        _currAccelX = event.x;
        _currAccelY = event.y;
        _currAccelZ = event.z;
        _accelX.add(FlSpot(time, event.x));
        _accelY.add(FlSpot(time, event.y));
        _accelZ.add(FlSpot(time, event.z));

        if (_accelX.length > 500) {
          _accelX.removeAt(0);
          _accelY.removeAt(0);
          _accelZ.removeAt(0);
        }
      });
    });

    _gyroSubscription = gyroscopeEventStream(samplingPeriod: dt).listen((
      GyroscopeEvent event,
    ) {
      final now = DateTime.now();
      final double time = _stopwatch.elapsedMilliseconds / 1000.0;

      if (_lastGyroTime != null) {
        final double dtVal =
            now.difference(_lastGyroTime!).inMilliseconds / 1000.0;
        final Vector3 currentGyro = Vector3(event.x, event.y, event.z);

        // Update all filters to keep them synced for comparison
        _kalmanFilter.update(_lastAccel, currentGyro, dtVal);
        _madgwickFilter.updateAHRS(_lastAccel, currentGyro, _lastMagRaw, dtVal);
        _fkfFilter.update(_lastAccel, currentGyro, _lastMagRaw, dtVal);
      }
      _lastGyroTime = now;

      setState(() {
        _currGyroX = event.x;
        _currGyroY = event.y;
        _currGyroZ = event.z;
        _gyroX.add(FlSpot(time, event.x));
        _gyroY.add(FlSpot(time, event.y));
        _gyroZ.add(FlSpot(time, event.z));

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

        _anglePitch.add(FlSpot(time, p * 180 / math.pi));
        _angleRoll.add(FlSpot(time, r * 180 / math.pi));
        _angleYaw.add(FlSpot(time, y * 180 / math.pi));

        if (_gyroX.length > 500) {
          _gyroX.removeAt(0);
          _gyroY.removeAt(0);
          _gyroZ.removeAt(0);
          _anglePitch.removeAt(0);
          _angleRoll.removeAt(0);
          _angleYaw.removeAt(0);
        }
      });
    });

    // Subscribe to magnetometer for North reference
    _magSubscription = magnetometerEventStream(samplingPeriod: dt).listen((
      MagnetometerEvent event,
    ) {
      _lastMagRaw = Vector3(event.x, event.y, event.z);
      _kalmanFilter.updateMag(_lastMagRaw);
      // Madgwick AHRS updates in the gyro loop with latest mag

      // Compute simple heading for display (degrees)
      final heading = math.atan2(-event.y, event.x) * 180 / math.pi;
      setState(() {
        _compassHeading = heading < 0 ? heading + 360 : heading;
        _hasMagData = true;
      });
    });
  }

  @override
  void dispose() {
    _accelSubscription?.cancel();
    _gyroSubscription?.cancel();
    _magSubscription?.cancel();
    _recordUiTimer?.cancel();
    super.dispose();
  }

  String _getCardinalDirection(double heading) {
    if (heading >= 337.5 || heading < 22.5) return 'N';
    if (heading < 67.5) return 'NE';
    if (heading < 112.5) return 'E';
    if (heading < 157.5) return 'SE';
    if (heading < 202.5) return 'S';
    if (heading < 247.5) return 'SW';
    if (heading < 292.5) return 'W';
    return 'NW';
  }

  Widget _buildOrientationDisplay() {
    final double pitch = _selectedMethod == OrientationMethod.kalman
        ? _kalmanFilter.pitch
        : (_selectedMethod == OrientationMethod.madgwick
              ? _madgwickFilter.pitch
              : _fkfFilter.pitch);
    final double roll = _selectedMethod == OrientationMethod.kalman
        ? _kalmanFilter.roll
        : (_selectedMethod == OrientationMethod.madgwick
              ? _madgwickFilter.roll
              : _fkfFilter.roll);
    final double yaw = _selectedMethod == OrientationMethod.kalman
        ? _kalmanFilter.yaw
        : (_selectedMethod == OrientationMethod.madgwick
              ? _madgwickFilter.yaw
              : _fkfFilter.yaw);

    final yawDeg = (yaw * 180 / math.pi);
    final headingFromNorth = yawDeg < 0 ? yawDeg + 360 : yawDeg;

    return Container(
      height: 500, // Slightly more height for the 3D room axes
      padding: const EdgeInsets.all(16),
      margin: const EdgeInsets.all(16),
      decoration: BoxDecoration(
        color: Colors.grey.shade900,
        borderRadius: BorderRadius.circular(16),
        border: Border.all(color: Colors.blueAccent.withAlpha(30)),
        boxShadow: [
          BoxShadow(
            color: Colors.black.withAlpha(50),
            blurRadius: 10,
            offset: const Offset(0, 4),
          ),
        ],
      ),
      child: Column(
        children: [
          Row(
            mainAxisAlignment: MainAxisAlignment.spaceBetween,
            children: [
              const Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  Text(
                    '3D Orientation',
                    style: TextStyle(
                      fontSize: 18,
                      fontWeight: FontWeight.bold,
                      color: Colors.white,
                    ),
                  ),
                  Text(
                    'Comparison: Phone vs Room Frame',
                    style: TextStyle(fontSize: 10, color: Colors.white38),
                  ),
                ],
              ),
              // Status indicator for magnetometer
              Container(
                padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
                decoration: BoxDecoration(
                  color: _hasMagData
                      ? Colors.greenAccent.withAlpha(30)
                      : Colors.orange.withAlpha(30),
                  borderRadius: BorderRadius.circular(12),
                  border: Border.all(
                    color: _hasMagData ? Colors.greenAccent : Colors.orange,
                  ),
                ),
                child: Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Icon(
                      _hasMagData ? Icons.explore : Icons.explore_off,
                      size: 14,
                      color: _hasMagData ? Colors.greenAccent : Colors.orange,
                    ),
                    const SizedBox(width: 4),
                    Text(
                      _hasMagData ? 'MAG' : 'NO MAG',
                      style: TextStyle(
                        fontSize: 10,
                        fontWeight: FontWeight.bold,
                        color: _hasMagData ? Colors.greenAccent : Colors.orange,
                      ),
                    ),
                  ],
                ),
              ),
            ],
          ),
          const SizedBox(height: 12),
          Expanded(
            child: Stack(
              children: [
                GestureDetector(
                  onPanStart: (_) => setState(() => _isOrbiting = true),
                  onPanEnd: (_) => setState(() => _isOrbiting = false),
                  onPanUpdate: (details) {
                    setState(() {
                      _azimuth -= details.delta.dx * 0.01;
                      _elevation = (_elevation + details.delta.dy * 0.01).clamp(
                        -math.pi / 2.1,
                        math.pi / 2.1,
                      );
                    });
                  },
                  child: ClipRRect(
                    borderRadius: BorderRadius.circular(12),
                    child: Container(
                      color: Colors.black.withAlpha(40),
                      child: RepaintBoundary(
                        // MITIGATION: Isolate IMU repaints from gesture tracker
                        child: CustomPaint(
                          size: const Size(double.infinity, double.infinity),
                          painter: CubePainter(
                            pitch: pitch,
                            roll: roll,
                            yaw: yaw,
                            azimuth: _azimuth,
                            elevation: _elevation,
                          ),
                        ),
                      ),
                    ),
                  ),
                ),
                // Hint Overlay
                if (!_isOrbiting)
                  Positioned(
                    bottom: 8,
                    left: 0,
                    right: 0,
                    child: Center(
                      child: Container(
                        padding: const EdgeInsets.symmetric(
                          horizontal: 12,
                          vertical: 4,
                        ),
                        decoration: BoxDecoration(
                          color: Colors.black.withAlpha(100),
                          borderRadius: BorderRadius.circular(20),
                        ),
                        child: const Text(
                          'Drag to Orbit (X/Z)',
                          style: TextStyle(color: Colors.white54, fontSize: 10),
                        ),
                      ),
                    ),
                  ),
                // Reset View Button
                Positioned(
                  top: 8,
                  right: 8,
                  child: IconButton(
                    onPressed: () => setState(() {
                      _azimuth = 0.8;
                      _elevation = 0.4;
                    }),
                    icon: const Icon(
                      Icons.undo,
                      color: Colors.white24,
                      size: 20,
                    ),
                    tooltip: 'Reset View',
                  ),
                ),
              ],
            ),
          ),
          const SizedBox(height: 12),
          // Heading data row (Glassmorphism style)
          if (_hasMagData)
            Container(
              height: 48,
              margin: const EdgeInsets.only(bottom: 12),
              decoration: BoxDecoration(
                gradient: LinearGradient(
                  colors: [
                    Colors.blueAccent.withAlpha(20),
                    Colors.cyanAccent.withAlpha(10),
                  ],
                ),
                borderRadius: BorderRadius.circular(12),
                border: Border.all(color: Colors.cyanAccent.withAlpha(40)),
                boxShadow: [
                  BoxShadow(
                    color: Colors.cyanAccent.withAlpha(10),
                    blurRadius: 8,
                    spreadRadius: -2,
                  ),
                ],
              ),
              child: Row(
                mainAxisAlignment: MainAxisAlignment.center,
                children: [
                  Transform.rotate(
                    angle: -yaw,
                    child: ShaderMask(
                      shaderCallback: (Rect bounds) => const LinearGradient(
                        colors: [Colors.redAccent, Colors.orangeAccent],
                      ).createShader(bounds),
                      child: const Icon(
                        Icons.navigation,
                        color: Colors.white,
                        size: 22,
                      ),
                    ),
                  ),
                  const SizedBox(width: 16),
                  Text(
                    '${headingFromNorth.toStringAsFixed(1)}° ${_getCardinalDirection(headingFromNorth)}',
                    style: const TextStyle(
                      color: Colors.white,
                      fontSize: 18,
                      fontWeight: FontWeight.w900,
                      letterSpacing: 1.2,
                    ),
                  ),
                  const SizedBox(width: 12),
                  const VerticalDivider(
                    width: 1,
                    indent: 12,
                    endIndent: 12,
                    color: Colors.white24,
                  ),
                  const SizedBox(width: 12),
                  const Text(
                    'HEADING',
                    style: TextStyle(
                      color: Colors.cyanAccent,
                      fontSize: 10,
                      fontWeight: FontWeight.bold,
                      letterSpacing: 1.5,
                    ),
                  ),
                ],
              ),
            ),
          Row(
            mainAxisAlignment: MainAxisAlignment.spaceAround,
            children: [
              _AngleLabel(
                label: 'Pitch (X)',
                value: pitch,
                color: Colors.redAccent,
              ),
              _AngleLabel(
                label: 'Roll (Y)',
                value: roll,
                color: Colors.greenAccent,
              ),
              _AngleLabel(
                label: 'Yaw (Z)',
                value: yaw,
                color: Colors.blueAccent,
              ),
            ],
          ),
        ],
      ),
    );
  }

  Widget _buildChart(
    String title,
    List<FlSpot> x,
    List<FlSpot> y,
    List<FlSpot> z,
    double curX,
    double curY,
    double curZ,
    double minX,
    double maxX,
    double maxY,
  ) {
    return Container(
      height: 280,
      padding: const EdgeInsets.all(16),
      margin: const EdgeInsets.symmetric(vertical: 8, horizontal: 16),
      decoration: BoxDecoration(
        color: Colors.grey.shade900,
        borderRadius: BorderRadius.circular(16),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.stretch,
        children: [
          Row(
            mainAxisAlignment: MainAxisAlignment.spaceBetween,
            children: [
              Text(
                title,
                style: const TextStyle(
                  fontSize: 14,
                  fontWeight: FontWeight.bold,
                  color: Colors.white,
                ),
              ),
            ],
          ),
          const SizedBox(height: 16),
          Expanded(
            child: LineChart(
              LineChartData(
                minX: minX,
                maxX: maxX,
                minY: -maxY,
                maxY: maxY,
                titlesData: const FlTitlesData(
                  leftTitles: AxisTitles(
                    sideTitles: SideTitles(showTitles: true, reservedSize: 40),
                  ),
                  rightTitles: AxisTitles(
                    sideTitles: SideTitles(showTitles: false),
                  ),
                  topTitles: AxisTitles(
                    sideTitles: SideTitles(showTitles: false),
                  ),
                  bottomTitles: AxisTitles(
                    sideTitles: SideTitles(showTitles: false),
                  ),
                ),
                gridData: const FlGridData(show: true, drawVerticalLine: false),
                borderData: FlBorderData(show: false),
                lineBarsData: [
                  LineChartBarData(
                    spots: x,
                    isCurved: true,
                    color: Colors.red,
                    dotData: const FlDotData(show: false),
                    barWidth: 2,
                  ),
                  LineChartBarData(
                    spots: y,
                    isCurved: true,
                    color: Colors.green,
                    dotData: const FlDotData(show: false),
                    barWidth: 2,
                  ),
                  LineChartBarData(
                    spots: z,
                    isCurved: true,
                    color: Colors.blue,
                    dotData: const FlDotData(show: false),
                    barWidth: 2,
                  ),
                ],
              ),
            ),
          ),
          const SizedBox(height: 12),
        ],
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final double currentTime = _stopwatch.elapsedMilliseconds / 1000.0;
    final double minX = math.max(0, currentTime - windowSize);
    final double maxX = math.max(windowSize, currentTime);

    return Scaffold(
      appBar: AppBar(
        title: const Text('IMU Sensor Data'),
        backgroundColor: Theme.of(context).colorScheme.inversePrimary,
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
                dropdownColor: Colors.black87,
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
      body: ListView(
        children: [
          _buildOrientationDisplay(),
          Padding(
            padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 8),
            child: Row(
              children: [
                Expanded(
                  child: ElevatedButton.icon(
                    onPressed: () {
                      Navigator.push(
                        context,
                        MaterialPageRoute(
                          builder: (context) => const LocalizationPage(),
                        ),
                      );
                    },
                    icon: const Icon(Icons.map_outlined),
                    label: const Text('3D MAP'),
                    style: ElevatedButton.styleFrom(
                      backgroundColor: Colors.blueAccent.withOpacity(0.8),
                      foregroundColor: Colors.white,
                      padding: const EdgeInsets.symmetric(vertical: 16),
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
                      Navigator.push(
                        context,
                        MaterialPageRoute(
                          builder: (context) => const StepCounterPage(),
                        ),
                      );
                    },
                    icon: const Icon(Icons.directions_walk),
                    label: const Text('STEP COUNTER'),
                    style: ElevatedButton.styleFrom(
                      backgroundColor: Colors.orangeAccent.withOpacity(0.8),
                      foregroundColor: Colors.white,
                      padding: const EdgeInsets.symmetric(vertical: 16),
                      shape: RoundedRectangleBorder(
                        borderRadius: BorderRadius.circular(12),
                      ),
                    ),
                  ),
                ),
              ],
            ),
          ),
          _buildChart(
            'Orientation Angles (°)',
            _anglePitch,
            _angleRoll,
            _angleYaw,
            0.0,
            0.0,
            0.0,
            minX,
            maxX,
            180.0,
          ),
          _buildChart(
            'Accelerometer (m/s²)',
            _accelX,
            _accelY,
            _accelZ,
            _currAccelX,
            _currAccelY,
            _currAccelZ,
            minX,
            maxX,
            20.0,
          ),
          _buildChart(
            'Gyroscope (rad/s)',
            _gyroX,
            _gyroY,
            _gyroZ,
            _currGyroX,
            _currGyroY,
            _currGyroZ,
            minX,
            maxX,
            5.0,
          ),
        ],
      ),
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
              // Capture messenger before any pop or async gap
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

class _ValueBadge extends StatelessWidget {
  final String label;
  final double value;
  final Color color;

  const _ValueBadge(this.label, this.value, this.color);

  @override
  Widget build(BuildContext context) {
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 6, vertical: 2),
      decoration: BoxDecoration(
        color: color.withAlpha(40),
        borderRadius: BorderRadius.circular(4),
        border: Border.all(color: color.withAlpha(100)),
      ),
      child: Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          Text(
            label,
            style: TextStyle(
              color: color,
              fontSize: 10,
              fontWeight: FontWeight.bold,
            ),
          ),
          const SizedBox(width: 4),
          Text(
            value.toStringAsFixed(2),
            style: const TextStyle(
              color: Colors.white,
              fontSize: 10,
              fontFamily: 'monospace',
            ),
          ),
        ],
      ),
    );
  }
}

class _AngleLabel extends StatelessWidget {
  final String label;
  final double value;
  final Color color;

  const _AngleLabel({
    required this.label,
    required this.value,
    required this.color,
  });

  @override
  Widget build(BuildContext context) {
    // Convert radians to degrees for easier reading
    final degrees = (value * 180 / 3.1415926535897932).toStringAsFixed(1);
    return Column(
      children: [
        Text(
          label,
          style: TextStyle(color: color, fontWeight: FontWeight.bold),
        ),
        Text(
          '$degrees°',
          style: const TextStyle(color: Colors.white, fontSize: 16),
        ),
      ],
    );
  }
}
