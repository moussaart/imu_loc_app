import 'dart:async';
import 'dart:io';
import 'package:csv/csv.dart';
import 'package:path_provider/path_provider.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:file_picker/file_picker.dart';
import 'package:share_plus/share_plus.dart';
import 'dart:math' as math;

class DataRecorder {
  static final DataRecorder _instance = DataRecorder._internal();
  factory DataRecorder() => _instance;
  DataRecorder._internal();

  bool _isRecording = false;
  bool get isRecording => _isRecording;

  late File _currentFile;
  late IOSink _sink;
  final Stopwatch _stopwatch = Stopwatch();
  String? _lastFilePath;
  String? get lastFilePath => _lastFilePath;

  Duration get elapsedTime => _stopwatch.elapsed;

  Future<String> startRecording() async {
    if (_isRecording) return _lastFilePath ?? "";

    // Always start in temp directory for safety
    final tempDir = await getTemporaryDirectory();
    final timestamp = DateTime.now().toIso8601String().replaceAll(':', '-').replaceAll('.', '-');
    final String fileName = 'imu_temp_$timestamp.csv';
    final String filePath = '${tempDir.path}${Platform.isWindows ? '\\' : '/'}$fileName';
    
    _currentFile = File(filePath);
    _sink = _currentFile.openWrite(mode: FileMode.write);
    
    // Header
    final header = [
      'Timestamp (ms)',
      'Accel X (m/s²)', 'Accel Y (m/s²)', 'Accel Z (m/s²)',
      'Gyro X (rad/s)', 'Gyro Y (rad/s)', 'Gyro Z (rad/s)',
      'Mag X (μT)', 'Mag Y (μT)', 'Mag Z (μT)',
      'Pitch (deg)', 'Roll (deg)', 'Yaw (deg)',
      'Method'
    ];
    _sink.writeln(const ListToCsvConverter().convert([header]));

    _stopwatch.reset();
    _stopwatch.start();
    _isRecording = true;
    _lastFilePath = filePath;
    return filePath;
  }

  void addEntry({
    required Vector3 accel,
    required Vector3 gyro,
    required Vector3 mag,
    required double pitch,
    required double roll,
    required double yaw,
    required String method,
  }) {
    if (!_isRecording) return;

    final row = [
      _stopwatch.elapsedMilliseconds,
      accel.x, accel.y, accel.z,
      gyro.x, gyro.y, gyro.z,
      mag.x, mag.y, mag.z,
      pitch * 180 / math.pi, roll * 180 / math.pi, yaw * 180 / math.pi,
      method
    ];
    
    _sink.writeln(const ListToCsvConverter().convert([row]));
  }

  Future<bool> stopRecording() async {
    if (!_isRecording) return false;

    _isRecording = false; 
    _stopwatch.stop();
    await _sink.flush();
    await _sink.close();
    
    _lastFilePath = _currentFile.path;
    return await _currentFile.exists() && await _currentFile.length() > 0;
  }

  Future<String?> exportLastRecording({String? customName}) async {
    if (_lastFilePath == null) return null;
    final tempFile = File(_lastFilePath!);
    if (!await tempFile.exists()) return null;

    // Prompt user for directory
    String? destFolder = await FilePicker.getDirectoryPath();
    if (destFolder == null) return null;

    final timestamp = DateTime.now().toIso8601String().replaceAll(':', '-').replaceAll('.', '-');
    final String fileName = customName != null 
        ? (customName.endsWith('.csv') ? customName : '$customName.csv')
        : 'imu_data_$timestamp.csv';
    
    final String destPath = destFolder.endsWith('/') || destFolder.endsWith('\\') 
        ? '$destFolder$fileName' 
        : '$destFolder${Platform.isWindows ? '\\' : '/'}$fileName';

    try {
      // Copy from temp to chosen location
      await tempFile.copy(destPath);
      _lastFilePath = destPath; 
      return destPath;
    } catch (e) {
      print('Export Error: $e');
      return null;
    }
  }

  Future<bool> shareLastRecording() async {
    if (_lastFilePath == null) return false;
    final tempFile = File(_lastFilePath!);
    if (!await tempFile.exists()) return false;

    try {
      await Share.shareXFiles([XFile(_lastFilePath!)], text: 'IMU Sensor Data Recording');
      return true;
    } catch (e) {
      print('Share Error: $e');
      return false;
    }
  }
}
