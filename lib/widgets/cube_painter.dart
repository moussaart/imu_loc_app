import 'dart:math' as math;
import 'package:flutter/material.dart';
import 'package:vector_math/vector_math_64.dart' hide Colors;

class CubePainter extends CustomPainter {
  final double pitch;
  final double roll;
  final double yaw;

  // Camera angles
  final double azimuth;
  final double elevation;

  // Lighting source (normalized)
  final Vector3 _lightDir = Vector3(0.5, 1.0, 0.8).normalized();

  // Theme Colors
  static const Color accentColor = Color(0xFF00E5FF); // Electric Cyan
  static const Color secondaryColor = Color(0xFF7000FF); // Neon Purple
  static const Color textColor = Color(0xFFE0E0E0);
  static const Color roomAxisX = Color(0xFFFF3D00); // Pulse Red
  static const Color roomAxisY = Color(0xFF00E676); // Spring Green
  static const Color roomAxisZ = Color(0xFF2979FF); // Royal Blue

  CubePainter({
    required this.pitch,
    required this.roll,
    required this.yaw,
    this.azimuth = 0.6,
    this.elevation = 0.5,
  });

  @override
  void paint(Canvas canvas, Size size) {
    final Offset centre = Offset(size.width / 2, size.height / 2);
    final double scale = size.shortestSide * 0.38;
    const double fov = 12.0;

    // Background Vignette for depth
    _drawVignette(canvas, size);

    // 1. Draw Ground Grid (Fading/Radial)
    _drawEnhancedGrid(canvas, centre, scale, fov);

    // 2. Compass & Axes
    _drawPremiumCompass(canvas, centre, scale, fov);
    _drawPremiumAxes(canvas, centre, scale, fov);

    // 3. Phone Model with Reflection
    _drawPhoneWithEnvironment(canvas, size, centre, scale, fov);
  }

  void _drawVignette(Canvas canvas, Size size) {
    final Rect rect = Offset.zero & size;
    final Paint paint = Paint()
      ..shader = RadialGradient(
        colors: [
          Colors.transparent,
          Colors.black.withAlpha(80),
        ],
        stops: const [0.4, 1.0],
      ).createShader(rect);
    canvas.drawRect(rect, paint);
  }

  void _drawEnhancedGrid(Canvas canvas, Offset centre, double scale, double fov) {
    const double gridRange = 2.0;
    const int divisions = 8;
    const double step = gridRange / divisions;

    // Draw radial glow center
    final Paint centerGlow = Paint()
      ..shader = RadialGradient(
        colors: [accentColor.withAlpha(40), Colors.transparent],
      ).createShader(Rect.fromCircle(center: centre, radius: scale * 1.5));
    canvas.drawCircle(centre, scale * 1.5, centerGlow);

    for (int i = -divisions; i <= divisions; i++) {
      final double pos = i * step;
      final double distFactor = 1.0 - (pos.abs() / gridRange);
      
      final Paint gridPaint = Paint()
        ..color = accentColor.withAlpha((distFactor * 40).toInt())
        ..strokeWidth = 0.5;

      // X-lines (fading at edges)
      _drawFadedLine3D(canvas, centre, scale, fov, Vector3(pos, -gridRange, 0), Vector3(pos, gridRange, 0), gridPaint);
      // Y-lines
      _drawFadedLine3D(canvas, centre, scale, fov, Vector3(-gridRange, pos, 0), Vector3(gridRange, pos, 0), gridPaint);
    }
  }

  void _drawFadedLine3D(Canvas canvas, Offset centre, double scale, double fov, Vector3 start, Vector3 end, Paint paint) {
    final p1 = _project(start, centre, scale, fov);
    final p2 = _project(end, centre, scale, fov);
    
    // Apply additional radial fade-out based on distance from origin
    final double centerDist = (start.length + end.length) / 2;
    final double op = (1.0 - (centerDist / 2.5)).clamp(0, 1);
    paint.color = paint.color.withAlpha((paint.color.alpha * op).toInt());
    
    canvas.drawLine(p1, p2, paint);
  }

  void _drawPremiumCompass(Canvas canvas, Offset centre, double scale, double fov) {
    const double radius = 1.5;
    final tickPaint = Paint()
      ..color = accentColor.withAlpha(60)
      ..strokeWidth = 1.0;

    for (int i = 0; i < 360; i += 10) {
      final rad = i * math.pi / 180;
      final isMajor = i % 90 == 0;
      final isMinor = i % 30 == 0;
      
      final double tickLen = isMajor ? 0.2 : (isMinor ? 0.12 : 0.05);
      final start = Vector3(math.cos(rad) * radius, math.sin(rad) * radius, 0);
      final end = Vector3(math.cos(rad) * (radius + tickLen), math.sin(rad) * (radius + tickLen), 0);
      
      final p1 = _project(start, centre, scale, fov);
      final p2 = _project(end, centre, scale, fov);
      
      canvas.drawLine(p1, p2, tickPaint..color = isMajor ? accentColor.withAlpha(150) : accentColor.withAlpha(60));
      
      if (isMajor) {
        final label = i == 0 ? 'E' : i == 90 ? 'N' : i == 180 ? 'W' : 'S';
        final labelPos = _project(Vector3(math.cos(rad) * (radius + 0.35), math.sin(rad) * (radius + 0.35), 0), centre, scale, fov);
        _drawLabel(canvas, labelPos, label, isMajor ? accentColor : textColor.withAlpha(150), fontSize: 10);
      }
    }
  }

  void _drawPremiumAxes(Canvas canvas, Offset centre, double scale, double fov) {
    const double len = 1.2;
    final origin = Vector3.zero();

    _drawGlowingAxis(canvas, centre, scale, fov, origin, Vector3(len, 0, 0), roomAxisX, "X");
    _drawGlowingAxis(canvas, centre, scale, fov, origin, Vector3(0, len, 0), roomAxisY, "Y");
    _drawGlowingAxis(canvas, centre, scale, fov, origin, Vector3(0, 0, len), roomAxisZ, "Z");
  }

  void _drawGlowingAxis(Canvas canvas, Offset centre, double scale, double fov, Vector3 origin, Vector3 direction, Color color, String label) {
    final p1 = _project(origin, centre, scale, fov);
    final p2 = _project(direction, centre, scale, fov);

    // Glow Effect
    canvas.drawLine(p1, p2, Paint()..color = color.withAlpha(60)..strokeWidth = 6.0..maskFilter = const MaskFilter.blur(BlurStyle.normal, 4));
    
    // Core line
    canvas.drawLine(p1, p2, Paint()..color = color..strokeWidth = 2.0..strokeCap = StrokeCap.round);

    // Dynamic label
    _drawLabel(canvas, p2, label, color, fontSize: 11);
  }

  void _drawLabel(Canvas canvas, Offset pos, String text, Color color, {double fontSize = 10}) {
    final tp = TextPainter(
      text: TextSpan(
        text: text,
        style: TextStyle(
          color: color, 
          fontSize: fontSize, 
          fontWeight: FontWeight.bold,
          letterSpacing: 1.2,
          fontFamily: 'monospace',
          shadows: [Shadow(color: color.withAlpha(150), blurRadius: 8)],
        ),
      ),
      textDirection: TextDirection.ltr,
    )..layout();
    tp.paint(canvas, pos + const Offset(8, -8));
  }

  void _drawPhoneWithEnvironment(Canvas canvas, Size size, Offset centre, double scale, double fov) {
    // 1. Phone Geometry setup
    const double w = 0.45, h = 0.95, d = 0.05;
    const sw = w * 0.92, sh = h * 0.96;

    final List<Vector3> baseVertices = [
      Vector3(-w, -h, -d), Vector3(w, -h, -d), Vector3(w, h, -d), Vector3(-w, h, -d), // Back 0-3
      Vector3(-w, -h, d), Vector3(w, -h, d), Vector3(w, h, d), Vector3(-w, h, d),    // Front 4-7
      Vector3(-sw, -sh, d + 0.002), Vector3(sw, -sh, d + 0.002), Vector3(sw, sh, d + 0.002), Vector3(-sw, sh, d + 0.002), // Screen 8-11
      // Camera bump (top left back)
      Vector3(-w + 0.1, h - 0.35, -d - 0.015), Vector3(-w + 0.35, h - 0.35, -d - 0.015),
      Vector3(-w + 0.35, h - 0.1, -d - 0.015), Vector3(-w + 0.1, h - 0.1, -d - 0.015), // 12-15
    ];

    final Matrix4 phoneRotation = Matrix4.identity()
      ..rotateZ(yaw)
      ..rotateX(pitch)
      ..rotateY(-roll);

    // 2. Items for sorting (Reflection vs Actual)
    final List<_RenderItem> renderItems = [];

    // Actual Phone
    renderItems.addAll(_generatePhoneItems(baseVertices, phoneRotation, centre, scale, fov, isReflection: false));
    
    // Reflection (Mirrored on XY plane)
    final Matrix4 reflectionTransform = Matrix4.identity()..scale(1.0, 1.0, -1.0);
    renderItems.addAll(_generatePhoneItems(baseVertices, phoneRotation * reflectionTransform, centre, scale, fov, isReflection: true));

    // Sort by depth (painter's algorithm)
    renderItems.sort((a, b) => b.depth.compareTo(a.depth));

    // Draw all
    for (var item in renderItems) {
      if (item.type == 'face') _renderFace(canvas, item, scale);
      else if (item.type == 'overlay') _renderOverlay(canvas, item, scale);
    }
  }

  List<_RenderItem> _generatePhoneItems(List<Vector3> baseVertices, Matrix4 matrix, Offset centre, double scale, double fov, {required bool isReflection}) {
    final rotated = baseVertices.map((v) => matrix.transform3(Vector3.copy(v))).toList();
    final List<_RenderItem> items = [];

    // Face definitions
    final faces = [
      {'id': 'front',  'indices': [4, 5, 6, 7], 'baseColor': const Color(0xFF1E2124)},
      {'id': 'screen', 'indices': [8, 9, 10, 11], 'baseColor': Colors.black},
      {'id': 'back',   'indices': [1, 0, 3, 2], 'baseColor': const Color(0xFF282B30)},
      {'id': 'camera', 'indices': [13, 12, 15, 14], 'baseColor': const Color(0xFF111214)},
      {'id': 'left',   'indices': [0, 4, 7, 3], 'baseColor': const Color(0xFF36393E)},
      {'id': 'right',  'indices': [5, 1, 2, 6], 'baseColor': const Color(0xFF36393E)},
      {'id': 'top',    'indices': [3, 7, 6, 2], 'baseColor': const Color(0xFF42464D)},
      {'id': 'bottom', 'indices': [0, 1, 5, 4], 'baseColor': const Color(0xFF1E2124)},
    ];

    for (var f in faces) {
      final List<int> idx = f['indices'] as List<int>;
      final pts = idx.map((i) => rotated[i]).toList();
      
      // Calculate Normal for lighting
      final normal = (pts[1] - pts[0]).cross(pts[2] - pts[1]).normalized();
      
      // Removed the buggy visibility culling logic that caused faces to disappear when rotated.
      // Painter's algorithm effectively handles depth sorting correctly for convex meshes.
      if (isReflection && pts.any((p) => p.z > 0.05)) continue; // Hide reflection bits above ground

      double avgDepth = pts.map((p) => _getDepth(p, fov)).reduce((a, b) => a + b) / pts.length;
      if (f['id'] == 'screen') avgDepth -= 0.005; // Tiny offset to prevent z-fighting
      if (f['id'] == 'camera') avgDepth -= 0.005;

      items.add(_RenderItem(
        type: 'face',
        id: f['id'] as String,
        depth: avgDepth,
        points: pts.map((p) => _project(p, centre, scale, fov)).toList(),
        baseColor: f['baseColor'] as Color,
        normal: normal,
        isReflection: isReflection,
      ));
    }

    return items;
  }

  void _renderFace(Canvas canvas, _RenderItem item, double scale) {
    final path = Path()..addPolygon(item.points, true);
    
    // Lighting
    final double lightIntensity = (item.normal.dot(_lightDir) + 1.0) / 2.0;
    Color displayColor = _applyLighting(item.baseColor, lightIntensity);
    
    if (item.isReflection) {
      // Fade reflection based on height above ground (actually below in reflected space)
      displayColor = displayColor.withAlpha(60);
    }

    final paint = Paint()..style = PaintingStyle.fill;

    if (item.id == 'screen') {
      // Premium screen shader (Glow & Scanlines)
      paint.shader = LinearGradient(
        begin: Alignment.topLeft,
        end: Alignment.bottomRight,
        colors: [
          Colors.black,
          const Color(0xFF001529),
          Colors.black,
        ],
      ).createShader(item.bounds);
      canvas.drawPath(path, paint);
      
      // Screen Rim/Glow
      canvas.drawPath(path, Paint()..style = PaintingStyle.stroke..strokeWidth = 1.0..color = accentColor.withAlpha(40));
      
      // Scanlines effect
      _drawScanlines(canvas, item.bounds, item.points);
    } else {
      paint.color = displayColor;
      canvas.drawPath(path, paint);
      
      // Wireframe/Rim
      final rimPaint = Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 0.8
        ..color = Color.lerp(displayColor, Colors.white, 0.3)!.withAlpha(item.isReflection ? 30 : 100);
      canvas.drawPath(path, rimPaint);
    }
  }

  void _renderOverlay(Canvas canvas, _RenderItem item, double scale) {
    if (item.id == 'arrow') {
      final start = item.points[0];
      final end = item.points[1];
      
      final paint = Paint()
        ..color = accentColor
        ..strokeWidth = 3.0
        ..strokeCap = StrokeCap.round;
      
      // Glow
      canvas.drawLine(start, end, Paint()..color = accentColor.withAlpha(80)..strokeWidth = 8.0..maskFilter = const MaskFilter.blur(BlurStyle.normal, 4));
      canvas.drawLine(start, end, paint);

      // Arrow Head
      final double angle = math.atan2(end.dy - start.dy, end.dx - start.dx);
      final double headLen = scale * 0.12;
      final headPath = Path();
      headPath.moveTo(end.dx, end.dy);
      headPath.lineTo(end.dx - headLen * math.cos(angle - 0.5), end.dy - headLen * math.sin(angle - 0.5));
      headPath.lineTo(end.dx - headLen * math.cos(angle + 0.5), end.dy - headLen * math.sin(angle + 0.5));
      headPath.close();
      canvas.drawPath(headPath, Paint()..color = accentColor..style = PaintingStyle.fill);
    }
  }

  void _drawScanlines(Canvas canvas, Rect bounds, List<Offset> points) {
    final clipPath = Path()..addPolygon(points, true);
    canvas.save();
    canvas.clipPath(clipPath);
    
    final paint = Paint()
      ..color = accentColor.withAlpha(15)
      ..strokeWidth = 1.0;
    
    for (double y = bounds.top; y < bounds.bottom; y += 4) {
      canvas.drawLine(Offset(bounds.left, y), Offset(bounds.right, y), paint);
    }
    
    canvas.restore();
  }

  Color _applyLighting(Color base, double intensity) {
    // Boost intensity range for more dramatic effect
    final double factor = 0.6 + (intensity * 0.8);
    return Color.fromARGB(
      base.alpha,
      (base.red * factor).clamp(0, 255).toInt(),
      (base.green * factor).clamp(0, 255).toInt(),
      (base.blue * factor).clamp(0, 255).toInt(),
    );
  }

  Offset _project(Vector3 p, Offset centre, double scale, double fov) {
    final ca = math.cos(azimuth), sa = math.sin(azimuth);
    double rx = ca * p.x - sa * p.y;
    double ry = sa * p.x + ca * p.y;

    final ce = math.cos(elevation), se = math.sin(elevation);
    double finalY = ce * p.z - se * ry;
    double depth = ce * ry + se * p.z; 

    final factor = fov / (fov + depth + 5.0); 
    return Offset(centre.dx + rx * scale * factor, centre.dy - finalY * scale * factor);
  }

  double _getDepth(Vector3 p, double fov) {
    final ca = math.cos(azimuth), sa = math.sin(azimuth);
    double ry = sa * p.x + ca * p.y;
    final ce = math.cos(elevation), se = math.sin(elevation);
    return ce * ry + se * p.z;
  }

  @override
  bool shouldRepaint(covariant CubePainter old) => true;
}

class _RenderItem {
  final String type;
  final String id;
  final double depth;
  final List<Offset> points;
  final Color baseColor;
  final Vector3 normal;
  final bool isReflection;

  _RenderItem({
    required this.type,
    required this.id,
    required this.depth,
    required this.points,
    required this.baseColor,
    Vector3? normal,
    this.isReflection = false,
  }) : normal = normal ?? Vector3.zero();

  Rect get bounds {
    if (points.isEmpty) return Rect.zero;
    double minX = points[0].dx, maxX = points[0].dx;
    double minY = points[0].dy, maxY = points[0].dy;
    for (var p in points) {
      if (p.dx < minX) minX = p.dx;
      if (p.dx > maxX) maxX = p.dx;
      if (p.dy < minY) minY = p.dy;
      if (p.dy > maxY) maxY = p.dy;
    }
    return Rect.fromLTRB(minX, minY, maxX, maxY);
  }
}


