import 'madgwick_filter.dart';
import 'sensor_parser_double.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'streamer_doubleboard.dart';

class SnowboardStreamerPizza extends SnowboardStreamerDoubleBoard {
  late String outputDir = "./ski_runs_pizza";
  final bool isHalfSnowplow; // 由外部指定的參數

  // --- 摔倒檢測變量 ---
  int fallCount = 0;
  bool isGlobalFallLocked = false;
  int fallSustainedFrames = 0;
  int recoveryStableCount = 0;
  final Map<String, double> latestRoll = {'LEFT': 0.0, 'RIGHT': 0.0};

  static const int FALL_DELAY_FRAMES = 300; // 3秒延遲

  SnowboardStreamerPizza({required this.isHalfSnowplow}) : super() {
    outputDir = _getOutputDirectory();
    Directory(outputDir).createSync(recursive: true);
  }

  String _getOutputDirectory() {
    if (Platform.isAndroid || Platform.isIOS) {
      return '${Directory.systemTemp.path}/ski_runs_pizza';
    } else {
      return "./ski_runs_pizza";
    }
  }

  @override
  Future<Map<String, dynamic>?> processHexLine(String hex, String timestamp) async {
    if (isFinalizing) return null;

    hex = hex.replaceAll(RegExp(r'\s+'), '');
    if (hex.length < 960) return null;
    Uint8List bytes = Uint8List.fromList(List.generate(hex.length ~/ 2, (i) => int.parse(hex.substring(i * 2, i * 2 + 2), radix: 16)));
    List<SensorSample> samples = parser.parsePacket(bytes);
    if (samples.isEmpty) return null;

    String side = samples[0].source;
    initialSideStateIfNeed(side, samples[0]);

    SensorSample firstSample = samples[0];
    if (side == 'RIGHT') {
      // 只有右脚计算气压高度
      double rawAlt = calculateAltitudeFromPressure(firstSample.press / 100);
      altQueue['RIGHT']!.addLast(rawAlt);
      if (altQueue['RIGHT']!.length > (windowSize / packetRate)) altQueue['RIGHT']!.removeFirst();

      masterFilteredAlt = getMovingAverage('RIGHT', 3);

      if (altQueue['RIGHT']!.length > 6) {
        double oldAlt1s = getMovingAverageAtOffset('RIGHT', 6, 3);
        masterVSpeed = (masterFilteredAlt - oldAlt1s);
      }
    }

    // 无论哪只脚的数据，状态判断和缓存都使用右脚算出的 master 值
    double vSpeed = masterVSpeed;
    double filteredAlt = masterFilteredAlt;
    // 1s 间隔计算垂直速度
    verticalSpeed[side] = vSpeed;

    for (var s in samples) {
      s.gyrDPS[0] -= gyroBias[side]![0];
      s.gyrDPS[1] -= gyroBias[side]![1];
      s.gyrDPS[2] -= gyroBias[side]![2];
      preRunCache[side]!.addLast({'sample': s, 'timestamp': timestamp, 'alt': filteredAlt, 'vSpeed': vSpeed});
      if (preRunCache[side]!.length > CACHE_SIZE) preRunCache[side]!.removeFirst();
    }

    updateSkiStatus(side, firstSample, vSpeed);

    // 滑行狀態切換
    if (currentStatus[side] == SkiStatus.descending && !isProcessingRun[side]!) {
      isProcessingRun['LEFT'] = true;
      isProcessingRun['RIGHT'] = true;
      actualRunStartTime = timestamp;
      runStartAlt['LEFT'] = filteredAlt;
      runStartAlt['RIGHT'] = filteredAlt;
      fallCount = 0;
      isGlobalFallLocked = false;
    }

    // 姿態計算
    if (isProcessingRun[side] == true && preRunCache[side]!.length >= 16) {
      for (int i = 0; i < packetRate; i++) {
        var s = preRunCache[side]?.removeFirst();
        if (s != null) runPoseEstimation(side, s["sample"], s["timestamp"], s["alt"], s["vSpeed"]);
      }
    }

    // 實時摔倒檢測 (90°即時觸發 / 60°延時3秒)
    if (isProcessingRun['LEFT']! && isProcessingRun['RIGHT']!) {
      double rollL = latestRoll['LEFT']!.abs();
      double rollR = latestRoll['RIGHT']!.abs();
      double curVSpeed = verticalSpeed[side] ?? 0.0;

      bool isSingleFlipped = (rollL > 90.0 || rollR > 90.0);
      bool isDoubleStuck = (rollL > 60.0 && rollR > 60.0 && curVSpeed.abs() < 0.15);

      if (!isGlobalFallLocked) {
        if (isSingleFlipped) {
          fallCount++;
          isGlobalFallLocked = true;
          return {"event": "fall", "timestamp": timestamp, "type":"SingleFlipped","advice": "你摔倒了，没关系，我们再试一次"};
        } else if (isDoubleStuck) {
          fallSustainedFrames += samples.length;
          if (fallSustainedFrames >= FALL_DELAY_FRAMES) {
            fallCount++;
            isGlobalFallLocked = true;
            return {"event": "fall", "timestamp": timestamp, "type":"DoubleStuck","advice": "你摔倒了，没关系，我们再试一次"};
          }
        } else {
          fallSustainedFrames = 0;
        }
      } else {
        if (rollL < 25.0 && rollR < 25.0 && curVSpeed < -0.05) {
          recoveryStableCount++;
        } else {
          recoveryStableCount = 0;
        }
        if (recoveryStableCount >= 10) {
          isGlobalFallLocked = false;
          fallSustainedFrames = 0;
        }
      }
    }

    // 滑行結束判定
    if (isProcessingRun[side] == true) {
      if (currentStatus[side] == SkiStatus.lifting || currentStatus[side] == SkiStatus.idle) {
        double currentDrop = (runStartAlt[side] ?? 0.0) - filteredAlt;
        if (currentDrop > 8.0) {
          isFinalizing = true;
          Map<String, dynamic>? report = await finalizeRun(timestamp);
          isFinalizing = false;
          isProcessingRun['LEFT'] = false;
          isProcessingRun['RIGHT'] = false;
          runDataBuffer['LEFT']!.clear();
          runDataBuffer['RIGHT']!.clear();
          return report;
        }
      }
    }
    return null;
  }

  @override
  void runPoseEstimation(String side, SensorSample s, String timestamp, double alt, double vSpeed) {
    var filter = filters[side]!;
    double axF = 0.2 * s.accG[0] + 0.8 * preRawAcc[side]![0];
    double ayF = 0.2 * s.accG[1] + 0.8 * preRawAcc[side]![1];
    double azF = 0.2 * s.accG[2] + 0.8 * preRawAcc[side]![2];
    preRawAcc[side] = [s.accG[0], s.accG[1], s.accG[2]];

    filter.update6DOF(s.gyrDPS[0] * pi / 180, s.gyrDPS[1] * pi / 180, s.gyrDPS[2] * pi / 180, axF, ayF, azF);
    var rpy = filter.getBoardRPY();
    latestRoll[side] = rpy['roll']!;

    runDataBuffer[side]!.add({
      'Timestamp': timestamp,
      'Roll_deg': latestRoll[side],
      'Pitch_deg': rpy['pitch']!,
      'Yaw_deg': handleYawUnwrap(side, rpy['yaw']!),
      'Altitude': alt,
      'vSpeed': vSpeed,
      'Acc_X_g': axF, 'Acc_Y_g': ayF, 'Acc_Z_g': azF,
    });
  }

  @override
  Future<Map<String, dynamic>?> finalizeRun(String endTimeStr) async {
    final List<Map<String, dynamic>> leftData = runDataBuffer['LEFT']!;
    final List<Map<String, dynamic>> rightData = runDataBuffer['RIGHT']!;

    if (leftData.isEmpty || rightData.isEmpty) return null;

    int minLen = min(leftData.length, rightData.length);
    List<double> yawDiffs = [];
    List<double> lateralGRatios = [];

    for (int i = 0; i < minLen; i++) {
      double lYaw = leftData[i]['Yaw_deg'];
      double rYaw = rightData[i]['Yaw_deg'];
      double lAy = (leftData[i]['Acc_Y_g'] as double).abs();
      double rAy = (rightData[i]['Acc_Y_g'] as double).abs();

      yawDiffs.add((lYaw - rYaw).abs());
      if (lAy + rAy > 0.1) {
        lateralGRatios.add(max(lAy, rAy) / (lAy + rAy));
      }
    }

    // A. 角度穩定性
    // double meanYaw = yawDiffs.reduce((a, b) => a + b) / yawDiffs.length;
    // double varYaw = yawDiffs.map((x) => pow(x - meanYaw, 2)).reduce((a, b) => a + b) / yawDiffs.length;
    // double yawStability = sqrt(varYaw);

    // B. 速度均勻性
    List<double> vSpeeds = leftData.map((e) => e['vSpeed'] as double).toList();
    double meanV = vSpeeds.reduce((a, b) => a + b) / vSpeeds.length;
    double varV = vSpeeds.map((v) => pow(v - meanV, 2)).reduce((a, b) => a + b) / vSpeeds.length;
    double speedUniformity = sqrt(varV);

    double avgLateralGRatio = lateralGRatios.isNotEmpty ? lateralGRatios.reduce((a, b) => a + b) / lateralGRatios.length : 0.0;

    // --- 智能建議系統 ---
    String advice = "";
    String status = "优秀";

    if (isHalfSnowplow) {
      if (avgLateralGRatio < 0.6) {
        advice += "山下板压力不足，请勇敢將重心移向外侧支撑腿。";
      }
      if (speedUniformity > 0.8) advice += "速度控制不稳，注意通过开合大小调节阻力。";
    } else {
      if (avgLateralGRatio < 0.6) {
        advice += "山下板压力不足，请勇敢將重心移向外侧支撑腿。";
      }
      // if (yawStability > 20) {//8.0
      //   advice += "犁式形狀不够稳定哦。";
      // }
      if (speedUniformity > 0.8) advice += "速度忽快忽慢，建议保持恒定的开合角度。";
    }
    if (advice == "") advice = "很好，滑得不错，你离大神又近了一步";

    return {
      'event': "runEnd",
      'fallCount':fallCount,
      //'yawStability': double.parse(yawStability.toStringAsFixed(2)),
      'speedUniformity': double.parse(speedUniformity.toStringAsFixed(2)),
      'advice': advice,
      'avgLateralGRatio': double.parse(avgLateralGRatio.toStringAsFixed(2)),
    };
  }
}

void main() async {
  final streamer = SnowboardStreamerPizza(isHalfSnowplow:false);

  // 请在此指定唯一的输入文件
  final String inputFilePath = '/home/user/下载/sensordata/0410/extracted/banlishi/extracted_14_30_00.txt';
  final inputFile = File(inputFilePath);

  if (!await inputFile.exists()) {
    print("Error: Input file $inputFilePath not found");
    return;
  }

  // 提取文件名后缀作为输出标识
  String baseName = inputFile.uri.pathSegments.last.split('.').first;
  String suffix = baseName.contains('_') ? baseName.split('_').sublist(1).join('_') : baseName;

  final idRegExp = RegExp(r'\[(?<timestamp>\d{2}:\d{2}:\d{2}\.\d{3})\]\s+数据\s+--\s+(?<device_id>[A-Za-z0-9_]+)=.*');
  final hexRegExp = RegExp(r'HEX:\s+(?<hex_data>[0-9A-F\s]+)', caseSensitive: false);

  String? currentTimestamp;
  final lines = inputFile.openRead().transform(utf8.decoder).transform(const LineSplitter());

  await for (var line in lines) {
    var idMatch = idRegExp.firstMatch(line);
    if (idMatch != null) {
      currentTimestamp = idMatch.namedGroup('timestamp');
      continue;
    }
    var hexMatch = hexRegExp.firstMatch(line);
    if (hexMatch != null && currentTimestamp != null) {
      String? hexData = hexMatch.namedGroup('hex_data');
      if (hexData != null) {
        // 调用处理函数并接收可能的摔倒状态
        var fall = await streamer.processHexLine(hexData, currentTimestamp);
        if (fall != null) {
          print("最终返回: $fall");
        }
      }
    }
  }

  //streamer.saveAllData(suffix);
  print("✅ Process Complete.");
}