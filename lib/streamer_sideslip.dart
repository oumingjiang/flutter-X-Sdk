import 'utils.dart';
import 'sensor_parser.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'streamer.dart';

class SnowboardStreamerSideSlip extends SnowboardStreamer {
  final String outputDir = "./ski_sideslip";
  bool isToeSide = false;
  // 摔倒检测计数器 (100帧代表1秒)
  final Map<String, int> fallForwardCounter = {'LEFT': 0, 'RIGHT': 0};
  final Map<String, int> fallBackwardCounter = {'LEFT': 0, 'RIGHT': 0};

  final Map<String, double> maxRollInWindow = {'LEFT': -double.infinity, 'RIGHT': -double.infinity};
  final Map<String, double> minRollInWindow = {'LEFT': double.infinity, 'RIGHT': double.infinity};

  final Map<String, int> stableRollCounter = {'LEFT': 0, 'RIGHT': 0};
  int fallCount = 0;
  // 摔倒冷却与恢复控制
  bool isGlobalFallLocked = false;
  bool isSkiStarted = false;
  String? fallTriggerSide;
  DateTime? fallDataStartTime;

  SnowboardStreamerSideSlip({
    required double leftBindingAngle,
    required double rightBindingAngle,
    required bool isLeftLead,
    required this.isToeSide
  }) : super(
    leftBindingAngle: leftBindingAngle,
    rightBindingAngle: rightBindingAngle,
    isLeftLead: isLeftLead,
  );

  // 解析数据中的时间戳
  DateTime parseDataTimestamp(String ts) {
    try {
      final parts = ts.split(':');
      final secParts = parts[2].split('.');
      return DateTime(2026, 1, 30, int.parse(parts[0]), int.parse(parts[1]),
          int.parse(secParts[0]), int.parse(secParts[1]));
    } catch (e) {
      return DateTime.now();
    }
  }

  @override
  void reInitializePose(String side, SensorSample s) {
    filters[side]!.initializeFromAccel(s.accG[0], s.accG[1], s.accG[2]);
    // 推坡定制：初始航向设为 -90°
    prevYaws[side] = -90.0;
    cumulativeYaws[side] = 0.0;
  }

  @override
  double handleYawUnwrap(String side, double currentYaw) {
    double diff = currentYaw - prevYaws[side]!;
    if (diff > 180) cumulativeYaws[side] = cumulativeYaws[side]! - 360;
    else if (diff < -180) cumulativeYaws[side] = cumulativeYaws[side]! + 360;

    // 首帧强制偏移对齐
    if (runDataBuffer[side]!.isEmpty) {
      cumulativeYaws[side] = -90.0 - currentYaw;
    }

    prevYaws[side] = currentYaw;
    return currentYaw + cumulativeYaws[side]!;
  }
  @override
  void saveSideDataToCSV(String side, String end) {
    if (runDataBuffer[side]!.isEmpty) return;

    String fileName = "$outputDir/${side}_run_${end}.csv";
    final file = File(fileName);
    final sink = file.openWrite();
    sink.writeln("Timestamp,Roll_deg,Pitch_deg,Yaw_deg,Altitude"); //
    for (var r in runDataBuffer[side]!) {
      sink.writeln("${r['Timestamp']},${r['Roll_deg'].toStringAsFixed(2)},${r['Pitch_deg'].toStringAsFixed(2)},${r['Yaw_deg'].toStringAsFixed(2)},${r['Altitude'].toStringAsFixed(2)}");//
    }
    sink.close();
    print("📁 Exported $side CSV: $fileName");
  }

  double runPoseEstimation(String side, SensorSample s, String timestamp, double alt,double vSpeed) {
    var filter = filters[side]!;
    double axF = 0.2 * s.accG[0] + 0.8 * preRawAcc[side]![0];
    double ayF = 0.2 * s.accG[1] + 0.8 * preRawAcc[side]![1];
    double azF = 0.2 * s.accG[2] + 0.8 * preRawAcc[side]![2];
    preRawAcc[side] = [s.accG[0], s.accG[1], s.accG[2]];

    filter.update6DOF(s.gyrDPS[0] * pi / 180, s.gyrDPS[1] * pi / 180, s.gyrDPS[2] * pi / 180, axF, ayF, azF);
    var rpy = filter.getBoardRPY();
    double currentRoll = rpy['roll']!;

    runDataBuffer[side]!.add({
      'Timestamp': timestamp,
      'Roll_deg': currentRoll,
      'Pitch_deg': rpy['pitch']!,
      'Yaw_deg': handleYawUnwrap(side, rpy['yaw']!),
      'Altitude': alt,
      'vSpeed': vSpeed,
    });
    return currentRoll;
  }

  // 计算滑行过程中 Yaw 角大幅波动的次数
  int countYawFluctuations(List<double> yaws) {
    // var data = runDataBuffer[side];
    // if (data == null || data.length < 1500) return 0;
    //
    // List<double> yaws = data.map((e) => e['Yaw_deg'] as double).toList();

    // 1. 分别寻找波峰和波谷
    List<int> peaks = findExtremaIndices(yaws, 300, 20.0, true);
    List<int> troughs = findExtremaIndices(yaws, 300, 20.0, false);

    // 2. 合并所有极值点并排序
    List<int> allExtremaIndices = [...peaks, ...troughs];
    allExtremaIndices.sort();

    if (allExtremaIndices.length < 2) return 0;

    // 3. 统计有效摆动次数 (相邻极值点差值需大于阈值)
    int validSwings = 0;
    for (int i = 1; i < allExtremaIndices.length; i++) {
      double p1 = yaws[allExtremaIndices[i - 1]];
      double p2 = yaws[allExtremaIndices[i]];
      //print("118 $p1, $p2, ${(p1 - p2).abs()}");
      if ((p1 - p2).abs() >= 40.0) {
        validSwings++;
      }
    }

    return validSwings;
  }

  @override
  Future<Map<String, dynamic>> finalizeRun(String endTimeStr) async {
    saveSideDataToCSV('LEFT', endTimeStr);
    saveSideDataToCSV('RIGHT', endTimeStr);
    // 1. 分别分析左右脚的推坡质量指标
    Map<String, dynamic> leftEval = evaluateSideslipQuality('LEFT');
    Map<String, dynamic> rightEval = evaluateSideslipQuality('RIGHT');

    double verticalDrop = max(leftEval['verticalDrop'],rightEval['verticalDrop']);
    double unstableRatio = max(leftEval['unstableRatio'],rightEval['unstableRatio']);
    //print("135 unstableRatio:$unstableRatio");
    double avgVSpeed = max(leftEval['avgVSpeed'],rightEval['avgVSpeed']);
    int swingCount = max(leftEval['swingCount'],rightEval['swingCount']);
    return {
      "event": "runEnd",
      "timestamp": endTimeStr,
      "avgVSpeed":avgVSpeed,
      "speedUniformity": unstableRatio < 0.2 ? "速度均匀" : "速度不均匀",
      "swingCount": swingCount,
      "direction": swingCount >= (verticalDrop/14)*6 ? "推坡方向不稳" : "正常",
      "fallCount":fallCount, //后刃没有摔倒，前刃摔倒小于2次，推坡方向正常，速度均匀
    };
  }

  /// 辅助：评估单侧推坡质量指标
  Map<String, dynamic> evaluateSideslipQuality(String side) {
    var data = runDataBuffer[side]!;
    if (data.isEmpty) return {'dataCount': 0,  'avgVSpeed': 0.0, 'swingCount': 0, 'unstableRatio': 0.0, 'verticalDrop':0.0};

    List<double> vSpeedsRaw = data.map((e) => e['vSpeed'] as double? ?? 0.0).toList();
    List<double> vSpeeds = lowPassFilter(vSpeedsRaw, 1.0);

    // --- 新增：分段稳定性分析 ---
    int windowSamples = 200; // 2秒一个窗口 (100Hz)
    int unstableCount = 0;
    int totalSegments = 0;

    for (int i = 0; i < vSpeeds.length; i += windowSamples) {
      int end = (i + windowSamples < vSpeeds.length) ? i + windowSamples : vSpeeds.length;
      if (end - i < 100) continue; // 忽略小于 1 秒的尾部数据

      List<double> segment = vSpeeds.sublist(i, end);
      double segAvg = segment.reduce((a, b) => a + b) / segment.length;

      // 过滤掉静止状态：如果平均速度接近 0，不计入稳定性考核
      if (segAvg.abs() < 0.02) continue;

      double segVariance = segment.map((v) => pow(v - segAvg, 2)).reduce((a, b) => a + b) / segment.length;
      double segStdDev = sqrt(segVariance);

      // 局部阈值：如果 2 秒内垂直速度标准差 > 0.3，记为不稳定段
      if (segStdDev > 0.3) {
        unstableCount++;
      }
      totalSegments++;
    }

    // 全局平均速度
    double avg = vSpeeds.reduce((a, b) => a + b) / vSpeeds.length;

    return {
      'dataCount': data.length,
      'avgVSpeed': avg.abs(),
      'swingCount': countYawFluctuations(lowPassFilter(data.map((e) => e['Yaw_deg'] as double).toList(), 1.0)),
      'unstableRatio': unstableCount/totalSegments,
      'verticalDrop': runStartAlt[side]! - (altQueue[side]!.last),
    };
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
    if (side != 'LEFT' && side != 'RIGHT') return null;

    initialSideStateIfNeed(side, samples[0]);
    DateTime currentTime = parseDataTimestamp(timestamp);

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

    double totalDrop = (runStartAlt['RIGHT'] ?? runStartAlt[side] ?? 0.0) - filteredAlt; // 滑行开始到现在的落差
    latestGyro[side] = firstSample.gyrDPS;

    updateSkiStatus(side, firstSample, vSpeed);

    Map<String, dynamic>? result;
    if (currentStatus[side] == SkiStatus.end || currentStatus[side] == SkiStatus.lifting) {

      if (isProcessingRun[side] == true) {
        isFinalizing = true;

        // Ensure both legs stop processing
        isProcessingRun['LEFT'] = false;
        isProcessingRun['RIGHT'] = false;

        if (totalDrop > 8) {
          // Call the overridden finalized function
          result = await finalizeRun(timestamp);
          fallCount = 0;
          isSkiStarted = false;
        }

        // Cleanup buffers
        runDataBuffer['LEFT']?.clear();
        runDataBuffer['RIGHT']?.clear();

        isFinalizing = false; // [Unlock]
        return result;
      }
    }

    for (var s in samples) {
      s.gyrDPS[0] -= gyroBias[side]![0];
      s.gyrDPS[1] -= gyroBias[side]![1];
      s.gyrDPS[2] -= gyroBias[side]![2];
      //TODO 无法识别刚出发就摔倒的情况，因为还没有触发滑行开始，descending放宽的话，会导致误触发
      if (currentStatus[side] == SkiStatus.descending || isProcessingRun[side] == true) {
        isProcessingRun[side] = true;
        if (!isSkiStarted) {
          runStartAlt[side]=filteredAlt;
          isSkiStarted = true;
        }

        double currentRoll = runPoseEstimation(side, s, timestamp, 0.0, vSpeed);

        if (isGlobalFallLocked) {
          bool timeReady = currentTime.difference(fallDataStartTime!).inSeconds >= 5;
          // 2. 位置与稳定性检查：立刃角度需在 20 度以内
          if (side == fallTriggerSide && currentRoll.abs() < 20.0) {
            // 如果角度在安全范围内，累加稳定计数
            stableRollCounter[side] = stableRollCounter[side]! + 1;
          } else {
            // 一旦超出范围，计数器重置，重新开始计算 3 秒
            stableRollCounter[side] = 0;
          }

          // 2 秒对应 200 帧 (100Hz 采样率)
          bool posReady = stableRollCounter[side]! >= 200;
          //bool posReady = (side == fallTriggerSide) && (currentRoll.abs() < 20.0);
          if (timeReady && posReady) {
            isGlobalFallLocked = false;
            fallTriggerSide = null;
            resetFallWindow(side);
          }
        }
        else {
          // 摔倒计数逻辑
          if (currentRoll > 40.0) {

            fallForwardCounter[side] = fallForwardCounter[side]! + 1;
            fallBackwardCounter[side] = 0;
            maxRollInWindow[side] = max(maxRollInWindow[side]!, currentRoll);
          } else if (currentRoll < -40.0) {
            fallBackwardCounter[side] = fallBackwardCounter[side]! + 1;
            fallForwardCounter[side] = 0;
            minRollInWindow[side] = min(minRollInWindow[side]!, currentRoll);
          } else {
            resetFallWindow(side);
          }

          // 触发判定
          bool forwardFallTrigger = fallForwardCounter[side]! >= 300 && maxRollInWindow[side]! > 60.0;
          bool backwardFallTrigger = fallBackwardCounter[side]! >= 300 && minRollInWindow[side]! < -60.0;
          if (forwardFallTrigger || backwardFallTrigger) {
            var data = runDataBuffer[side]!;
            // 确定回溯范围：取最近的 500 帧（5秒）
            int startIdx = max(0, data.length - 500);
            var recentData = data.sublist(startIdx);
            List<double> pWindow = recentData.map((e) => e['Pitch_deg'] as double).toList();
            List<double> yWindow = recentData.map((e) => e['Yaw_deg'] as double).toList();

            double pitchRange = pWindow.reduce(max) - pWindow.reduce(min);
            double yawRange = yWindow.reduce(max) - yWindow.reduce(min);

            String fallType;
            // 只要 Yaw 波动 > 80 度 或 Pitch 波动 > 50 度，均判定为侧向摔倒
            if (yawRange > 80.0 || pitchRange > 50.0) {
              fallType = "lateralFall";
            } else {
              fallType = (fallForwardCounter[side]! >= 100) ? "fallForward" : "fallBackward";
            }
            fallCount++;
            isGlobalFallLocked = true;
            fallTriggerSide = side;
            fallDataStartTime = currentTime;
            result = {"type": fallType, "timestamp": timestamp, "event": "fall"};
            print("🚨 检出: $fallType | Yaw波动: ${yawRange.toStringAsFixed(1)}° | Pitch波动: ${pitchRange.toStringAsFixed(1)}°");
          }
        }
      } else {
        resetFallWindow(side);
      }
    }
    return result;
  }
  void resetFallWindow(String side) {
    fallForwardCounter[side] = 0;
    fallBackwardCounter[side] = 0;
    maxRollInWindow[side] = -double.infinity; // 重置极值统计
    minRollInWindow[side] = double.infinity;
    stableRollCounter[side] = 0;
  }

}

void main() async {
  final streamer = SnowboardStreamerSideSlip(leftBindingAngle: 15.0, rightBindingAngle: -15.0, isLeftLead: true, isToeSide: false);

  // 请在此指定唯一的输入文件
  final String inputFilePath = "/home/user/下载/sensordata/0225/extracted/qianrentp/extracted_17_38_17.txt";//'addside_15_26_00.txt';//'beginner/extracted_14_51_33.txt';//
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