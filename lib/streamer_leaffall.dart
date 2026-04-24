import 'utils.dart';
import 'sensor_parser.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'streamer.dart';
import 'streamer_sideslip.dart';

class SnowboardStreamerLeafFall extends SnowboardStreamerSideSlip {
  final String outputDir = "./ski_leaffall";
  SnowboardStreamerLeafFall({
    required double leftBindingAngle,
    required double rightBindingAngle,
    required bool isLeftLead,
    required bool isToeSide,
  }) : super(
    leftBindingAngle: leftBindingAngle,
    rightBindingAngle: rightBindingAngle,
    isLeftLead: isLeftLead,
    isToeSide:isToeSide,
  );

  /// 計算落葉飄軌跡對稱性
  /// 基於左右滑行時間的均衡度。100% 代表完全對稱，數值越低代表重心偏向某一段。
  double calculateSideslipSymmetry(List<double> yawLP) {
    // 1. 識別擺動區間（利用 Yaw 的極值點）
    List<int> peaks = findExtremaIndices(yawLP, 200, 30.0, true);
    List<int> troughs = findExtremaIndices(yawLP, 200, 30.0, false);
    List<int> allExtrema = [...peaks, ...troughs]..sort();
    print("allExtrema.length:${allExtrema.length}");
    if (allExtrema.length < 2) return 0.0;

    List<double> durations = [];
    for (int i = 1; i < allExtrema.length; i++) {
      double diff = (yawLP[allExtrema[i]] - yawLP[allExtrema[i - 1]]).abs();
      if (diff >= 40.0) {
        // 記錄每次橫向滑行（左->右 或 右->左）的持續點數
        durations.add((allExtrema[i] - allExtrema[i - 1]).toDouble());
      }
    }

    if (durations.length < 2) return 0.0;

    // 2. 計算連續兩個擺動段之間的對稱性
    double totalSymmetry = 0.0;
    int pairCount = 0;
    for (int i = 1; i < durations.length; i++) {
      double d1 = durations[i - 1];
      double d2 = durations[i];
      // 對稱性公式：1 - |d1-d2|/max(d1, d2)
      double sym = 1.0 - (d1 - d2).abs() / (d1 > d2 ? d1 : d2);
      totalSymmetry += sym;
      pairCount++;
    }

    return (totalSymmetry / pairCount) * 100.0;
  }

  @override
  Future<Map<String, dynamic>> finalizeRun(String endTimeStr) async {
    saveSideDataToCSV('LEFT', endTimeStr);
    saveSideDataToCSV('RIGHT', endTimeStr);
    // 1. 分别分析左右脚的质量指标
    Map<String, dynamic> leftEval = evaluateSideslipQuality('LEFT');
    Map<String, dynamic> rightEval = evaluateSideslipQuality('RIGHT');


    double symmetry = max(leftEval['symmetry'],rightEval['symmetry']);
    String isSymmetry;

    if (symmetry==0.0 || (!isToeSide && symmetry > 60.0) || (isToeSide && symmetry > 50.0)) {
      isSymmetry = "正常";
    }
    else {
      isSymmetry = "左右摆动不对称";
    }
    return {
      "event": "runEnd",
      "timestamp": endTimeStr,
      "symmetry": symmetry, //大于60视为合格
      "symmetryStatus": isSymmetry, //前刃50
      "fallCount":fallCount,
    };
  }

  @override
  Map<String, dynamic> evaluateSideslipQuality(String side) {
    var data = runDataBuffer[side]!;
    if (data.isEmpty) return {'dataCount': 0, 'symmetry': 0.0, 'speedStatus': "无数据"};
    List<double> yawRaw = data.map((e) => e['Yaw_deg'] as double).toList();
    List<double> yawLP = lowPassFilter(yawRaw, 1.0);

    double symmetry = calculateSideslipSymmetry(yawLP);
    return {
      'dataCount': data.length,
      'symmetry': symmetry,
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
          bool posReady = (side == fallTriggerSide) && (currentRoll.abs() < 20.0);
          if (timeReady && posReady) {
            isGlobalFallLocked = false;
            fallTriggerSide = null;
            resetFallWindow(side);
          }
        } else {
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
            fallType = (fallForwardCounter[side]! >= 100) ? "fallForward" : "fallBackward";
            // // 只要 Yaw 波动 > 80 度 或 Pitch 波动 > 50 度，均判定为侧向摔倒
            // if (yawRange > 80.0 || pitchRange > 50.0) {
            //   fallType = "lateralFall";
            // } else {
            //   fallType = (fallForwardCounter[side]! >= 100) ? "fallForward" : "fallBackward";
            // }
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

}

void main() async {
  final streamer = SnowboardStreamerLeafFall(leftBindingAngle: 15.0, rightBindingAngle: -15.0, isLeftLead: true, isToeSide:true);

  // 请在此指定唯一的输入文件
  final String inputFilePath = '/home/user/下载/sensordata/0302/extracted/qianrenlyp/extracted_14_31_00.txt';//'addside_15_26_00.txt'; //'beginner/extracted_14_51_33.txt';//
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