import 'utils.dart';
import 'sensor_parser.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'streamer.dart';

class SnowboardStreamerSkatingJturn extends SnowboardStreamer {
  bool isSkiStarted = false;
  // 摔倒检测计数器 (100帧代表1秒)
  final Map<String, double> maxRollInWindow = {'LEFT': -double.infinity, 'RIGHT': -double.infinity};

  int stableRollCounter = 0;
  int fallTimeCounter = 0;
  int fallCount = 0;
  // 摔倒冷却与恢复控制
  bool isGlobalFallLocked = false;
  DateTime? fallDataStartTime;

  SnowboardStreamerSkatingJturn({
    required double leftBindingAngle,
    required double rightBindingAngle,
    required bool isLeftLead,
  }) : super(
    leftBindingAngle: leftBindingAngle,
    rightBindingAngle: rightBindingAngle,
    isLeftLead: isLeftLead,
  );

  double runPoseEstimation(String side, SensorSample s, String timestamp, double alt,double vSpeed) {
    var filter = filters[side]!;
    double axF = 0.2 * s.accG[0] + 0.8 * preRawAcc[side]![0];
    double ayF = 0.2 * s.accG[1] + 0.8 * preRawAcc[side]![1];
    double azF = 0.2 * s.accG[2] + 0.8 * preRawAcc[side]![2];
    preRawAcc[side] = [s.accG[0], s.accG[1], s.accG[2]];

    filter.update6DOF(s.gyrDPS[0] * pi / 180, s.gyrDPS[1] * pi / 180, s.gyrDPS[2] * pi / 180, axF, ayF, azF);
    var rpy = filter.getBoardRPY();
    double currentRoll = rpy['roll']!;

    preRunCache[side]!.addLast({
      'Timestamp': timestamp,
      'Roll_deg': currentRoll,
      'Pitch_deg': rpy['pitch']!,
      'Yaw_deg': handleYawUnwrap(side, rpy['yaw']!),
      'Altitude': alt,
      'vSpeed': vSpeed,
      'Acc_X_g': axF, 'Acc_Y_g': ayF, 'Acc_Z_g': azF,
      'Gyr_X': s.gyrDPS[0], 'Gyr_Y': s.gyrDPS[1], 'Gyr_Z': s.gyrDPS[2],
    });
    // 保持缓存大小不超过 5s
    if (preRunCache[side]!.length > 500) {
      preRunCache[side]!.removeFirst();
    }
    return currentRoll;
  }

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
  Future<Map<String, dynamic>> finalizeRun(String endTimeStr) async {
    return {
      "event": "runEnd",
      "timestamp": endTimeStr,
      "fallCount":fallCount,
      //"verticalDrop": verticalDrop.toStringAsFixed(1),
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
    latestGyro[side] = firstSample.gyrDPS;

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

    updateSkiStatus(side, firstSample, vSpeed);

    Map<String, dynamic>? result;
    if (currentStatus[side] == SkiStatus.lifting) {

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
        preRunCache['LEFT']?.clear();
        preRunCache['RIGHT']?.clear();

        isFinalizing = false; // [Unlock]
        return result;
      }
    }

    // 假设：单脚滑行时，固定脚是前脚 (isLeftLead ? 'LEFT' : 'RIGHT')
    String strappedSide = isLeftLead ? 'LEFT' : 'RIGHT';
    String freeSide = isLeftLead ? 'RIGHT' : 'LEFT';

    for (var s in samples) {
      s.gyrDPS[0] -= gyroBias[side]![0];
      s.gyrDPS[1] -= gyroBias[side]![1];
      s.gyrDPS[2] -= gyroBias[side]![2];

      if (currentStatus[side] == SkiStatus.descending ||
          isProcessingRun[side] == true) {
        isProcessingRun[side] = true;
        if (!isSkiStarted) {
          runStartAlt[side]=filteredAlt;
          isSkiStarted = true;
        }
        double currentRoll = runPoseEstimation(
            side, s, timestamp, 0.0, vSpeed);
        if (preRunCache[strappedSide]?.length==0) continue;
        double strappedSideRollAbs = preRunCache[strappedSide]?.last['Roll_deg'].abs();
        if (isGlobalFallLocked) {
          // 恢复逻辑：双脚姿态回归稳定
          bool timeReady = currentTime
              .difference(fallDataStartTime!)
              .inSeconds >= 10;
          if (strappedSideRollAbs < 20.0) {
            // 如果角度在安全范围内，累加稳定计数
            stableRollCounter = stableRollCounter + 1;
          } else {
            // 一旦超出范围，计数器重置，重新开始计算 3 秒
            stableRollCounter = 0;
          }
          bool posReady = stableRollCounter >= 200;
          if (timeReady && posReady) {
            isGlobalFallLocked = false;
            resetFallWindows();
          }
        }
        else {
          // 摔倒计数逻辑
          if (strappedSideRollAbs > 40.0) {
            fallTimeCounter = fallTimeCounter + 1;
            maxRollInWindow[side] = max(maxRollInWindow[side]!, strappedSideRollAbs);
          }
          else {
            resetFallWindows();
          }
          // 触发判定
          if (fallTimeCounter >= 300 && maxRollInWindow[strappedSide]! > 60.0) {
            var strappedSidedata = preRunCache[strappedSide]!;
            var freeSidedata = preRunCache[freeSide]!;
            if (strappedSidedata.length == 0 || freeSidedata.length == 0) {print("runDataBuffer is empty!!!");break;}
            // 确定回溯范围：取最近的 500 帧（5秒）
            List<double> pWindow = freeSidedata.map((
                e) => e['Pitch_deg'] as double).toList();
            List<double> rWindow = strappedSidedata.map((
                e) => e['Roll_deg'] as double).toList();
            double freePitchRange = pWindow.reduce(max) - pWindow.reduce(min);
            double strappedRollRange = rWindow.reduce(max) -
                rWindow.reduce(min);
            //print("195 $strappedRollRange, $freePitchRange");
            if (strappedRollRange > 70.0 && freePitchRange > 60.0) {
              isGlobalFallLocked = true;
              fallDataStartTime = currentTime;
              fallCount++;

              return {
                "event": "fall",
                "timestamp": timestamp,
                // "details": "固定脚翻转:${strappedRollRange.toStringAsFixed(
                //     1)}°, 自由脚摆动:${freePitchRange.toStringAsFixed(1)}°"
              };
            }
          }
        }
      }
      else {
        resetFallWindows();
      }
    }
    return null;
  }

  void resetFallWindows() {
    maxRollInWindow.updateAll((k, v) => -double.infinity);
    fallTimeCounter = 0;
    stableRollCounter = 0;
  }
}

void main() async {
  final streamer = SnowboardStreamerSkatingJturn(leftBindingAngle: 15.0, rightBindingAngle: -15.0, isLeftLead: true);

  // 请在此指定唯一的输入文件
  final String inputFilePath = "/home/user/下载/sensordata/0302/extracted/hourentp/extracted_13_30_00.txt";//'addside_15_26_00.txt';//'/home/user/下载/sensordata/0224/extracted/danjiao/extracted_16_50_14.txt';// //'beginner/extracted_14_51_33.txt';//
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