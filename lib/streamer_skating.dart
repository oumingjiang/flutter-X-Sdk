import 'utils.dart';
import 'sensor_parser.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'streamer.dart';
import 'streamer_skatingjturn.dart';

class SnowboardStreamerSkating extends SnowboardStreamerSkatingJturn {
  // 用于追踪自由脚 Roll > 0 的持续帧数
  int freeFootPositiveRollCounter = 0;
  bool skatingStarted = false;
  SnowboardStreamerSkating({
    required double leftBindingAngle,
    required double rightBindingAngle,
    required bool isLeftLead,
  }) : super(
    leftBindingAngle: leftBindingAngle,
    rightBindingAngle: rightBindingAngle,
    isLeftLead: isLeftLead,
  );

  // @override
  // Future<Map<String, dynamic>> finalizeRun(String endTimeStr) async {
  //   return {
  //     "event": "runEnd",
  //     "timestamp": endTimeStr,
  //     "fallCount":fallCount,
  //   };
  // }

  bool _detectSkatingStart(String timestamp) {
    // 确保左右脚缓存中都有足够的数据进行 4s 以上的跨度分析
    if (preRunCache['LEFT']!.length < 400 ||
        preRunCache['RIGHT']!.length < 400) return false;

    // 根据滑行习惯确定固定脚和自由脚
    String strappedSide = isLeftLead ? 'LEFT' : 'RIGHT';
    String freeSide = isLeftLead ? 'RIGHT' : 'LEFT';

    // 取出最新的数据帧进行判断
    var strappedLastFrame = preRunCache[strappedSide]!.last;
    var freeLastFrame = preRunCache[freeSide]!.last;

    double fixedRoll = strappedLastFrame['Roll_deg'] ?? 0.0;
    double freeRoll = freeLastFrame['Roll_deg'] ?? 0.0;

    // 1. 检查固定脚特征：Roll 在正负 15 度范围内波动
    bool fixedFootIsSteady = fixedRoll.abs() <= 15.0;

    // 2. 检查自由脚特征：Roll 持续大于 0 度
    if (freeRoll > 0) {
      freeFootPositiveRollCounter++;
    } else {
      freeFootPositiveRollCounter = 0; // 一旦小于等于 0 则重置计数
    }

    // 3. 检查自由脚是否在“抖动”
    // 取自由脚最近 50 帧计算方差来判断抖动特征
    List<double> recentFreeRolls = preRunCache[freeSide]!
        .skip(preRunCache[freeSide]!.length - 50)
        .map((e) => e['Roll_deg'] as double)
        .toList();

    double freeRollStd = _calculateStdDev(recentFreeRolls);

    bool freeFootIsShaking = freeRollStd > 2.0; // 设定抖动阈值

    // 4. 综合判定单脚滑行开始
    if (fixedFootIsSteady && freeFootIsShaking) {//&& freeFootPositiveRollCounter >= 200
      //print("freeFootPositiveRollCounter:$freeFootPositiveRollCounter");
      if (!skatingStarted) {
        skatingStarted = true;
        print("🚀 [检测到单脚滑行开始] 自由脚($freeSide)已持续抬起 4s，固定脚($strappedSide)平稳。时间: $timestamp");
        return true;
      }
    }

    return false;
  }

  double _calculateStdDev(List<double> data) {
    if (data.isEmpty) return 0.0;
    double mean = data.reduce((a, b) => a + b) / data.length;
    double variance = data.map((x) => pow(x - mean, 2)).reduce((a, b) => a + b) / data.length;
    return sqrt(variance);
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

        // double filteredAlt = getMovingAverage(side, 3);
        // double totalDrop = (runStartAlt[side] ?? 0.0) - filteredAlt;
        //print("totalDrop:$totalDrop");
        if (totalDrop > 8) {
          // Call the overridden finalized function
          result = await finalizeRun(timestamp);
          fallCount = 0;
        }

        // Cleanup buffers
        preRunCache['LEFT']?.clear();
        preRunCache['RIGHT']?.clear();

        isFinalizing = false; // [Unlock]
        return result;
      }
    }

    if (_detectSkatingStart(timestamp) == true) {
      return {
        "event": "skatingStart",
        "timestamp": timestamp,
      };
    }
    // 假设：单脚滑行时，固定脚是前脚 (isLeftLead ? 'LEFT' : 'RIGHT')
    String strappedSide = isLeftLead ? 'LEFT' : 'RIGHT';
    String freeSide = isLeftLead ? 'RIGHT' : 'LEFT';

    isProcessingRun[side] = true;
    for (var s in samples) {
      s.gyrDPS[0] -= gyroBias[side]![0];
      s.gyrDPS[1] -= gyroBias[side]![1];
      s.gyrDPS[2] -= gyroBias[side]![2];

      if (runStartAlt[side] == 0) runStartAlt[side] = filteredAlt;
      double currentRoll = runPoseEstimation(
          side, s, timestamp, 0.0, vSpeed);
      if (preRunCache[strappedSide]?.length==0)continue;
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
          if (strappedSidedata.length == 0 || freeSidedata.length == 0) {print("preRunCache is empty!!!");break;}
          // 确定回溯范围：取最近的 500 帧（5秒）
          List<double> pWindow = freeSidedata.map((
              e) => e['Pitch_deg'] as double).toList();
          List<double> rWindow = strappedSidedata.map((
              e) => e['Roll_deg'] as double).toList();
          double freePitchRange = pWindow.reduce(max) - pWindow.reduce(min);
          double strappedRollRange = rWindow.reduce(max) -
              rWindow.reduce(min);
          print("195 $strappedRollRange, $freePitchRange");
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
    return null;
  }
}

void main() async {
  final streamer = SnowboardStreamerSkating(leftBindingAngle: 15.0, rightBindingAngle: -15.0, isLeftLead: true);

  // 请在此指定唯一的输入文件
  final String inputFilePath = '/home/user/下载/sensordata/0302/extracted/danjiaopd/extracted_14_41_45.txt';//'addside_15_26_00.txt'; //'beginner/extracted_14_51_33.txt';//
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