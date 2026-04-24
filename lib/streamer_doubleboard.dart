import 'madgwick_filter.dart';
import 'sensor_parser_double.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'analysis_double.dart';

// ==========================================
// 常量与枚举
// ==========================================
enum SkiStatus { idle, descending, lifting, others, end }

// ==========================================
// 状态监控
// ==========================================
class SnowboardStreamerDoubleBoard {
  // 文件 IO
  IOSink? currentRunSink;
  String? runStartTimeStr;
  late String outputDir = "./ski_0413_lishi";

  // 基准高度与速度，用于同步给没有气压计的左脚
  double masterFilteredAlt = 0.0;
  double masterVSpeed = 0.0;

  final parser = SnowSensorParserDoubleBoard();
  final analyzer = SkiRunAnalyzerDouble();
  final Map<String, MadgwickFilter> filters = {};

  // 使用 ListQueue 实现固定长度的滚动窗口
  final Map<String, ListQueue<Map<String, dynamic>>> preRunCache = {
    'LEFT': ListQueue<Map<String, dynamic>>(),
    'RIGHT': ListQueue<Map<String, dynamic>>()
  };
  // 缓存容量：7秒 * 100Hz = 700帧
  final int CACHE_SIZE = 700;
  // 分别缓存左脚和右脚的滑行数据
  final Map<String, List<Map<String, dynamic>>> runDataBuffer = {
    'LEFT': [],
    'RIGHT': []
  };
  // 存储每个侧（LEFT/RIGHT）的陀螺仪 X, Y, Z 轴零漂
  final Map<String, List<double>> gyroBias = {
    'LEFT': [0.0, 0.0, 0.0],
    'RIGHT': [0.0, 0.0, 0.0]
  };
  // 采样累加器，用于计算平均值
  final Map<String, List<double>> biasAccumulator = {
    'LEFT': [0.0, 0.0, 0.0],
    'RIGHT': [0.0, 0.0, 0.0]
  };
  final Map<String, int> biasSampleCount = {'LEFT': 0, 'RIGHT': 0};

  final Map<String, List<double>> preRawAcc = {};
  final Map<String, double> prevYaws = {};
  final Map<String, double> cumulativeYaws = {};

  // 状态机与初始化变量
  final Map<String, ListQueue<double>> altQueue = {};
  final Map<String, double> verticalSpeed = {};
  final Map<String, SkiStatus> currentStatus = {};
  final Map<String, int> descendingCount = {};
  final Map<String, int> liftingCount = {};
  final Map<String, int> staticDurationCounter = {}; // 深度静止计数器

  Map<String, bool> isProcessingRun = {'LEFT':false, 'RIGHT':false};

  // 用于双脚同步性检测的变量
  final Map<String, List<double>> latestGyro = {"LEFT": [0,0,0], "RIGHT": [0,0,0]};
  int outOfSyncCounter = 0; // 不同步计数器

  final Map<String, double> runStartYaw = {'LEFT': 0.0, 'RIGHT': 0.0};
  bool hasCheckedUturn = false;

  //final Map<String, SensorSample> lastIdleSample = {};
  final Map<String, double> runStartAlt = {};
  //final Map<String, String> lastIdleTimeMap = {};
  final Map<String, String> lastProcessedStartTime = {'LEFT': "", 'RIGHT': ""};

  final int packetRate = 16;
  final int packetsPerSecond = 6; // 大约每秒 6.25 个包

  static const int sampleRate = 100;
  final int windowSize = 10 * sampleRate;

  bool isFinalizing = false;
  String? actualRunStartTime; // 用于记录滑行开始的那个时间戳
  double totalDrop = 0.0;

  SnowboardStreamerDoubleBoard() {
    outputDir = getOutputDirectory();
    Directory(outputDir).createSync(recursive: true);
  }
  String getOutputDirectory() {
    if (Platform.isAndroid || Platform.isIOS) {
      // 移动平台使用应用文档目录
      return '${Directory.systemTemp.path}/ski_doubleboard';
    } else {
      return outputDir; // 桌面平台使用当前目录
    }
  }
  Iterable<String> getCurrentSides() => currentStatus.keys;
  SkiStatus getStatusOf(String side) => currentStatus[side] ?? SkiStatus.others;
  double getVerticalSpeedOf(String side) => verticalSpeed[side] ?? 0.0;
  double getAltitudeOf(String side) => (altQueue[side]?.isNotEmpty ?? false) ? getMovingAverage(side, 20) : 0.0;

  Map<String, double> poseFromAccel(double ax, double ay, double az) {
    double norm = sqrt(ax * ax + ay * ay + az * az);

    double axN = ax / norm;
    double ayN = ay / norm;
    double azN = az / norm;

    double roll = atan2(ayN, azN);
    double pitch = asin(-axN);
    return {
      'roll': roll * 180 / pi,
      'pitch': pitch * 180 / pi,
    };
  }

  // 判断过去 4 秒是否在平地走路
  bool isWalking(String side) {
    var queue = altQueue[side];
    if (queue == null || queue.length < 30) return false; // 数据不足 4 秒

    // 提取最近 4 秒的高度数据
    List<double> recentAlts = queue.toList().sublist(queue.length - 30);

    // 计算这段时间内的总落差
    double maxAlt = recentAlts.reduce(max);
    double minAlt = recentAlts.reduce(min);
    double range = maxAlt - minAlt;

    // 如果 4 秒内高度起伏极小（例如小于 0.3 米），说明没有明显的坡度下降，处于平地或走路状态
    return range < 0.15;
  }

  Future<Map<String, dynamic>?> processHexLine(String hex, String timestamp) async {
    if (isFinalizing) return null;
    hex = hex.replaceAll(RegExp(r'\s+'), '');
    if (hex.length < 960) return null;
    Uint8List bytes = Uint8List.fromList(List.generate(hex.length ~/ 2, (i) => int.parse(hex.substring(i * 2, i * 2 + 2), radix: 16)));

    List<SensorSample> samples = parser.parsePacket(bytes);
    if (samples.isEmpty) return null;
    String side = samples[0].source;

    initialSideStateIfNeed(side, samples[0]);
    // TODO: 不计算零漂？零漂计算不对反而会更差？
    for (var s in samples) {
      s.gyrDPS[0] -= gyroBias[side]![0];
      s.gyrDPS[1] -= gyroBias[side]![1];
      s.gyrDPS[2] -= gyroBias[side]![2];
    }
    SensorSample firstSample = samples[0];

    latestGyro[side] = firstSample.gyrDPS; // 更新当前侧的陀螺仪数据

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

    // -----------------------------------------------------------------------
    // 将处理好的数据（包括样本、时间戳、高度、速度）推入缓存
    // -----------------------------------------------------------------------
    // 注意：这里是在 Status 判断之前存入，保证缓存始终包含“最新”的数据
    for (var s in samples) {
      preRunCache[side]!.addLast({
        'sample': s,           // 已经是减去零漂后的样本
        'timestamp': timestamp,
        'alt': filteredAlt,    // 当前包对应的滤波高度
        'vSpeed': vSpeed       // 当前包对应的垂直速度
      });
      // 保持缓存大小不超过 700 (7秒)
      if (preRunCache[side]!.length > CACHE_SIZE) {
        preRunCache[side]!.removeFirst();
      }
    }
    // 状态判断与初始化检查
    updateSkiStatus(side, firstSample, vSpeed);

    totalDrop = (runStartAlt[side]! - filteredAlt);

    if (currentStatus[side] == SkiStatus.descending && isProcessingRun[side]==false) {
      String startTime = timestamp;
      // String startTime;
      // if (lastIdleTimeMap[side] =="") {
      //   startTime = timestamp;
      // }
      // else {
      //   startTime = lastIdleTimeMap[side]!;
      // }
      // if (lastProcessedStartTime[side] == startTime) {
      //   // 如果这次检测到的开始时间与上次完全一样，说明是重复触发，不做处理
      //   //print("176 检测到的开始时间与上次完全一样:startTime$startTime, timestamp:$timestamp");
      //   return null;
      // }
      isProcessingRun['LEFT'] = true;
      //lastProcessedStartTime['LEFT'] = startTime; // 成功触发，更新记录
      runDataBuffer['LEFT']?.clear(); // 清空本次滑行数据容器
      isProcessingRun['RIGHT'] = true;
      //lastProcessedStartTime['RIGHT'] = startTime; // 成功触发，更新记录
      runDataBuffer['RIGHT']?.clear(); // 清空本次滑行数据容器
      actualRunStartTime = startTime;
      runStartAlt['LEFT'] = filteredAlt;
      runStartAlt['RIGHT'] = filteredAlt;

      var cache = preRunCache['LEFT']!;
      if (cache.isNotEmpty) {
        // 使用 7秒前（缓存最旧）的那一帧数据来初始化姿态
        // 此时滑雪者通常还处于相对静止或动作刚开始的状态，初始化最准
        var startItem = cache.first;
        SensorSample initSample = startItem['sample'];
        reInitializePose('LEFT', initSample);
      } else {
        reInitializePose('LEFT', samples[0]);
      }
      cache = preRunCache['RIGHT']!;
      if (cache.isNotEmpty) {
        // 使用 7秒前（缓存最旧）的那一帧数据来初始化姿态
        // 此时滑雪者通常还处于相对静止或动作刚开始的状态，初始化最准
        var startItem = cache.first;
        SensorSample initSample = startItem['sample'];
        reInitializePose('RIGHT', initSample);
      } else {
        reInitializePose('RIGHT', samples[0]);
      }
      print("start skii at $side from $startTime decending time $timestamp");
    }
    else if (isProcessingRun[side]==true) {
      // 滑行初期 180 度掉头判定
      if (!hasCheckedUturn) {
        var rpy = filters[side]!.getBoardRPY();
        double currentYaw = handleYawUnwrap(side, rpy['yaw']!);
        double yawDiff = (currentYaw - runStartYaw[side]!).abs();

        // 如果在滑行初期（落差较小时）Yaw 变化接近 180 度
        if (yawDiff > 150.0) {//&& yawDiff < 190.0
          print("🔄 检测到滑行初期掉头 (${yawDiff.toStringAsFixed(1)}°)，判定为假滑行，重置起点。");

          // 终止当前错误滑行并重新初始化
          isProcessingRun['LEFT'] = false;
          isProcessingRun['RIGHT'] = false;
          runDataBuffer['LEFT']?.clear();
          runDataBuffer['RIGHT']?.clear();
          runStartAlt[side] = filteredAlt;
          return null; // 退出当前处理
        }

        // 如果落差已经超过 2.5 米且未掉头，认为通过了“掉头区”，停止监测以节省性能
        if (totalDrop > 2.5) {
          hasCheckedUturn = true;
        }
      }
      if (currentStatus[side] == SkiStatus.lifting) {
        // 如果落差大于 8m，确认为一趟有效滑行
        if (totalDrop > 8.0) {
          isFinalizing = true;
          Map<String, dynamic>? report = await finalizeRun(timestamp);
          isFinalizing = false; // 解锁
          isProcessingRun['LEFT'] = false;
          isProcessingRun['RIGHT'] = false;
          runDataBuffer['LEFT']?.clear();
          runDataBuffer['RIGHT']?.clear();
          return report;
        }
        print("drop is less than 8 :$totalDrop");
        isProcessingRun['LEFT'] = false;
        isProcessingRun['RIGHT'] = false;
        runDataBuffer['LEFT']?.clear();
        runDataBuffer['RIGHT']?.clear();
      }
    }

    // --- 3. 姿态解算 (仅在滑行期间运行) ---
    if (isProcessingRun[side] == true && preRunCache[side]!.length >= 16) {
      for (int i = 0; i < packetRate; i++) {
        var s = preRunCache[side]?.removeFirst();
        if (s != null) {
          runPoseEstimation(
              side, s["sample"], s["timestamp"], s["alt"], s["vSpeed"]);
        }
      }
    }
  }

  void updateSkiStatus(String side, SensorSample s, double vSpeed) {
    double gyroMag = sqrt(pow(s.gyrDPS[0], 2) + pow(s.gyrDPS[1], 2) + pow(s.gyrDPS[2], 2));
    double accMag = sqrt(pow(s.accG[0], 2) + pow(s.accG[1], 2) + pow(s.accG[2], 2));

    // 跳躍/劇烈顛簸過濾：在空中或衝擊時不變更狀態
    if (accMag > 2.8 || accMag < 0.2) return;

    // --- 2. 狀態切換與持續性判斷 ---
    if (vSpeed < -0.02 && currentStatus[side] != SkiStatus.lifting) {
      // 下降趨勢
      descendingCount[side] = (descendingCount[side] ?? 0) + 1;
      liftingCount[side] = 0;
      staticDurationCounter[side] = 0;
      if (descendingCount[side]! >= (300 / packetRate).round()) currentStatus[side] = SkiStatus.descending;
    }
    // 这里判断上升的阈值非常重要！！！vSpeed > 0.1可能高了？
    else if (vSpeed > 0.03 && currentStatus[side] != SkiStatus.descending) {
      // 上升趨勢 (纜車)
      liftingCount[side] = (liftingCount[side] ?? 0) + 1;
      descendingCount[side] = 0;
      staticDurationCounter[side] = 0;
      if (liftingCount[side]! >= (300 / packetRate).round()) currentStatus[side] = SkiStatus.lifting;
    }
    else {
      // 速度平緩區
      descendingCount[side] = 0;
      liftingCount[side] = 0;

      // --- 核心修改：只有滿足深度靜止 1 秒，才設置狀態為 IDLE ---
      bool isDeepStatic = (gyroMag < 5.0) && ((accMag - 1.0).abs() < 0.05)&& (vSpeed.abs() < 0.02); // && (vSpeed.abs() < 0.02)
      if (isDeepStatic) {
        staticDurationCounter[side] = (staticDurationCounter[side] ?? 0) + 1;
        // 我们在静止状态的前 100 个采样点（约 1 秒）进行均值计算
        if (staticDurationCounter[side]! > 2 && staticDurationCounter[side]! < 102) {
          biasAccumulator[side]![0] += s.gyrDPS[0];
          biasAccumulator[side]![1] += s.gyrDPS[1];
          biasAccumulator[side]![2] += s.gyrDPS[2];
          biasSampleCount[side] = (biasSampleCount[side] ?? 0) + 1;

          // 当收集够 100 个点时，更新真正的零漂值
          if (biasSampleCount[side]! == 100) {
            gyroBias[side]![0] = biasAccumulator[side]![0] / 100.0;
            gyroBias[side]![1] = biasAccumulator[side]![1] / 100.0;
            gyroBias[side]![2] = biasAccumulator[side]![2] / 100.0;
            //print("🎯 [BIAS CALIBRATED] $side Gyro Bias: ${gyroBias[side]}");
            // 只要一旦离开静止状态，重置累加器，以便下次静止时重新校准（应对温度变化引起的温漂）
            biasAccumulator[side] = [0.0, 0.0, 0.0];
            biasSampleCount[side] = 0;
          }
        }
        if (staticDurationCounter[side]! >= 6) {
          currentStatus[side] = SkiStatus.idle;
        } else{

          // 在未滿 1 秒前，若之前不是 IDLE，則保持 OTHERS
          if (currentStatus[side] != SkiStatus.idle) {
            currentStatus[side] = SkiStatus.others;
          }
        }
      }
      else if (currentStatus[side] == SkiStatus.idle){
        // 不滿足靜止條件，重置計數器並設為 OTHERS (除非目前已經在滑行或上升中)
        staticDurationCounter[side] = 0;
        currentStatus[side] = SkiStatus.others;
      }
    }
  }
  // --- 工具函数 ---
  double getMovingAverage(String side, int count) {
    var list = altQueue[side]!.toList();
    int take = min(count, list.length);
    return list.sublist(list.length - take).reduce((a, b) => a + b) / take;
  }

  double getMovingAverageAtOffset(String side, int offset, int count) {
    var list = altQueue[side]!.toList();
    int idx = list.length - offset;
    if (idx < count) return list[0];
    double sum = 0;
    for (int i = 0; i < count; i++) sum += list[idx - i];
    return sum / count;
  }

  void initialSideStateIfNeed(String side, SensorSample s) {
    if (!filters.containsKey(side)) {
      filters[side] = MadgwickFilter();
      altQueue[side] = ListQueue<double>();
      verticalSpeed[side] = 0.0;
      preRawAcc[side] = [s.accG[0], s.accG[1], s.accG[2]];
      prevYaws[side] = 0.0;
      cumulativeYaws[side] = 0.0;
      currentStatus[side] = SkiStatus.idle;
      staticDurationCounter[side] = 0;
      reInitializePose(side, s);
      runStartAlt[side] = 0.0;

      // 如果 side 是新的（比如未定义的设备），为其初始化零漂补偿值
      if (!gyroBias.containsKey(side)) {
        gyroBias[side] = [0.0, 0.0, 0.0];
        biasAccumulator[side] = [0.0, 0.0, 0.0]; // 同时初始化累加器
        biasSampleCount[side] = 0;
      }
    }
  }

  void reInitializePose(String side, SensorSample s) {
    filters[side]!.initializeFromAccel(s.accG[0], s.accG[1], s.accG[2]);
    var rpy = filters[side]!.getRPY();
    prevYaws[side] = rpy['yaw']!;
    cumulativeYaws[side] = 0.0;
  }

  double handleYawUnwrap(String side, double currentYaw) {
    double diff = currentYaw - prevYaws[side]!;
    if (diff > 180) cumulativeYaws[side] = cumulativeYaws[side]! - 360;
    else if (diff < -180) cumulativeYaws[side] = cumulativeYaws[side]! + 360;
    prevYaws[side] = currentYaw;
    return currentYaw+cumulativeYaws[side]!;
  }

  double calculateAltitudeFromPressure(double pressureHpa) => 44330.0 * (1 - pow(pressureHpa / 1013.25, 1.0 / 5.255));

  void runPoseEstimation(String side, SensorSample s, String timestamp, double alt, double vSpeed) {
    var filter = filters[side]!;
    //   // 对加速度进行平滑
    double axF = 0.2 * s.accG[0] + 0.8 * preRawAcc[side]![0];
    double ayF = 0.2 * s.accG[1] + 0.8 * preRawAcc[side]![1];
    double azF = 0.2 * s.accG[2] + 0.8 * preRawAcc[side]![2];
    preRawAcc[side] = [s.accG[0], s.accG[1], s.accG[2]];

    filter.update6DOF(s.gyrDPS[0] * pi / 180, s.gyrDPS[1] * pi / 180, s.gyrDPS[2] * pi / 180, axF, ayF, azF);
    var rpy = filter.getBoardRPY();

    runDataBuffer[side]!.add({
      'Timestamp': timestamp,
      'Roll_deg': rpy['roll']!,//.toStringAsFixed(2),
      'Pitch_deg': rpy['pitch']!,//.toStringAsFixed(2),
      'Yaw_deg': handleYawUnwrap(side, rpy['yaw']!),//.toStringAsFixed(2),
      'Altitude': alt,//.toStringAsFixed(2),
      'Acc_X_g':axF,//.toStringAsFixed(2),
      'Acc_Y_g':ayF,//.toStringAsFixed(2),
      'Acc_Z_g':azF,//.toStringAsFixed(2),
      'Gyr_X':s.gyrDPS[0],
      'Gyr_Y':s.gyrDPS[1],
      'Gyr_Z':s.gyrDPS[2],
      'magGauss_X':s.magGauss[0],
      'magGauss_Y':s.magGauss[1],
      'magGauss_Z':s.magGauss[2],
    });
  }
  // 辅助方法：结束并保存滑行
  Future <Map<String, dynamic>?> finalizeRun(String endTimeStr) async {
    String endTime = endTimeStr.replaceAll(':', '-');
    saveSideDataToCSV('LEFT', endTime);
    saveSideDataToCSV('RIGHT', endTime);
    Map<String, dynamic> finalReport = await analyzer.analyzeDoubleRun(
        leftData:runDataBuffer['LEFT']!, rightData:runDataBuffer['RIGHT']!);
    if (finalReport.isEmpty) return null;
    if (finalReport['summary']['duration'] < 9) return null;
    finalReport['summary']["totalDrop"] = totalDrop;
    String startTimeStr = actualRunStartTime ?? "00:00:00";
    String startFixed = startTimeStr.split('.').first;

    DateTime startDt = DateTime.parse("2026-01-01 " + startTimeStr);
    double durationSeconds = finalReport['summary']['duration'];
    DateTime endDt = startDt.add(Duration(milliseconds: (durationSeconds * 1000).toInt()));
    String endFixed = endDt.toIso8601String().split('T').last.split('.').first;
    finalReport['summary']['startTime'] = startFixed;
    finalReport['summary']['endTime'] = endFixed;
    return finalReport;
  }

  void saveSideDataToCSV(String side, String end) {
    if (runDataBuffer[side]!.isEmpty) return;

    String fileName = "$outputDir/${side}_run_${end}.csv";
    final file = File(fileName);
    final sink = file.openWrite();
    sink.writeln("Timestamp,Roll_deg,Pitch_deg,Yaw_deg,Altitude,Acc_X_g,Acc_Y_g,Acc_Z_g,magGauss_X,magGauss_Y,magGauss_Z");
    for (var r in runDataBuffer[side]!) {
      sink.writeln("${r['Timestamp']},${r['Roll_deg'].toStringAsFixed(2)},${r['Pitch_deg'].toStringAsFixed(2)},${r['Yaw_deg'].toStringAsFixed(2)},${r['Altitude'].toStringAsFixed(2)},${r['Acc_X_g'].toStringAsFixed(2)},${r['Acc_Y_g'].toStringAsFixed(2)},${r['Acc_Z_g'].toStringAsFixed(2)},${r['magGauss_X'].toStringAsFixed(2)},${r['magGauss_Y'].toStringAsFixed(2)},${r['magGauss_Z'].toStringAsFixed(2)}");//
    }
    sink.close();
    print("📁 Exported $side CSV: $fileName");
  }
}

// ==========================================
// 5. Main
// ==========================================
void main() async {
  final streamer = SnowboardStreamerDoubleBoard();
  final idRegExp = RegExp(r'\[(?<timestamp>\d{2}:\d{2}:\d{2}\.\d{3})\]\s+数据\s+--\s+(?<device_id>[A-Za-z0-9_]+)=.*');
  final hexRegExp = RegExp(r'HEX:\s+(?<hex_data>[0-9A-F\s]+)', caseSensitive: false);

  final inputFile = File('/home/user/下载/sensordata/0413/extracted/lishi/extracted_15_38_00.txt');
  if (!await inputFile.exists()) { print("Error: sensor_log.txt not found"); return; }

  String? currentTimestamp;

  final lines = inputFile.openRead().transform(utf8.decoder).transform(const LineSplitter());

  await for (var line in lines) {
    var idMatch = idRegExp.firstMatch(line);
    if (idMatch != null) { currentTimestamp = idMatch.namedGroup('timestamp'); continue; }
    var hexMatch = hexRegExp.firstMatch(line);
    if (hexMatch != null && currentTimestamp != null) {
      String? hexData = hexMatch.namedGroup('hex_data');
      if (hexData != null) {
        // 只有当 hexData 确实不为 null 时才调用
        Map<String, dynamic>? result = await streamer.processHexLine(hexData, currentTimestamp);
        if (result !=null) {
          print("最终结果:$result");
        }
      }

      currentTimestamp = null;
    }
  }
}