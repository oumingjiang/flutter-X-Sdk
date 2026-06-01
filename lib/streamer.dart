import 'madgwick_filter.dart';
import 'sensor_parser.dart';
import 'dart:math';
import 'dart:typed_data';
import 'dart:io';
import 'dart:convert';
import 'dart:collection';
import 'analysis.dart';

// ==========================================
// 常量与枚举
// ==========================================
enum SkiStatus { idle, descending, lifting, others, end }

// ==========================================
// 状态监控
// ==========================================
class SnowboardStreamer {
  // 文件 IO
  IOSink? currentRunSink;
  String? runStartTimeStr;
  late String outputDir = "./ski_0528_danban";
  // 基准高度与速度，用于同步给没有气压计的左脚
  String? activePressureSide;
  double masterFilteredAlt = 0.0;
  double masterVSpeed = 0.0;

  final parser = SnowSensorParser();
  final analyzer = SkiRunAnalyzer();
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
  // 检测是否走路的变量
  //final Map<String, ListQueue<double>> walkingWindow = {'LEFT': ListQueue(), 'RIGHT': ListQueue()};
  final Map<String, double> runStartYaw = {'LEFT': 0.0, 'RIGHT': 0.0};
  bool hasCheckedUturn = false;

  //final Map<String, SensorSample> lastIdleSample = {};
  final Map<String, double> runStartAlt = {};
  //final Map<String, String> lastIdleTimeMap = {};
  //final Map<String, String> lastProcessedStartTime = {'LEFT': "", 'RIGHT': ""};

  final double leftBindingAngle;
  final double rightBindingAngle;
  final bool isLeftLead; // 是否左脚前

  final int packetRate = 16;
  final int packetsPerSecond = 6; // 大约每秒 6.25 个包

  static const int sampleRate = 100;
  final int windowSize = 10 * sampleRate; //10秒窗口

  bool isFinalizing = false;
  String? actualRunStartTime; // 用于记录滑行开始的那个时间戳
  double totalDrop = 0.0;

  //SnowboardStreamer({required this.leftBindingAngle, required this.rightBindingAngle, required this.isLeftLead});
  SnowboardStreamer({required this.leftBindingAngle, required this.rightBindingAngle, required this.isLeftLead}) {
    outputDir = getOutputDirectory();
    Directory(outputDir).createSync(recursive: true);
  }
  String getOutputDirectory() {
    if (Platform.isAndroid || Platform.isIOS) {
      // 移动平台使用应用文档目录
      return '${Directory.systemTemp.path}/ski_singleboard';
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

  Future<Map<String, dynamic>?> processHexLine(String hex, String timestamp) async {
    if (isFinalizing) return null;
    hex = hex.replaceAll(RegExp(r'\s+'), '');
    if (hex.length < 960) return null;
    Uint8List bytes = Uint8List.fromList(List.generate(hex.length ~/ 2, (i) => int.parse(hex.substring(i * 2, i * 2 + 2), radix: 16)));

    List<SensorSample> samples = parser.parsePacket(bytes);
    if (samples.isEmpty) return null;
    String side = samples[0].source;

    if (side!='LEFT'&&side!='RIGHT') {
      print("side is not set $side");
      return null;
    }
    initialSideStateIfNeed(side, samples[0]);
    SensorSample firstSample = samples[0];
    // 计算当前数据包中有效样本的平均值 (过滤 0 值) ---
    double sumPress = 0;
    int pressCount = 0;
    
    for (var s in samples) {
      // 气压均值计算 (过滤 0)
      if (s.press > 0) {
        sumPress += s.press;
        pressCount++;
      }
    }

    // 计算最终稳健值
    double avgPress = pressCount > 0 ? sumPress / pressCount : 0.0;
    // --- 2. 稳健的气压锁定与过滤逻辑 ---
    if (activePressureSide == null && avgPress > 0) {
      activePressureSide = side;
      print("🎯 [传感器锁定] 检测到有效气压源并锁定至: $activePressureSide");
    }

    if (avgPress > 0 && side == activePressureSide) {
      // 使用包均值计算高度，而非首个样本
      double rawAlt = calculateAltitudeFromPressure(avgPress / 100);

      altQueue[side]!.addLast(rawAlt);

      if (altQueue[side]!.length > (windowSize / packetRate)) {
        altQueue[side]!.removeFirst();
      }

      masterFilteredAlt = getMovingAverage(side, 3);

      if (altQueue[side]!.length > 6) {
        double oldAlt1s = getMovingAverageAtOffset(side, 6, 3);
        masterVSpeed = (masterFilteredAlt - oldAlt1s);
      }
      //print("168 $timestamp, avgPress:$avgPress vSpeed:$masterVSpeed, side:$side");
    }

    // 无论哪只脚的数据，状态判断和缓存都使用右脚算出的 master 值
    double vSpeed = masterVSpeed;
    double filteredAlt = masterFilteredAlt;
    // 1s 间隔计算垂直速度
    verticalSpeed[side] = vSpeed;

    // TODO: 不计算零漂？零漂计算不对反而会更差？
    for (var s in samples) {
      s.gyrDPS[0] -= gyroBias[side]![0];
      s.gyrDPS[1] -= gyroBias[side]![1];
      s.gyrDPS[2] -= gyroBias[side]![2];
    }

    latestGyro[side] = firstSample.gyrDPS; // 更新当前侧的陀螺仪数据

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

    if (currentStatus[side] == SkiStatus.descending && isProcessingRun[side] == false) {
      String startTime = timestamp;
      runStartAlt[side] = filteredAlt;
      
      isProcessingRun[side] = true;
      actualRunStartTime = startTime;
      runDataBuffer[side]?.clear(); // 清空本次滑行数据容器


      var cache = preRunCache[side]!;
      if (cache.isNotEmpty) {
        // 使用 7秒前（缓存最旧）的那一帧数据来初始化姿态
        // 此时滑雪者通常还处于相对静止或动作刚开始的状态，初始化最准
        var startItem = cache.first;
        SensorSample initSample = startItem['sample'];
        reInitializePose(side, initSample);
      } else {
        reInitializePose(side, samples[0]);
      }
      print("start skii at $side from $startTime decending time $timestamp");
    }
    else if (isProcessingRun[side] == true) {
      // [核心逻辑] 滑行初期 180 度掉头判定
      if (!hasCheckedUturn) {
        var rpy = filters[side]!.getBoardRPY();
        double currentYaw = handleYawUnwrap(side, rpy['yaw']!);
        double yawDiff = (currentYaw - runStartYaw[side]!).abs();
        totalDrop = (runStartAlt[side]! - filteredAlt);
        // 如果在滑行初期（落差较小时）Yaw 变化接近 180 度
        if (yawDiff > 170.0 && yawDiff < 190.0) {
          print("🔄 检测到滑行初期掉头 (${yawDiff.toStringAsFixed(
              1)}°)，判定为假滑行，重置起点。");

          // 终止当前错误滑行并重新初始化
          hasCheckedUturn = true;
          // isProcessingRun['LEFT'] = false;
          // isProcessingRun['RIGHT'] = false;
          runDataBuffer['LEFT']?.clear();
          runDataBuffer['RIGHT']?.clear();
          return null; // 退出当前处理
        }

        // 如果落差已经超过 2.5 米且未掉头，认为通过了“掉头区”，停止监测以节省性能
        if (totalDrop > 1.5) {
          hasCheckedUturn = true;
        }
      }
      if (currentStatus[side] == SkiStatus.end || currentStatus[side] == SkiStatus.lifting) {
        totalDrop = (runStartAlt[side] ?? 0.0) - filteredAlt;
        // 如果落差大于 8m，确认为一趟有效滑行
        if (totalDrop > 8.0) {//
          isFinalizing = true;
          Map<String, dynamic>? report = await finalizeRun(timestamp);
          isFinalizing = false; // 解锁
          isProcessingRun['LEFT'] = false;
          isProcessingRun['RIGHT'] = false;
          runDataBuffer['LEFT']?.clear();
          runDataBuffer['RIGHT']?.clear();
          return report;
          //return null;
        }
        print("drop is less than 8 :${runStartAlt[side]} $filteredAlt");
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

  /// 计算双脚同步性
  bool checkSyncStatus() {
    List<double> gL = latestGyro["LEFT"]!;
    List<double> gR = latestGyro["RIGHT"]!;

    // 1. 计算角速度强度 (Magnitude)
    double magL = sqrt(gL[0]*gL[0] + gL[1]*gL[1]+ gL[2]*gL[2]);//
    double magR = sqrt(gR[0]*gR[0] + gR[1]*gR[1]+ gR[2]*gR[2]);//

    // 如果其中一只脚完全没有数据（静止或掉线），无法判断同步性，返回 true 避免误判结束
    if (magL == 0.0 || magR == 0.0) {
      return true;
    }
    // 如果两脚都很静止，默认是同步的
    if (magL < 10.0 && magR < 10.0) return true;

    // 2. 计算余弦相似度 (Cosine Similarity)
    // 公式: (A·B) / (|A|*|B|)
    double dotProduct = gL[0]*gR[0] + gL[1]*gR[1]+ gL[2]*gR[2];// ;
    double similarity = dotProduct / (magL * magR);

    // 3. 判断逻辑：
    // 如果是单板滑行，双脚角速度向量方向应该高度一致（similarity > 0.8）
    // 如果相似度低（比如 < 0.6），说明两只脚在朝不同方向扭动 -> 解开固定器了
    //print("292 similarity:$similarity  ");
    if (similarity < 0.4) return false;

    // 4. 强度差异判断：
    // 如果一只脚在剧烈运动而另一只脚不动（比例超过5倍），也视为解同步
    // double ratio = magL > magR ? magL / (magR + 1) : magR / (magL + 1);
    // if (ratio > 5.0) return false;

    return true;
  }

  void updateSkiStatus(String side, SensorSample s, double vSpeed) {
    double gyroMag = sqrt(pow(s.gyrDPS[0], 2) + pow(s.gyrDPS[1], 2) + pow(s.gyrDPS[2], 2));
    double accMag = sqrt(pow(s.accG[0], 2) + pow(s.accG[1], 2) + pow(s.accG[2], 2));

    // 跳躍/劇烈顛簸過濾：在空中或衝擊時不變更狀態
    if (accMag > 2.8 || accMag < 0.2) return;
    
    if (vSpeed < -0.03) {// && currentStatus[side] != SkiStatus.lifting
      // 下降趨勢
      descendingCount[side] = (descendingCount[side] ?? 0) + 1;
      liftingCount[side] = 0;
      staticDurationCounter[side] = 0;
      //print("347 ${descendingCount[side]!}");
      if (descendingCount[side]! >= (300 / packetRate).round()) {currentStatus[side] = SkiStatus.descending;}
    }
    // 这里判断上升的阈值非常重要！！！vSpeed > 0.1可能高了？这里为了确保不会误识别加大了限制
    else if (vSpeed > 0.03 && currentStatus[side] != SkiStatus.descending) {
      // 上升趨勢 (纜車)
      liftingCount[side] = (liftingCount[side] ?? 0) + 1;
      descendingCount[side] = 0;
      staticDurationCounter[side] = 0;
      if (liftingCount[side]! >= (300 / packetRate).round()) {currentStatus[side] = SkiStatus.lifting;};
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
      else {
        //bool isWalking = isWalkingRealTime(side, s);
        bool isSynced = checkSyncStatus();

        if (!isSynced) {//|| isWalking
          outOfSyncCounter++;
          // 如果持续 3秒不同步，判定为解开固定器，滑行结束
          if (outOfSyncCounter > 18) {
            currentStatus[side] = SkiStatus.end;
            outOfSyncCounter = 0;
            return;
          }
        } else {
          outOfSyncCounter = ( outOfSyncCounter > 0) ? outOfSyncCounter - 1 : 0;
        }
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
      filters[side] = MadgwickFilter(bindingAngleDeg: (side == "LEFT") ? leftBindingAngle : rightBindingAngle);
      altQueue[side] = ListQueue<double>();
      verticalSpeed[side] = 0.0;
      preRawAcc[side] = [s.accG[0], s.accG[1], s.accG[2]];
      prevYaws[side] = 0.0;
      cumulativeYaws[side] = 0.0;
      currentStatus[side] = SkiStatus.idle;
      staticDurationCounter[side] = 0;
      reInitializePose(side, s);
      runStartAlt[side] = 0.0;
      //lastIdleTimeMap[side] = "";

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
    var rpy = filters[side]!.getBoardRPY();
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
    });
  }
  // 辅助方法：结束并保存滑行
  Future <Map<String, dynamic>?> finalizeRun(String endTimeStr) async {
    String endTime = endTimeStr.replaceAll(':', '-');
    saveSideDataToCSV('LEFT', endTime);
    saveSideDataToCSV('RIGHT', endTime);
    // 获取包含所有原始周期的分析结果
    Map<String, dynamic> leftRaw = await analyzer.runAnalysis(
        dataBuffer: runDataBuffer['LEFT']!, isLeftLead: isLeftLead, side: 'LEFT');
    Map<String, dynamic> rightRaw = await analyzer.runAnalysis(
        dataBuffer: runDataBuffer['RIGHT']!, isLeftLead: isLeftLead, side: 'RIGHT');

    // 评估两只脚的可靠性指标
    Map<String, dynamic> leftScore = _evaluateDataQuality(leftRaw);
    Map<String, dynamic> rightScore = _evaluateDataQuality(rightRaw);

    // // 提取换刃次数，首先选换刃次数多的
    int leftTurns = leftRaw['summary']?['totalTransitions'] ?? 0;
    int rightTurns = rightRaw['summary']?['totalTransitions'] ?? 0;
    //
    // // 决策逻辑
    Map<String, dynamic> selectedRaw;
    if ((leftTurns - rightTurns).abs() > 2 ||
        (leftTurns >= rightTurns * 1.3) ||
        (rightTurns >= leftTurns * 1.3)) {
      selectedRaw = (leftTurns > rightTurns) ? leftRaw : rightRaw;
      print("🎯 决策：根据换刃次数选取 (${leftTurns} vs ${rightTurns})");
    }
    else if (leftScore['hasExtreme'] && !rightScore['hasExtreme']) {
      selectedRaw = rightRaw; // 左脚有异常，选右脚
    } else if (!leftScore['hasExtreme'] && rightScore['hasExtreme']) {
      selectedRaw = leftRaw;  // 右脚有异常，选左脚
    } else {
      // 如果两脚都有异常或都正常，比拼对称性（差值越小越好）
      selectedRaw = (leftScore['symmetryDiff'] <= rightScore['symmetryDiff']) ? leftRaw : rightRaw;

      // 如果对称性也差不多，取 BindingAngle 较小的
      if ((leftScore['symmetryDiff'] - rightScore['symmetryDiff']).abs() < 5.0) {
        selectedRaw = leftBindingAngle.abs() <= rightBindingAngle.abs() ? leftRaw : rightRaw;
      }
    }

    // 4. 执行最终的数据清洗：剔除 > 90 度的点并重新生成 JSON
    Map<String, dynamic> finalReport = _cleanAndFinalizeReport(selectedRaw);
    finalReport['summary'] = Map<String, dynamic>.from(finalReport['summary']);

    // 逻辑：如果左脚角度小，首选左脚；否则首选右脚。
    // 若首选脚的数值无效(<=0)，则使用另一只脚的数值。
    double finalMaxSlope = 0.0;
    double finalMaxSpeed = 0.0;
    if (leftBindingAngle.abs() <= rightBindingAngle.abs()) {
      finalMaxSlope = leftRaw['summary']['maxSlope'] > 0.0
          ? leftRaw['summary']['maxSlope'] : rightRaw['summary']['maxSlope'];
      finalMaxSpeed = leftRaw['summary']['maxSpeed'] > 0.0
          ? leftRaw['summary']['maxSpeed'] : rightRaw['summary']['maxSpeed'];
    } else {
      finalMaxSlope = rightRaw['summary']['maxSlope'] > 0.0
          ? rightRaw['summary']['maxSlope'] : leftRaw['summary']['maxSlope'];
      finalMaxSpeed = rightRaw['summary']['maxSpeed'] > 0.0
          ? rightRaw['summary']['maxSpeed'] : leftRaw['summary']['maxSpeed'];
    }

    finalReport['summary']['maxSlope'] = finalMaxSlope;
    finalReport['summary']['maxSpeed'] = finalMaxSpeed;
    double leftCadence = leftRaw['summary']?['maxCadence'] ?? 0.0;
    double rightCadence = rightRaw['summary']?['maxCadence'] ?? 0.0;
    double finalMaxCadence = 0.0;

    // 如果两脚都有有效节奏，取最小值（最保守、最真实的节奏）
    if (leftCadence > 0 && rightCadence > 0) {
      finalMaxCadence = min(leftCadence, rightCadence);
    } else {
      // 如果其中一只脚为0（可能没检测到周期），则取另一只脚的有效值
      finalMaxCadence = max(leftCadence, rightCadence);
    }
    finalReport['summary']['maxCadence'] = finalMaxCadence;
    String startTimeStr = actualRunStartTime ?? "00:00:00";
    String startFixed = startTimeStr.split('.').first;

    DateTime startDt = DateTime.parse("2026-01-01 " + startTimeStr);
    double durationSeconds = finalReport['summary']['duration'];
    DateTime endDt = startDt.add(Duration(milliseconds: (durationSeconds * 1000).toInt()));
    String endFixed = endDt.toIso8601String().split('T').last.split('.').first;
    finalReport['summary']['startTime'] = startFixed;
    finalReport['summary']['endTime'] = endFixed;
    finalReport['summary']['totalDrop'] = totalDrop;
    // 滑行时间小于9秒，认为是无效滑行
    if (finalReport['summary']['duration'] < 7) return null;
    // --- A. 难度分 (上限 100分) ---
    // 坡度分 (满分30): 坡度 / 40 * 30
    double scoreSlope = (finalMaxSlope / 40.0 * 30.0).clamp(0.0, 30.0);
    // 速度分 (满分30): 最快速度 / 80 * 30
    double scoreSpeed = (finalMaxSpeed / 80.0 * 30.0).clamp(0.0, 30.0);
    // 立刃深浅 (满分40): 平均立刃 / 60 * 40
    double avgEdge = finalReport['summary']['avgEdgeAngle'] ?? 0.0;
    double scoreEdge = (avgEdge / 60.0 * 40.0).clamp(0.0, 40.0);
    double difficultyScore = scoreSlope + scoreSpeed + scoreEdge;

    // --- B. 技术分 (上限 100分) ---
    // 1. 走刃占比 (满分40)
    double toeCarving = finalReport['toeSide']['carvingRatio'] ?? 0.0;
    double heelCarving = finalReport['heelSide']['carvingRatio'] ?? 0.0;
    double avgCarvingRatio = (toeCarving + heelCarving) / 2.0;
    double techCarvingScore = avgCarvingRatio * 40.0;

    // 2. 弯形圆润与对称 (满分30): (圆润度 + 对称率) / 2 * 30
    // 将评级转化为分数因子 (S:1.0, A:0.8, B:0.6, C:0.4)
    double _getRatingFactor(Map<String, dynamic>? ratings) {
      if (ratings == null || ratings.isEmpty) return 0.0;
      int total = 0;
      double sum = 0;
      ratings.forEach((key, val) {
        int count = val as int;
        total += count;
        if (key == 'S') sum += count * 1.0;
        else if (key == 'A') sum += count * 0.8;
        else if (key == 'B') sum += count * 0.6;
        else if (key == 'C') sum += count * 0.4;
      });
      return total > 0 ? sum / total : 0.0;
    }
    double roundnessFactor = (_getRatingFactor(finalReport['roundnessToe']) + _getRatingFactor(finalReport['roundnessHeel'])) / 2.0;
    double symmetryFactor = (finalReport['maxSymmetry'] ?? 0.0) / 100.0;
    double techShapeScore = (roundnessFactor + symmetryFactor) / 2.0 * 30.0;

    // 3. 换刃时机评分 (满分30)
    double _getTimingPoints(Map<String, dynamic>? ratings) {
      if (ratings == null) return 0.0;
      return (ratings['S'] ?? 0) * 30.0 + (ratings['A'] ?? 0) * 20.0 + (ratings['B'] ?? 0) * 10.0;
    }
    int totalTurns = finalReport['summary']['totalTransitions'] ?? 1;
    double totalTimingPoints = _getTimingPoints(finalReport['timingToeToHeel']) + _getTimingPoints(finalReport['timingHeelToToe']);
    double techTimingScore = (totalTimingPoints / (totalTurns > 0 ? totalTurns : 1)).clamp(0.0, 30.0);

    double techniqueScore = techCarvingScore + techShapeScore + techTimingScore;

    // --- C. 惩罚项 ---
    int falls = finalReport['summary']['fallCount'] ?? 0;
    double penalty = falls * 15.0;

    // --- D. 最终得分计算 ---
    double totalScore = (difficultyScore + techniqueScore) - penalty;
    finalReport['summary']['score'] = max(0, int.parse(totalScore.toStringAsFixed(0)));
    finalReport['summary']['difficultyScore'] = max(0, int.parse(difficultyScore.toStringAsFixed(0)));
    finalReport['summary']['techniqueScore'] = max(0, int.parse(techniqueScore.toStringAsFixed(0)));
    finalReport['summary']['penaltyScore'] = max(0, int.parse(penalty.toStringAsFixed(0)));
    return finalReport;
  }

  // 内部评估函数：不修改数据，只返回质量指标
  Map<String, dynamic> _evaluateDataQuality(Map<String, dynamic> raw) {
    if (raw.isEmpty || raw['details'] == null) return {'hasExtreme': true, 'symmetryDiff': 999.0};

    List<dynamic> cycles = raw['details'];
    // 检查是否有立刃超过 90 度
    bool hasExtreme = cycles.any((c) => (c['maxEdge'] as double).abs() > 90.0);

    // 计算对称性 (基于原始包含异常的数据)
    double toeAvg = raw['toeSide']['avg'];
    double heelAvg = raw['heelSide']['avg'];
    double diff = (toeAvg - heelAvg).abs();

    return {
      'hasExtreme': hasExtreme,
      'symmetryDiff': diff,
    };
  }

// 内部清洗函数：对选定的脚进行数据剔除并更新统计
  Map<String, dynamic> _cleanAndFinalizeReport(Map<String, dynamic> selected) {
    List<dynamic> details = selected['details'];

    // 1. 过滤掉不合理的周期
    List<dynamic> validDetails = details.where((c) => (c['maxEdge'] as double).abs() <= 90.0).toList();

    // 2. 重新统计清洗后的数据
    double maxToe = 0, maxHeel = 0, sumToe = 0, sumHeel = 0;
    int countToe = 0, countHeel = 0;

    for (var c in validDetails) {
      double angle = (c['maxEdge'] as double).abs();
      if (c['type'] == (isLeftLead ? "后换前" : "前换后")) { // Toe
        if (angle > maxToe) maxToe = angle;
        sumToe += angle;
        countToe++;
      } else { // Heel
        if (angle > maxHeel) maxHeel = angle;
        sumHeel += angle;
        countHeel++;
      }
    }

    // 3. 更新 JSON 报告中的统计字段
    selected['toeSide']['max'] = maxToe;
    selected['toeSide']['avg'] = countToe > 0 ? double.parse((sumToe / countToe).toStringAsFixed(1)) : 0.0;
    selected['heelSide']['max'] = maxHeel;
    selected['heelSide']['avg'] = countHeel > 0 ? double.parse((sumHeel / countHeel).toStringAsFixed(1)) : 0.0;
    selected['summary']['maxEdgeAngle'] = max(maxToe,maxHeel);
    selected['summary']['avgEdgeAngle'] = double.parse(((selected['toeSide']['avg'] + selected['heelSide']['avg']) / 2).toStringAsFixed(1));
    selected['details'] = validDetails;
    selected['summary']['totalTransitions'] = validDetails.length;

    return selected;
  }

  void saveSideDataToCSV(String side, String end) {
    if (runDataBuffer[side]!.isEmpty) return;

    String fileName = "$outputDir/${side}_run_${end}.csv";
    final file = File(fileName);
    final sink = file.openWrite();
    sink.writeln("Timestamp,Roll_deg,Pitch_deg,Yaw_deg,Altitude,Acc_X_g,Acc_Y_g,Acc_Z_g"); //
    for (var r in runDataBuffer[side]!) {
      sink.writeln("${r['Timestamp']},${r['Roll_deg'].toStringAsFixed(2)},${r['Pitch_deg'].toStringAsFixed(2)},${r['Yaw_deg'].toStringAsFixed(2)},${r['Altitude'].toStringAsFixed(2)},${r['Acc_X_g'].toStringAsFixed(2)},${r['Acc_Y_g'].toStringAsFixed(2)},${r['Acc_Z_g'].toStringAsFixed(2)}");//
    }
    sink.close();
    print("📁 Exported $side CSV: $fileName");
  }
}

// ==========================================
// 5. Main
// ==========================================
void main() async {
  final streamer = SnowboardStreamer(leftBindingAngle: 15, rightBindingAngle: -15, isLeftLead:true);
  final idRegExp = RegExp(r'\[(?<timestamp>\d{2}:\d{2}:\d{2}\.\d{3})\]\s+数据\s+--\s+(?<device_id>[A-Za-z0-9_]+)=.*');
  final hexRegExp = RegExp(r'HEX:\s+(?<hex_data>[0-9A-F\s]+)', caseSensitive: false);

  final inputFile = File('/home/user/下载/sensordata/0204/log_2026-02-04.txt');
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