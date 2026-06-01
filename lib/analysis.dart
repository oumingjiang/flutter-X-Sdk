import 'dart:math';
import 'dart:io';
import 'dart:convert';
import 'utils.dart';

class SkiCycle {
  int startIdx;
  int endIdx;
  int? maxPitchIdx;
  double maxEdgeAngle;
  double yawAmplitude;
  double yawTurnDuration=0; // 新增：用于对称性计算的 Yaw 持续时间
  double slopeAngle;
  double verticalSpeed;
  double actualSpeed;
  int? transitionIdx;
  String transitionType;
  String timingRating;
  String roundnessRating;
  double symmetry;
  bool isCarving;
  bool isSuspectedFall;

  SkiCycle({
    required this.startIdx,
    required this.endIdx,
    this.maxPitchIdx,
    required this.maxEdgeAngle,
    required this.yawAmplitude,
    required this.slopeAngle,
    required this.verticalSpeed,
    required this.actualSpeed,
    this.transitionIdx,
    required this.transitionType,
    required this.timingRating,
    required this.roundnessRating,
    required this.symmetry,
    required this.isCarving,
    required this.isSuspectedFall,
  });
}

// 统计类
class SkiStats {
  int totalTransitions = 0;
  int fallCount = 0;
  int openTurnCount = 0;
  int closedTurnCount = 0;
  double maxSpeed = 0.0;
  double maxCadence = 0.0; //最快换刃节奏 (次/分钟)
  double minSlope = 0.0;
  double maxSlope = 0.0;
  double maxSymmetry = 0.0;
  List<double> toeEdgeAngles = [];
  List<double> heelEdgeAngles = [];
  int toeCarvingCount = 0;
  int toeTotalCount = 0;
  int heelCarvingCount = 0;
  int heelTotalCount = 0;
  Map<String, int> timingToeToHeel = {'S': 0, 'A': 0, 'B': 0, 'C': 0}; // 前換後
  Map<String, int> timingHeelToToe = {'S': 0, 'A': 0, 'B': 0, 'C': 0};
  Map<String, int> roundnessToe = {'S': 0, 'A': 0, 'B': 0, 'C': 0};
  Map<String, int> roundnessHeel = {'S': 0, 'A': 0, 'B': 0, 'C': 0};
}

class SkiRunAnalyzer {
  static const double SAMPLING_RATE = 100.0;
  static const bool LEFT_LEG_LEED = true;
  static const int MIN_DISTANCE_SAMPLES = 100;
  static const double INITIAL_PROMINENCE = 20.0;
  static const double ROLL_ANGLE_THRESHOLD = 5.0;
  static const double YAW_AMPLITUDE_THRESHOLD = 90.0;
  static const double SPEED_THRESHOLD = -0.02;
  static const double MIN_TRANSITION_INTERVAL = 0.5 * SAMPLING_RATE;
  static const double TURN_SHAPE_THRESHOLD = 90.0; // 大于90度判断为闭合弯
  static const double CARVING_ANGLE_THRESHOLD = 15.0;// 立刃超过15度视为走刃
  static const double LATERAL_ACC_THRESHOLD_G = 0.15; // 侧向加速度阈值(单位g)，0.2~0.6可调
  int suspectFallCount = 0;

  List<double> cycleSlopeRanges = [];

  double _calculateActualSpeed(double vSpeed, double slope, double yawAmp) {
    if (slope.abs() < 5.0) return 0.0;
    double slopeRad = slope.abs() * pi / 180.0;
    double vApprox = (vSpeed.abs() / sin(slopeRad)) * 3.6;
    double kPsi = 1.0 + 0.27 * (min(yawAmp, 180.0) / 180.0);
    //print("197 speed:${vApprox * kPsi}, slope:$slope, vApprox:$vApprox, kPsi:$kPsi");
    double speed = vApprox * kPsi;
    // 10度的坡上一般很难有超过40km/h
    if (slope.abs() < 10 && speed > 40) return 0;
    return speed;
  }

  List<SkiCycle> validateAndAnalyzeCycles({
    required String side,
    required List<double> rollData,
    required List<double> yawData,
    required List<double> pitchData,
    required List<double> altitudeData,
    required List<double> ax,
    required List<double> ay,
    required List<double> az,
    required bool isLeftLead,
    required List<int> peaks,
    required List<int> valleys,
    required List<int> yawPeaks,
    required List<int> yawValleys,
    required double idleRollBase,
    required SkiStats stats,
  }) {
    // --- 新增：内部基准 Roll 自适应校准 ---
    double effectiveRollBase = idleRollBase;
    suspectFallCount = 0;

    // 使用校准后的基准生成归一化 Roll
    List<double> rollNorm = rollData.map((e) => e - effectiveRollBase).toList();

    List<SkiCycle> validCycles = [];

    // --- 摔倒状态追踪变量 ---
    bool isRecoveringFromFall = false;
    const double RECOVERY_SPEED_THRESHOLD = 8.0;     // km/h

    if (peaks.isEmpty || valleys.isEmpty) return validCycles;

    int peakCounter = 0;
    int valleyCounter = 0;
    String timingRating = 'C';

    bool currentIsPeakTarget = peaks[0] < valleys[0];
    int startIdx;
    int endIdx;
    double maxEdgeAngle;
    double yawAmplitude;
    double absYawDiff = 0;
    double slopeAngle;
    double currentSym = 0;
    int cTrunCount = 0;
    String roundnessRating = "C";
    if (currentIsPeakTarget) {
      startIdx = peaks[0];
      peakCounter = 1;
    } else {
      startIdx = valleys[0];
      valleyCounter = 1;
    }

    List<int> allYawExtremes = [...yawPeaks, ...yawValleys]..sort();
    int preYawExtremeIdx=0; // 记录上一个周期的 Yaw 极值索引
    int currentYawExtremeIdx=0;
    List<double> yawSegment;
    while (true) {
      if (currentIsPeakTarget) {
        if (valleyCounter >= valleys.length) break;
        endIdx = valleys[valleyCounter];
        valleyCounter++;
      } else {
        if (peakCounter >= peaks.length) break;
        endIdx = peaks[peakCounter];
        peakCounter++;
      }

      if (endIdx <= startIdx) {
        startIdx = endIdx;
        continue;
      }

      maxEdgeAngle = rollNorm[endIdx];
      double vSpeed = 0.0;

      double deltaH = altitudeData[startIdx] - altitudeData[endIdx];
      double timeDiff = (endIdx - startIdx) / 100.0;
      if(timeDiff > 0) vSpeed = deltaH / timeDiff;

      //print("205 vSpeed:$vSpeed, $startIdx->$endIdx");
      // 检查当前周期是否包含摔倒点
      bool currentSuspectedFall = false;
      if (maxEdgeAngle.abs()>70 && !isRecoveringFromFall) {
        // 计算该周期内的 Pitch 变化幅度
        double pitchRange = calculateAngleRangeInWindow(pitchData, endIdx, endIdx - startIdx);
        double maxPitchSlope = 0.0;
        for (int k = startIdx + 1; k <= endIdx; k++) {
          double slope = (pitchData[k] - pitchData[k - 1]).abs();
          if (slope > maxPitchSlope) maxPitchSlope = slope;
        }
        //print("176 pitchRange:$pitchRange");
        // pitch变化超过100度/秒
        if (((pitchRange > 40.0 && maxPitchSlope > 1)|| maxEdgeAngle.abs()>90) && vSpeed < 1) {//|| !isYawSmooth yaw不光滑的条件要放得更宽
          currentSuspectedFall = true;
          suspectFallCount++;
          print("🚫 检测到摔倒: Start:$startIdx, End:$endIdx, Edge:$maxEdgeAngle, PitchRange:$pitchRange maxPitchSlope:$maxPitchSlope vSpeed:$vSpeed. 跳过该周期。");
          if (validCycles.isNotEmpty) {
            var last = validCycles.last;
            // 上个周期也是摔倒
            if (last.maxEdgeAngle.abs()>60||last.slopeAngle>40) {
              last.isSuspectedFall = true;
              suspectFallCount++;
              print("🚫 检测到上个周期也是摔倒，跳过。");
            }
          }
          isRecoveringFromFall = true;
        }
      }
      if (isRecoveringFromFall) {
        double pitchRange = calculateAngleRangeInWindow(pitchData, endIdx, endIdx - startIdx);
        double rollRange = calculateAngleRangeInWindow(rollData, endIdx, endIdx - startIdx);
        if ((pitchRange > 30.0 || rollRange > 60.0) && (vSpeed.abs()<0.02&&validCycles.length > 1)) {//|| !isYawSmooth
          print("⏳ [挣扎/站起中] Index: $startIdx->$endIdx, 速度 $vSpeed m/s, 跳过。");
          currentSuspectedFall = true;
        }
      }

      yawAmplitude = findMaxInRange(yawData, startIdx, endIdx) - findMinInRange(yawData, startIdx, endIdx);
      int duration = endIdx - startIdx;
      double minPeakVal = min(rollNorm[startIdx].abs(), rollNorm[endIdx].abs());

      bool isInvalid = (minPeakVal < ROLL_ANGLE_THRESHOLD && yawAmplitude < YAW_AMPLITUDE_THRESHOLD)||(duration < MIN_TRANSITION_INTERVAL) || (duration < 100 && vSpeed<0.1)||yawAmplitude > 175;

      if (isInvalid) {
        //print("cycle is invalid ：$startIdx->$endIdx");
        startIdx = endIdx;
        currentIsPeakTarget = !currentIsPeakTarget;
        continue;
      }

      if (validCycles.isNotEmpty) {
        double baselineEdgeAbs;
        if (validCycles.length == 1) {
          baselineEdgeAbs = validCycles.last.maxEdgeAngle.abs();
        } else {
          var secondLast = validCycles[validCycles.length - 2];
          baselineEdgeAbs = secondLast.maxEdgeAngle.abs();
        }
        //当前周期立刃角度或者转弯角度比之前明显偏小，则过滤掉
        if (maxEdgeAngle.abs() < 15  && yawAmplitude < 30) {
          print("🚫 Cycle $startIdx->$endIdx edge is small. Removed. secondLastEdgeAngle:$baselineEdgeAbs, currentEdgeAngle:$maxEdgeAngle");
          startIdx = endIdx;
          currentIsPeakTarget = !currentIsPeakTarget;
          continue;
        }
      }

      String transitionType = "未知";
      double startAngle = rollNorm[startIdx];
      if (startAngle < 0 && maxEdgeAngle > 0) {
        transitionType = isLeftLead ? "后换前" : "前换后";
      } else if (startAngle > 0 && maxEdgeAngle < 0) {
        transitionType = isLeftLead ? "前换后" : "后换前";
      } else {
        if (validCycles.isNotEmpty) {
          var last = validCycles.last;
          startIdx = last.startIdx;
          transitionType = last.transitionType;
          currentSuspectedFall = last.isSuspectedFall;
          if (last.maxEdgeAngle.abs() > maxEdgeAngle.abs()) {
            maxEdgeAngle = last.maxEdgeAngle;
          }
          validCycles.removeLast();
          //print("合并周期");
          // 合并周期时必须回退计数器
          if (cTrunCount > 0) cTrunCount--;
        }
      }

      List<int> transitions = findEdgeTransitions(rollNorm.sublist(startIdx - 1, endIdx));
      int? transitionIdx;
      //print("290 $startIdx->$endIdx");
      if (transitions.isNotEmpty) {
        transitionIdx = transitions[0] + startIdx - 1;

        double minP = findMinInRange(pitchData, startIdx, endIdx);
        double maxP = findMaxInRange(pitchData, startIdx, endIdx);
        cycleSlopeRanges.add((maxP - minP).abs());

        if (validCycles.isNotEmpty && allYawExtremes.length>0) {
          var lastCycle = validCycles.last;
          // 修正：不再区分波峰波谷，直接在所有极值中寻找换刃点之后的第一个顶点
          int preIdx = findNearestIdx(allYawExtremes, lastCycle.transitionIdx!);
          preYawExtremeIdx = allYawExtremes[preIdx];
          if (preIdx+1<allYawExtremes.length) {
            currentYawExtremeIdx = allYawExtremes[preIdx + 1];
          } else {
            currentYawExtremeIdx = preYawExtremeIdx;
          }

          // 计算换刃时机
          int yawTurnDuration = currentYawExtremeIdx - preYawExtremeIdx;
          //print("275 currentMaxYaw:$currentYawExtremeIdx, preMaxYaw:$preYawExtremeIdx");
          if (yawTurnDuration > 0) {
            // 换刃点相对于 Yaw 转向全过程的位置
            double pNorm = (lastCycle.transitionIdx! - preYawExtremeIdx!).abs() / yawTurnDuration;
            //print("279 $startIdx->$endIdx: currentMaxYaw:$currentYawExtremeIdx, preMaxYaw:$preYawExtremeIdx, lastCycle.transitionIdx:${lastCycle.transitionIdx}, norm:${(lastCycle.transitionIdx! - preYawExtremeIdx!).abs()}, lastCycle.maxEdgeAngle:${lastCycle.maxEdgeAngle}, duration:$yawTurnDuration");
            timingRating = rateEdgeTiming(pNorm);
            lastCycle.timingRating = timingRating;

            absYawDiff = (yawData[currentYawExtremeIdx] - yawData[preYawExtremeIdx]).abs();
            yawSegment = yawData.sublist(preYawExtremeIdx, currentYawExtremeIdx + 1);
            roundnessRating = evaluateRoundness(yawSegment);

            if (validCycles.length >= 2 && cTrunCount % 2 == 0) {
              var prevTurn = validCycles[validCycles.length - 2];

              double ampErr = (prevTurn.yawAmplitude - absYawDiff).abs()/
                  max(prevTurn.yawAmplitude, absYawDiff);
              double durErr = (prevTurn.yawTurnDuration - yawTurnDuration).abs()/
                  max(prevTurn.yawTurnDuration, yawTurnDuration.toDouble());

              double totalErr = (ampErr * 0.5) + (durErr * 0.5);
              lastCycle.symmetry = (1.0 - totalErr) * 100.0 * 0.95;

              //print("296 ${lastCycle.startIdx}->${lastCycle.endIdx}|currentSym:${lastCycle.symmetry} ampErr:$ampErr, durErr:$durErr");
            }
            cTrunCount++;
            lastCycle.yawAmplitude = absYawDiff;
            lastCycle.yawTurnDuration = yawTurnDuration.toDouble();
          }
          //preYawExtremeIdx = currentYawExtremeIdx;
        }
        // --- 改进的坡度计算逻辑 ---

        // // 1. 获取当前周期的航向中间值作为滚落线参考 (假设 S 弯中心正对坡下)
        // double fallLineYaw = (yawData[currentYawExtremeIdx] + yawData[preYawExtremeIdx]) / 2.0;
        //
        // // 2. 获取换刃瞬间（雪板放平）的航向和 Pitch
        // double transitionYaw = yawData[transitionIdx!];
        // double transitionPitchRaw = pitchData[transitionIdx].abs();
        //
        // // 3. 计算换刃点与滚落线的夹角
        // double yawOffsetRad = (transitionYaw - fallLineYaw).abs() * pi / 180.0;
        //
        // double calculatedSlope = findMaxInRange(pitchData, startIdx, endIdx).abs();
        // // 4. 逻辑判断：如果横切严重 (Pitch 接近 0)，或者夹角过大导致 cos 接近 0，则使用周期最大值
        // // 设定阈值：若 transitionPitch < 3度，认为当前处于横切状态，补偿公式失效
        // if (calculatedSlope > 25 &&transitionPitchRaw > 3.0) { // 夹角超过60度或坡度太小时回退    || yawOffsetRad > (pi / 3)
        //
        //   // 使用几何补偿公式计算真实坡度
        //   calculatedSlope = transitionPitchRaw / cos(yawOffsetRad);
        //
        //   // 限制合理范围：防止数学计算导致坡度爆炸
        //   double maxInCycle = findMaxInRange(pitchData, startIdx, endIdx).abs();
        //   calculatedSlope = calculatedSlope.clamp(0.0, max(maxInCycle, 45.0));
        //
        //   //print("✅ 几何补偿坡度: Raw:${transitionPitchRaw.toStringAsFixed(1)}, Offset:${(yawOffsetRad * 180/pi).toStringAsFixed(1)}°, Real:${calculatedSlope.toStringAsFixed(1)}");
        // }
        //
        // slopeAngle = calculatedSlope;
        //slopeAngle = findMaxInRange(pitchData, startIdx, endIdx);

        // 走刃分析
        int carvingPoints = 0;

        int totalCyclePoints = endIdx - startIdx + 1;
        for (int k = startIdx; k <= endIdx; k++) {
          if (rollNorm[k].abs() > CARVING_ANGLE_THRESHOLD) {
            carvingPoints++;
          }
        }
        // 時間占比條件: 立刃時間超過週期的 30%
        double carvingDurationRatio = (totalCyclePoints > 0) ? carvingPoints / totalCyclePoints : 0.0;
        bool isDurationEnough = carvingDurationRatio > 0.3;
        bool isYawSmooth = roundnessRating != 'C';
        // 綜合判定：(時間夠長 且 壓力夠大) 且 (Yaw平滑)
        bool isCarving = isDurationEnough && isYawSmooth;

        if (isRecoveringFromFall) isRecoveringFromFall = false;

        //print("419 $startIdx->$endIdx currentSuspectedFall:$currentSuspectedFall");
        validCycles.add(SkiCycle(
          startIdx: startIdx,
          endIdx: endIdx,
          maxEdgeAngle: maxEdgeAngle,
          yawAmplitude: absYawDiff,
          slopeAngle: 0.0, //TODO: 坡度不应该为负，现在只是防止计算错误出现负值
          verticalSpeed: vSpeed,
          actualSpeed: 0.0,
          transitionIdx: transitionIdx,
          transitionType: transitionType,
          timingRating: timingRating,
          roundnessRating:roundnessRating,
          symmetry:currentSym,
          isCarving: isCarving,
          isSuspectedFall:currentSuspectedFall,
        ));
      }

      startIdx = endIdx;
      currentIsPeakTarget = !currentIsPeakTarget;
    }

    return validCycles;
  }

  // 主分析函数
  // Future<void> runAnalysis(String filePath, bool isLeftLead, String side) async {
  //   final file = File(filePath);
  //
  //   if (!await file.exists()) {
  //     print(jsonEncode({'error': 'File not found'}));
  //     return;
  //   }
  //
  //   List<String> lines = await file.readAsLines();
  //   if (lines.length < 2) {
  //     print(jsonEncode({'error': 'Empty or invalid CSV'}));
  //     return;
  //   }
  //   print("start to analysis $filePath");
  //   List<String> headers = lines[0].split(',');
  //   int idxRoll = headers.indexOf('Roll_deg');
  //   int idxPitch = headers.indexOf('Pitch_deg');
  //   int idxYaw = headers.indexOf('Yaw_deg');
  //   int idxAlt = headers.indexOf('Altitude');
  //   int idxAccX = headers.indexOf('Acc_X_g');
  //   int idxAccY = headers.indexOf('Acc_Y_g');
  //   int idxAccZ = headers.indexOf('Acc_Z_g');
  //
  //   List<double> rollRaw = [];
  //   List<double> pitchRaw = [];
  //   List<double> yawRaw = [];
  //   List<double> altRaw = [];
  //   List<double> accXRaw = [];
  //   List<double> accYRaw = [];
  //   List<double> accZRaw = [];
  //
  //   for (int i = 1; i < lines.length; i++) {
  //     var cols = lines[i].split(',');
  //     if (cols.length < headers.length) continue;
  //     try {
  //       rollRaw.add(double.parse(cols[idxRoll]));
  //       pitchRaw.add(double.parse(cols[idxPitch]));
  //       yawRaw.add(double.parse(cols[idxYaw]));
  //       altRaw.add(double.parse(cols[idxAlt]));
  //
  //       if (idxAccX != -1 && idxAccY != -1 && idxAccZ != -1) {
  //         accXRaw.add(double.parse(cols[idxAccX]));
  //         accYRaw.add(double.parse(cols[idxAccY]));
  //         accZRaw.add(double.parse(cols[idxAccZ]));
  //       }
  //     } catch (e) {
  //       continue;
  //     }
  //   }
    Future<Map<String, dynamic>> runAnalysis({
      required List<Map<String, dynamic>> dataBuffer,
      required bool isLeftLead,
      required String side,
    }) async {

    print("\n📊 正在分析 $side 内存数据 (共 ${dataBuffer.length} 帧)...");

    // 从 Buffer 提取原始列表
    List<double> rollRaw = dataBuffer.map<double>((e) => e['Roll_deg'] as double).toList();
    List<double> pitchRaw = dataBuffer.map<double>((e) => e['Pitch_deg'] as double).toList();
    List<double> yawRaw = dataBuffer.map<double>((e) => e['Yaw_deg'] as double).toList();
    List<double> altRaw = dataBuffer.map<double>((e) => e['Altitude'] as double).toList();
    List<double> accXRaw = dataBuffer.map<double>((e) => e['Acc_X_g'] as double).toList();
    List<double> accYRaw = dataBuffer.map<double>((e) => e['Acc_Y_g'] as double).toList();
    List<double> accZRaw = dataBuffer.map<double>((e) => e['Acc_Z_g'] as double).toList();

    // 预处理
    List<double> altFiltered = lowPassFilter(altRaw, 0.5);
    List<double> rollFiltered = lowPassFilter(rollRaw, 1.0);
    List<double> yawFiltered = lowPassFilter(yawRaw, 1.0);
    List<double> pitchFiltered = lowPassFilter(pitchRaw, 5.0);


    // 提取 Roll 极值点
    List<int> peaks = findExtremaIndices(rollFiltered, MIN_DISTANCE_SAMPLES, 5.0, true);
    List<int> valleys = findExtremaIndices(rollFiltered, MIN_DISTANCE_SAMPLES, 5.0, false);
    // 提取 yaw 极值点
    List<int> yawPeaks = findExtremaIndices(yawFiltered, MIN_DISTANCE_SAMPLES, 20.0, true);
    List<int> yawValleys = findExtremaIndices(yawFiltered, MIN_DISTANCE_SAMPLES, 20.0, false);
    //print("yawPeaks:$yawPeaks, yawValleys:$yawValleys");

    SkiStats stats = SkiStats();
    cycleSlopeRanges = [];
    // 计算动态roll基准
    // TODO: 判断放平雪板时刻，放平雪板是将roll拉回0度。前刃由于可以压鞋舌，会导致前刃立刃角度偏大
    double dynamicBase = calculateDynamicRollBase(rollFiltered, yawFiltered);

    List<SkiCycle> validCycles = validateAndAnalyzeCycles(
      side:side,
      rollData: rollFiltered,
      yawData: yawFiltered,
      pitchData: pitchFiltered,
      altitudeData: altFiltered,
      ax:accXRaw,
      ay:accYRaw,
      az:accZRaw,
      isLeftLead: isLeftLead,
      peaks: peaks,
      valleys: valleys,
      yawPeaks: yawPeaks,
      yawValleys: yawValleys,
      idleRollBase: dynamicBase,
      stats:stats,
    );

    // ---执行分阶段尾部动态裁减 ---
    if (validCycles.length >= 4) {
      // 计算前 3 个周期的平均航向角速度作为基准
      double totalYawSpeed = 0;
      for (int i = 0; i < 3; i++) {
        totalYawSpeed += (validCycles[i].yawAmplitude / (validCycles[i].endIdx - validCycles[i].startIdx));
      }
      double baseYawSpeed = totalYawSpeed / 3;

      int cutCycleIdx = -1;
      bool hasReachedStop = false; // 状态标记：是否已检测到滑行停止

      for (int i = 3; i < validCycles.length; i++) {
        var c = validCycles[i];
        int dFrames = c.endIdx - c.startIdx;
        double currentYawSpeed = c.yawAmplitude / dFrames;

        // 第一阶段：检测滑行是否趋于停止
        if (!hasReachedStop) {
          // 垂直速度接近 0 且 转向动作频率大幅度下降 (低于基准的 50%)
          //print("639 ${c.startIdx}->${c.endIdx}, currentYawSpeed:$currentYawSpeed, vspeed:${c.verticalSpeed.abs()},baseYawSpeed:$baseYawSpeed");
          if (c.verticalSpeed.abs() < 0.25 && currentYawSpeed < baseYawSpeed * 0.5) {
            hasReachedStop = true;
            print("📍 [状态切换] 检测到滑行停止信号 (Index: ${c.startIdx})，开始检索走路特征...");
          }
          // 如果还未停止，继续扫描下一个周期
          continue;
        }

        // 第二阶段：在停止后，检索出现的走路特征
        // 提取 Roll 数据判断步频
        List<double> rollSegment = rollRaw.sublist(c.startIdx, c.endIdx);
        double avgR = rollSegment.reduce((a, b) => a + b) / rollSegment.length;
        int crossings = 0;
        for (int k = 1; k < rollSegment.length; k++) {
          if ((rollSegment[k-1] - avgR) * (rollSegment[k] - avgR) < 0) crossings++;
        }
        double freq = (crossings / 2.0) / (dFrames / 100.0);

        // 判定：频率符合典型的行走特征 (0.7Hz - 2.6Hz)
        if (freq >= 0.5 && freq <= 2.6) {
          cutCycleIdx = i;
          break;
        }
      }

      // 执行裁减
      if (cutCycleIdx != -1) {
        int removedCount = validCycles.length - cutCycleIdx;
        print("✂️ 后置裁减触发: 滑行停止后确认走路特征，从第 $cutCycleIdx 个周期起剔除后续 $removedCount 个周期");
        validCycles = validCycles.sublist(0, cutCycleIdx);
      }
    }

    // 统计整趟滑行中立刃角度绝对值超过 60 度的总次数
    int countAbove60 = validCycles.where((c) => c.maxEdgeAngle.abs() > 65).length;
    double highEdgeRatio = countAbove60 / validCycles.length;
    bool hasFall = (highEdgeRatio < 0.33 || countAbove60 < 4)&&suspectFallCount>0;
    // for (var c in validCycles){
    //   print("623 ${c.startIdx}->${c.endIdx} ${c.isSuspectedFall}");
    // }
    if (hasFall) {
      // 追踪变量：用于判断是否属于连续摔倒
      bool lastCycleWasFall = false;
      // 第一遍遍历：计算合并后的摔倒次数
      for (var c in validCycles) {
        if (c.isSuspectedFall) {
          // 如果当前是疑似摔倒，且上一个周期不是摔倒，则计为一次新摔倒
          if (!lastCycleWasFall) {
            stats.fallCount++;
            lastCycleWasFall = true; // 标记进入“连续摔倒序列”
            print("🗑️ [确认为摔倒] 周期 ${c.startIdx}->${c.endIdx}。");
          } else {
            // 如果上一个也是摔倒，则属于连续动作，不增加 fallCount
            print("🗑️ [连续摔倒合并] 周期 ${c.startIdx}->${c.endIdx} 与上一周期合并，不重复计数。");
          }
        } else {
          // 如果遇到正常周期，重置连续标记
          lastCycleWasFall = false;
        }
      }
      // 有可能摔倒的周期没有找到换刃点，没有加入周期，那么计摔倒1次
      if (stats.fallCount==0) stats.fallCount++;
      // 第二遍：执行最终剔除
      validCycles.removeWhere((c) => c.isSuspectedFall);
    }

    //计算当前所有周期的平均立刃角度
    double currentAvgEdge = 0.0;
    countAbove60 = validCycles.where((c) => c.maxEdgeAngle.abs() > 60).length;
    if (validCycles.isNotEmpty) {
      currentAvgEdge = validCycles.map((c) => c.maxEdgeAngle.abs()).reduce((a, b) => a + b) / validCycles.length;
    }
    // 执行剔除：只有当高角度周期是“孤立”出现时（仅 1 次），才判定为摔倒并剔除
    validCycles.removeWhere((c) {
      double angle = c.maxEdgeAngle.abs();

      // 判定条件：角度超过 65 度，且整趟滑行中只有这一个周期超过 65 度
      bool isSingularExtreme = (angle > 65.0) && ((hasFall && currentAvgEdge < 40)|| (countAbove60 == 1 && currentAvgEdge < 38));//

      if (isSingularExtreme) {
        print("🗑️ [异常剔除] 周期 ${c.startIdx}->${c.endIdx} 立刃角度 ${angle.toStringAsFixed(1)}°。");
        print("   原因：该周期为整趟唯一的 65°+ 动作且远超平均值 (${currentAvgEdge.toStringAsFixed(1)}°) hasFall:$hasFall，判定为未检出的摔倒。");
        return true;
      }
      return false;
    });

    // --- 在所有周期确定后，统一计算坡度并重算速度 ---
    if (cycleSlopeRanges.isNotEmpty && validCycles.isNotEmpty) {
      // 计算所有周期的平均坡度
      // double totalRange = cycleSlopeRanges.reduce((a, b) => a + b);
      // double avgSlope = totalRange / cycleSlopeRanges.length;
      double totalRange = 0;
      int length =0;
      if (validCycles.length < 4) {
        length = min(3, validCycles.length);
      }
      else {
        length = validCycles.length;
      }

      for (int i = 0; i < length; i++) {
        totalRange += cycleSlopeRanges[i];
      }
      double avgSlope = totalRange /length;
      if (avgSlope < 8) {avgSlope = 8;}
      else if (avgSlope > 8 && avgSlope < 15) {avgSlope = 11.8;}
      else if (avgSlope > 22) {avgSlope = 22;}
      for (int i = 0; i < validCycles.length; i++) {
        var cycle = validCycles[i];
        // 更新统一坡度
        cycle.slopeAngle = avgSlope;
        cycle.actualSpeed = _calculateActualSpeed(
            cycle.verticalSpeed,
            avgSlope,
            cycle.yawAmplitude
        );
      }
      stats.maxSlope = avgSlope;
    }

    stats.totalTransitions = validCycles.length;
    //统计最大速度，包含过滤逻辑
    List<double> speeds = [];
    for (var c in validCycles) {
      speeds.add(c.actualSpeed);
      if (c.symmetry < 95.0 && c.symmetry > stats.maxSymmetry) stats.maxSymmetry = c.symmetry;
      if (c.yawAmplitude>TURN_SHAPE_THRESHOLD) {
        stats.closedTurnCount++;
      } else {
        stats.openTurnCount++;
      }
      // 使用roll数据识别前/后刃
      if (c.transitionType == "前换后") {
        stats.timingToeToHeel[c.timingRating] = (stats.timingToeToHeel[c.timingRating] ?? 0) + 1;
        stats.roundnessHeel[c.roundnessRating] = (stats.roundnessHeel[c.roundnessRating] ?? 0) + 1;
        stats.heelEdgeAngles.add(c.maxEdgeAngle.abs());
        stats.heelTotalCount++;
        if (c.isCarving) stats.heelCarvingCount++;

      } else if (c.transitionType == "后换前") {
        stats.timingHeelToToe[c.timingRating] = (stats.timingHeelToToe[c.timingRating] ?? 0) + 1;
        stats.roundnessToe[c.roundnessRating] = (stats.roundnessToe[c.roundnessRating] ?? 0) + 1;
        stats.toeEdgeAngles.add(c.maxEdgeAngle.abs());
        stats.toeTotalCount++;
        if (c.isCarving) stats.toeCarvingCount++;
      }
    }

    // 计算 Max Speed (过滤明显异常值 > 50km/h)
    List<double> validSpeeds = speeds.where((s) => s < 50.0).toList();
    if (validSpeeds.isNotEmpty) {
      // 排序
      validSpeeds.sort();
      // 简单的离群值剔除：如果数据量足够，剔除 Top 10% 防止偶然误差
      int cutIndex = (validSpeeds.length * 0.9).floor();
      if (cutIndex >= validSpeeds.length) cutIndex = validSpeeds.length - 1;
      stats.maxSpeed = validSpeeds[cutIndex];
    } else {
      stats.maxSpeed = 0.0;
    }

    List<double> rawCadences = [];
    if (validCycles.length > 1) {
      for (int i = 0; i < validCycles.length - 1; i++) {
        int idx1 = validCycles[i].transitionIdx ?? validCycles[i].startIdx;
        int idx2 = validCycles[i+1].transitionIdx ?? validCycles[i+1].startIdx;

        int diff = idx2 - idx1;
        if (diff > 0) {
          double durationSec = diff / SAMPLING_RATE;
          //print("834 $idx1->$idx2 , durationSec:${60.0 / durationSec}");
          rawCadences.add(60.0 / durationSec);
        }
      }
    }
    double maxCadence = 0.0;
    // 取连续两次换刃频率的平均值进行平滑处理
    List<double> smoothedCadences = [];
    if (rawCadences.length > 1) {
      for (int i = 0; i < rawCadences.length - 1; i++) {
        // 平均值 = (第 N 次频率 + 第 N+1 次频率) / 2
        double cadence = (rawCadences[i] + rawCadences[i+1])/2;
        maxCadence = max(cadence, maxCadence);
        smoothedCadences.add(cadence);
      }
    }

    double avgCadence = calcAvg(smoothedCadences);
    //print("720 avgCadence:$avgCadence ${stats.maxSlope>11.0}");
    List<String> skills = [];
    if (avgCadence > 33 && avgCadence < 60 && stats.maxSpeed < 27) skills.add("搓雪小回转");
    else if (avgCadence > 37  && avgCadence < 60 && stats.maxSpeed > 30) skills.add("走刃小回转");
    else if (avgCadence > 60) skills.add("滚刃");
    else if (avgCadence < 33 && avgCadence > 22) skills.add("中回转");
    else if (avgCadence < 18) skills.add("大回转");

    // 换刃水平判定 (流畅 vs 初学者) ---
    // 汇总所有换刃的高质量评级 (S + A)
    int totalHighTiming = (stats.timingToeToHeel['S'] ?? 0) + (stats.timingToeToHeel['A'] ?? 0) +
        (stats.timingHeelToToe['S'] ?? 0) + (stats.timingHeelToToe['A'] ?? 0);

    int totalHighRoundness = (stats.roundnessToe['S'] ?? 0) + (stats.roundnessToe['A'] ?? 0) +
        (stats.roundnessHeel['S'] ?? 0) + (stats.roundnessHeel['A'] ?? 0);

    double timingHighRatio = stats.totalTransitions > 0 ? totalHighTiming / stats.totalTransitions : 0.0;
    double roundnessHighRatio = stats.totalTransitions > 0 ? totalHighRoundness / stats.totalTransitions : 0.0;

    if (roundnessHighRatio <= 0.2 || timingHighRatio <= 0.3) {
      // 如果高质量占比低于 30%，特别是圆润度不足（代表动作僵硬、扭转过快），判定为初学者
      skills.add("初学者换刃");
    }
    else {
      skills.add("流畅换刃");
    }
    if (avgCadence > 0) {
      if (avgCadence > 50) {
        skills.add("换刃节奏(快)"); // 对应小回转节奏
      } else if (avgCadence >= 30) {
        skills.add("换刃节奏(中)"); // 对应标准滑行节奏
      } else if (avgCadence >= 15){
        skills.add("换刃节奏(慢)"); // 对应初学者或大半径滑行
      }
    }

    if (stats.maxSymmetry > 90.0) {
      skills.add("弯型对称");
    }
    if ((stats.roundnessToe['S'] ?? 0) > 0 || (stats.roundnessHeel['S'] ?? 0) > 0) {
      skills.add("弯型圆润");
    }
    if ((stats.timingToeToHeel['S'] ?? 0) > 0) {
      skills.add("换刃时机(前换后)");
    }
    if ((stats.timingHeelToToe['S'] ?? 0) > 0) {
      skills.add("换刃时机(后换前)");
    }
    if (stats.openTurnCount > 5) {
      skills.add("开放弯");
    }
    if (stats.closedTurnCount > 10) {
      skills.add("闭合弯");
    }
    // 统计最快节奏：从平滑后的数据中剔除 Top 10%
    // if (smoothedCadences.isNotEmpty) {
    //   smoothedCadences.sort();
    //
    //   // 取 90% 分位数，过滤因瞬时抖动产生的异常高频
    //   int targetIdx = (smoothedCadences.length * 0.95).floor();
    //   if (targetIdx >= smoothedCadences.length) targetIdx = smoothedCadences.length - 1;
    //
    //   maxCadence = smoothedCadences[targetIdx];
    // }

    stats.maxCadence = maxCadence;
    // 构建并输出 JSON
    double duration = 0.0;
    if (validCycles.isNotEmpty) {
      duration = (validCycles.last.endIdx - validCycles.first.startIdx) / 100.0;
    }

    double maxToe = stats.toeEdgeAngles.isNotEmpty ? stats.toeEdgeAngles.reduce(max) : 0.0;
    double avgToe = stats.toeEdgeAngles.isNotEmpty ? stats.toeEdgeAngles.reduce((a,b)=>a+b)/stats.toeEdgeAngles.length : 0.0;
    double maxHeel = stats.heelEdgeAngles.isNotEmpty ? stats.heelEdgeAngles.reduce(max).abs() : 0.0;
    double avgHeel = stats.heelEdgeAngles.isNotEmpty ? (stats.heelEdgeAngles.reduce((a,b)=>a+b)/stats.heelEdgeAngles.length).abs() : 0.0;

    //平均走刃/搓雪占比
    double avgCarvingToe = (stats.toeTotalCount > 0) ? stats.toeCarvingCount / stats.toeTotalCount : 0.0;
    //double avgSkiddingToe = 1.0 - avgCarvingToe;

    double avgCarvingHeel = (stats.heelTotalCount > 0) ? stats.heelCarvingCount / stats.heelTotalCount : 0.0;
    if (skills.contains("搓雪小回转")) {
      avgCarvingToe = 0.0;
      avgCarvingHeel = 0.0;
    }
    //double avgSkiddingHeel = 1.0 - avgCarvingHeel;
    if (avgCarvingToe > 0.5) {
      skills.add("前刃走刃");
    }
    if (avgCarvingHeel > 0.5) {
      skills.add("后刃走刃");
    }
    Map<String, dynamic> finalReport = {
      "summary": {
        "totalTransitions": stats.totalTransitions,
        "fallCount": stats.fallCount,
        "duration": double.parse(duration.toStringAsFixed(2)),
        "maxCadence": double.parse(stats.maxCadence.toStringAsFixed(1)),
        "maxSpeed": double.parse(stats.maxSpeed.toStringAsFixed(1)),
        "maxSlope": double.parse(stats.maxSlope.toStringAsFixed(1)),
        "minSlope": double.parse(stats.minSlope.toStringAsFixed(1)),
        "maxEdgeAngle": 0.0,
        "avgEdgeAngle": 0.0,
      },
      "toeSide": {
        "max": double.parse(maxToe.toStringAsFixed(1)),
        "avg": double.parse(avgToe.toStringAsFixed(1)),
        "carvingRatio": double.parse(avgCarvingToe.toStringAsFixed(2)),
        "skiddingRatio": double.parse((1.0 - double.parse(avgCarvingToe.toStringAsFixed(2))).toStringAsFixed(2))
      },
      "heelSide": {
        "max": double.parse(maxHeel.toStringAsFixed(1)),
        "avg": double.parse(avgHeel.toStringAsFixed(1)),
        "carvingRatio": double.parse(avgCarvingHeel.toStringAsFixed(2)),
        "skiddingRatio": double.parse((1.0 - double.parse(avgCarvingHeel.toStringAsFixed(2))).toStringAsFixed(2))
      },
      "timingToeToHeel": stats.timingToeToHeel,
      "timingHeelToToe": stats.timingHeelToToe,
      "roundnessToe": stats.roundnessToe,
      "roundnessHeel": stats.roundnessHeel,
      "maxSymmetry": double.parse(stats.maxSymmetry.toStringAsFixed(2)) ?? 0.0,
      "openTurnCount":stats.openTurnCount ?? 0,
      "closedTurnCount":stats.closedTurnCount ?? 0,
      "skills":skills,
      "details": validCycles.map((c) => {
        "startIdx": c.startIdx,
        "endIdx": c.endIdx,
        "type": c.transitionType,
        "maxEdge": double.parse(c.maxEdgeAngle.toStringAsFixed(1)),
        "slope":double.parse(c.slopeAngle.toStringAsFixed(1)),
        "yawAmp": double.parse(c.yawAmplitude.toStringAsFixed(1)),
        "speed": double.parse(c.actualSpeed.toStringAsFixed(1)),
        "timingRating": c.timingRating,
      }).toList()
    };
    return finalReport;
    //print(jsonEncode(finalReport));
  }
}

// void main(){
//   final analyzer = SkiRunAnalyzer();
//   //换刃时机还是不对
//   //ski_runs_0225_gunren_binding/LEFT_run_16-39-23.536.csv
//   final String filePath = "./ski_0327/LEFT_run_14-51-53.597.csv";//"/home/user/AndroidStudioProjects/skii/lib/ski_runs_0126/LEFT_run_15-41-36.069.csv";//"/home/user/AndroidStudioProjects/skii/lib/ski_runs_0122_jiaolian/RIGHT_run_14-31-28.381.csv";
//   analyzer.runAnalysis(filePath,true,'RIGHT');
// }