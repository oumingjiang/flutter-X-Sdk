import 'dart:io';
import 'dart:convert';
import 'utils.dart';
import 'dart:math';


class DoubleSkiCycle {
  int startIdx;
  int endIdx;
  String turnDirection; // "Left" (右腿支撑) 或 "Right" (左腿支撑)

  // 核心同步指标
  double avgParallelism;    // 平均平行率
  double edgeSyncRate;      // 立刃同步率

  // 基础物理量 (取双板均值或外侧板数据)
  double maxEdgeAngle;
  double yawAmplitude;
  double actualSpeed;
  String roundnessRating;
  bool isCarving;
  String entryRating; // 入弯评级
  String apexRating;  // 弯中评级
  double yawTurnDuration;   // 转向持续时间
  double symmetry;          // 弯形对称率
  double verticalSpeed;
  bool isSnowplow;
  bool isSnowplowCandidate = false; // 疑似犁式
  bool isHalfSnowplowCandidate = false;

  DoubleSkiCycle({
    required this.startIdx, required this.endIdx, required this.turnDirection,
    required this.avgParallelism, required this.edgeSyncRate,
    required this.maxEdgeAngle, required this.yawAmplitude,
    required this.actualSpeed, required this.roundnessRating, required this.isCarving,
    required this.entryRating,
    required this.apexRating,
    required this.yawTurnDuration,
    required this.symmetry,
    required this.verticalSpeed,
    required this.isSnowplow,
    required this.isSnowplowCandidate,
    required this.isHalfSnowplowCandidate,
  });
}

class SkiRunAnalyzerDouble {
  static const double PARALLEL_THRESHOLD = 25.0;
  static const double EDGE_SYNC_THRESHOLD = 20.0;
  static const double TURN_SHAPE_THRESHOLD = 90.0;
  List<double> cycleSlopeRanges = [];
  int fallCount = 0;
  int totalHalfPlowCandidates = 0;
  int totalPlowCandidates = 0;

  // 1. 评分逻辑核心函数
  Map<String, int> _calculateSkiingScore({
    required double avgSlope,
    required double maxSpeed,
    required double avgEdge,
    required double parallelRate, // 0-100
    required double syncRate,     // 0-100
    required double carvingRatio, // 0-1.0
    required double roundnessScore, // 0-1.0 (由评级转化)
    required double symmetryScore,  // 0-1.0
    required double ratingBonus,    // 0-10 (入弯/弯中奖励)
    required int falls,
  }) {
    //难度分 (Max 100)
    double dSlope = (avgSlope / 40.0).clamp(0.0, 1.0) * 30.0;
    double dSpeed = (maxSpeed / 100.0).clamp(0.0, 1.0) * 30.0;
    double dEdge = (avgEdge / 60.0).clamp(0.0, 1.0) * 40.0;
    double difficultyTotal = dSlope + dSpeed + dEdge;

    // 协调分 (Max 50)
    double cParallel = (parallelRate / 100.0).clamp(0.0, 1.0) * 30.0;
    double cSync = (syncRate / 100.0).clamp(0.0, 1.0) * 20.0;
    double coordinationTotal = cParallel + cSync;

    //精准分 (Max 50)
    double pCarving = carvingRatio * 20.0;
    double pShape = ((roundnessScore + symmetryScore) / 2.0) * 20.0;
    double precisionTotal = pCarving + pShape + ratingBonus;

    // 综合计算与奖励
    double technicalScore = coordinationTotal + precisionTotal;
    double baseScore = difficultyTotal + technicalScore;

    // 特殊奖励：高比例卡宾且对称性极佳
    // if (carvingRatio > 0.8 && symmetryScore > 0.9) {
    //   baseScore += 10.0;
    // }

    //摔倒惩罚 (每摔一次扣15分)
    int penaltyScore = falls * 15;
    double finalScore = (baseScore - penaltyScore).clamp(0.0, 200.0);

    return {
      'finalScore': int.parse(finalScore.toStringAsFixed(0)),
      'difficultyScore': int.parse(difficultyTotal.toStringAsFixed(0)),
      'technicalScore': int.parse(technicalScore.toStringAsFixed(0)),
      'penaltyScore':penaltyScore,
    };
  }

  // 将评级列表转化为 0-1.0 的分数
  double _convertRatingsToScore(Map<String, int> stats) {
    int total = stats.values.reduce((a, b) => a + b);
    if (total == 0) return 0.0;
    double weightedSum = (stats['S']! * 1.0) + (stats['A']! * 0.8) + (stats['B']! * 0.5) + (stats['C']! * 0.2);
    return weightedSum / total;
  }
  // 评分辅助函数
  String _getRating(double diff, List<double> thresholds) {
    if (diff < thresholds[0]) return "S";
    if (diff < thresholds[1]) return "A";
    if (diff < thresholds[2]) return "B";
    return "C";
  }
  String _getScoreRating(double score) {
    if (score > 95) return "S";
    if (score > 85) return "A";
    if (score > 70) return "B";
    return "C";
  }

  Map<String, int> _statRatings(List<String> ratings) {
    var map = {"S": 0, "A": 0, "B": 0, "C": 0};
    for (var r in ratings) if (map.containsKey(r)) map[r] = map[r]! + 1;
    return map;
  }

  /// 线性去趋势：消除随时间累加的向上或向下偏置分量
  List<double> _detrend(List<double> data) {
    if (data.isEmpty) return [];

    int n = data.length;
    double startVal = data.first;
    double endVal = data.last;
    double totalDrift = endVal - startVal;

    return List<double>.generate(n, (i) {
      // 计算当前帧应扣除的线性漂移量
      double driftCorrection = (i / (n - 1)) * totalDrift;
      return data[i] - driftCorrection;
    });
  }
  /// 计算余弦相似度：衡量左右脚向量的方向一致性
  double _calculateCosineSimilarity(List<double> x, List<double> y) {
    if (x.length != y.length || x.isEmpty) return 0.0;

    double dotProduct = 0.0; // 点积
    double normX = 0.0;      // 向量 X 的模长平方
    double normY = 0.0;      // 向量 Y 的模长平方

    for (int i = 0; i < x.length; i++) {
      dotProduct += x[i] * y[i];
      normX += x[i] * x[i];
      normY += y[i] * y[i];
    }

    if (normX == 0 || normY == 0) return 0.0;

    // 返回余弦值
    return dotProduct / (sqrt(normX) * sqrt(normY));
  }


  Future<Map<String, dynamic>> analyzeDoubleRun({
    required List<Map<String, dynamic>> leftData,
    required List<Map<String, dynamic>> rightData,
  }) async {
    List<Map<String, dynamic>> syncedData = _syncDualLegData(leftData, rightData);
    if (syncedData.isEmpty) return {};

    List<double> filteredLYaw = lowPassFilter(syncedData.map<double>((e) => e['L_Yaw'] as double).toList(), 1.0);
    List<double> filteredRYaw = lowPassFilter(syncedData.map<double>((e) => e['R_Yaw'] as double).toList(), 1.0);

    List<double> filteredLRoll = lowPassFilter(syncedData.map<double>((e) => e['L_Roll'] as double).toList(), 1.0);
    List<double> filteredRRoll = lowPassFilter(syncedData.map<double>((e) => e['R_Roll'] as double).toList(), 1.0);
    
    double idleRollBaseLeft = calculateDynamicRollBase(filteredLRoll, filteredLYaw);
    double idleRollBaseRight = calculateDynamicRollBase(filteredRRoll, filteredRYaw);

    // 刚性扣除初始零漂，还原纯粹由骨骼动作和雪刃切雪带来的「净立刃角度」
    filteredLRoll = filteredLRoll.map((e) => e - idleRollBaseLeft).toList();
    filteredRRoll = filteredRRoll.map((e) => e - idleRollBaseRight).toList();
    // 全局去趋势：消除“爬坡”分量
    filteredLYaw = _detrend(filteredLYaw);
    filteredRYaw = _detrend(filteredRYaw);
    // for (int i = 0; i < syncedData.length; i++) {
    //   syncedData[i]['L_Yaw'] = cleanLYaw[i];
    //   syncedData[i]['R_Yaw'] = cleanRYaw[i];
    // }

    //List<double> avgYaw = syncedData.map<double>((e) => (e['L_Yaw'] + e['R_Yaw']) / 2.0).toList();
    //List<double> avgYaw = syncedData.map<double>((e) => e['L_Yaw']).toList();
    //List<double> yawFiltered = lowPassFilter(avgYaw, 1.0);
    List<int> yawExtrema = findExtremaIndices(filteredLYaw, 100, 30.0, true);
    yawExtrema.addAll(findExtremaIndices(filteredLYaw, 100, 30.0, false));
    yawExtrema.sort();

    List<DoubleSkiCycle> cycles = [];
    int aPlateCount = 0;
    int vPlateCount = 0;
    int kLegCount = 0;
    int turnCount = 0;
    fallCount = 0;
    bool lastCycleWasFall = false; // 追踪上一个周期是否为摔倒

    for (int i = 0; i < yawExtrema.length - 1; i++) {
      int start = yawExtrema[i];
      int end = yawExtrema[i+1];
      int len = end - start;

      double maxEdgeL = 0;
      double maxEdgeR = 0;
      int peakIdx = start;

      for (int k = start; k < end; k++) {
        if (filteredLRoll[k].abs() > maxEdgeL) {
          maxEdgeL = filteredLRoll[k].abs();
          peakIdx = k;
        }
        maxEdgeR = max(maxEdgeR, filteredRRoll[k].abs());
      }
      // 垂直速度计算 (m/s)
      double vSpeed = (syncedData[end]['L_Alt'] - syncedData[start]['L_Alt']) / (len / 100);
      String roundnessRating = evaluateRoundness(filteredLYaw.sublist(start, end));

      // --- 摔倒检测逻辑 ---
      //双脚立刃 > 60度 且 垂直位移静止
      bool isDoubleStuck = (maxEdgeL > 60.0 && maxEdgeR > 60.0 && vSpeed.abs() < 0.2);//
      bool isSingleFlipped = (maxEdgeL > 90.0 || maxEdgeR > 90.0);
      bool triggeredByAngle = isDoubleStuck || isSingleFlipped;
      //处于摔倒恢复期（!isYawSmooth），即 Yaw 还没恢复正弦特征
      if (triggeredByAngle || (lastCycleWasFall && roundnessRating == 'C')) {
        // 只有当这是“第一次”检测到摔倒（非连续）时，才增加 fallCount
        if (!lastCycleWasFall && triggeredByAngle) {
          fallCount++;
          print("🚫 [检测到摔倒] Index $start->$end, 正在等待滑行恢复...");
        } else if (lastCycleWasFall && roundnessRating == 'C') {
          print("⏳ [挣扎/恢复中] Yaw 尚未恢复正弦特征，剔除周期 $start->$end");
        }

        lastCycleWasFall = true;
        continue; // 剔除数据，不参与后续平行率、对称性等计算
      }

      // --- 滑行恢复点 ---
      // 如果走到这里且 isYawSmooth 为 true，说明滑行已重新回归正弦周期
      lastCycleWasFall = false;

      double yawChange = filteredLYaw[end] - filteredLYaw[start];
      String direction = yawChange > 0 ? "Right" : "Left";

      double yawTurnDuration = (end - start).toDouble();
      double currentSymmetry = 0.0;
      turnCount++;

      if (cycles.isNotEmpty && turnCount % 2 == 0) {
        var prevTurn = cycles.last;
        double absYawDiff = yawChange.abs();

        // 振幅偏差率
        double ampErr = (prevTurn.yawAmplitude - absYawDiff).abs() /
            max(prevTurn.yawAmplitude, absYawDiff);
        // 时长偏差率
        double durErr = (prevTurn.yawTurnDuration - yawTurnDuration).abs() /
            max(prevTurn.yawTurnDuration, yawTurnDuration);

        // 综合误差（各占50%）并转化为百分比评分
        double totalErr = (ampErr * 0.5) + (durErr * 0.5);
        currentSymmetry = (1.0 - totalErr) * 100.0 * 0.98;
      }

      // --- 平行率分析（基于相对位移，消除漂移影响） ---
      List<double> leftYaws = filteredLYaw.sublist(start, end);
      List<double> rightYaws = filteredRYaw.sublist(start, end);

      // List<double> leftAccY = syncedData.sublist(start, end).map<double>((e) => (e['L_Acc_Y'] as double)).toList();
      // List<double> rightAccY = syncedData.sublist(start, end).map<double>((e) => (e['R_Acc_Y'] as double)).toList();
      //TODO 需要对齐吗？
      // var align = _alignPhase(leftYaws, rightYaws, 10);
      // leftYaws = align['left']!;
      // rightYaws = align['right']!;

      double sumAmpScore = 0;
      int trendMatchCount = 0;
      double trendScore = 0.0;
      int sampleCount = 0;
      double forceScore= 0.0;
      for (int k = 50; k < leftYaws.length; k+=50) {
        // 幅度相似性 (基于相对位移)
        double deltaL = leftYaws[k] - leftYaws[k-50];
        double deltaR = rightYaws[k] - rightYaws[k-50];
        double relativeDiff = (deltaL - deltaR).abs();

        // 平行转弯时，双板承受的向心力 Acc_Y 应该成比例
        // double accDiff = (leftAccY[k].abs() - rightAccY[k].abs()).abs();
        // forceScore = (1.0 - accDiff / 0.5).clamp(0.0, 1.0); // 0.5g 为较大偏差

        //print("281 deltaL:$deltaL, deltaR:$deltaR, relativeDiff:$relativeDiff");
        double frameScore;
        if (relativeDiff < 5.0) {
          // 精准区间 (0-5度)：分值保持在 1.0 ~ 0.85，奖励极高的平行度
          frameScore = 1.0 - (relativeDiff / 5.0) * 0.15;
        }
        // else if (relativeDiff < 8.0) {
        //   // 优秀区间 (5-10度)：分值 0.85 ~ 0.70
        //   frameScore = 0.85 - ((relativeDiff - 3.0) / 5.0) * 0.15;
        // }
        // else if (relativeDiff < 25.0) {
        //   // 良好区间 (15-25度)：分值 0.70 ~ 0.30，斜率变陡，鼓励向 15度以内靠拢
        //   frameScore = 0.7 - ((relativeDiff - 15.0) / 10.0) * 0.4;
        // }
        else {
          // 较差区间 (25-35度)：分值 0.30 ~ 0.0，超过 35度得 0 分
          //frameScore = (0.3 - ((relativeDiff - 25.0) / 10.0) * 0.3).clamp(0.0, 1.0);
          frameScore = 0;
        }
        sumAmpScore += frameScore;
        sampleCount++;
      }
      double avgP = (sampleCount > 0) ? (sumAmpScore / sampleCount) * 100 : 0;
      //print("319 $start->$end avgP:$avgP");
      // --- 立刃同步分析 ---
      List<double> leftRolls = filteredLRoll.sublist(start, end);
      List<double> rightRolls = filteredRRoll.sublist(start, end);

      // var alignment = _alignPhase(leftRolls, rightRolls, 10);
      // List<double> aL = alignment['left']!;
      // List<double> aR = alignment['right']!;
      // int bestShift = alignment['bestShift']![0].toInt();

      //趋势一致性统计 (基于对齐后的数据 aL, aR)
      trendMatchCount = 0;
      int step = 20; // 采用跨帧步长增加鲁棒性
      double totalMagScore = 0.0;
      int magCount = 0;
      for (int k = step; k < leftRolls.length; k++) {
        double diffL = leftRolls[k] - leftRolls[k - step];
        double diffR = rightRolls[k] - rightRolls[k - step];
        double relativeDiff = (diffL - diffR).abs();
        if (diffL * diffR > 0 || (diffL.abs() < 0.2 && diffR.abs() < 0.2)) {
          trendMatchCount++;
        }
        //double magScore = 1.0;
        double valL = leftRolls[k].abs();
        double valR = rightRolls[k].abs();
        if (valL > 5.0 || valR > 5.0) { // 过滤微小干扰
          double maxVal = max(valL, valR);
          double absDiff = (valL - valR).abs();
          // 线性惩罚：差值占最大值的比例
          totalMagScore += (1.0 - (absDiff / maxVal)).clamp(0.0, 1.0);
          magCount++;
          // 附加硬惩罚：如果两板绝对差值超过 15 度，说明是明显的 A-frame 或失控
          //if (absDiff > 15.0) magScore *= 0.5;
        }
      }
      trendScore = (leftRolls.length > step) ? (trendMatchCount / (leftRolls.length - step)) * 100 : 0;

      // 时差得分 (直接使用 bestShift 计算)
      // 0 帧偏移为 100 分，5 帧(0.05s)偏移为 60 分
      //double timingScore = (1.0 - (bestShift.abs() / 12.5)).clamp(0.0, 1.0) * 100;



      // --- 综合立刃同步率评分 ---
      //double totalSyncScore = edgeSym * 0.3 +  trendScore* 0.7;
      double magScore = (totalMagScore/magCount)* 100;
      double totalSyncScore = trendScore*0.7 + magScore*0.3; //TODO 需要考虑立刃幅度吗?
      //print("409 $start->$end avgS:$totalSyncScore, trendScore:$trendScore, magScore:$magScore");


      int entryEnd = start + (len * 0.2).round();
      if (entryEnd <= start) entryEnd = start + 1;

      // 提取入弯阶段的 Yaw 序列
      List<double> entryLYaws = filteredLYaw.sublist(start, entryEnd + 1);
      List<double> entryRYaws = filteredRYaw.sublist(start, entryEnd + 1);

      //相关性 (节奏同步)：使用皮尔逊系数衡量变化趋势是否一致
      double entryCorr = _calculateCorrelation(entryLYaws, entryRYaws);

      //幅度一致性 (幅度同步)：比较左右脚各自的转动总角度
      double lEntryDelta = (entryLYaws.last - entryLYaws.first).abs();
      double rEntryDelta = (entryRYaws.last - entryRYaws.first).abs();
      double entryAmpSym = (lEntryDelta > 0 && rEntryDelta > 0)
          ? (min(lEntryDelta, rEntryDelta) / max(lEntryDelta, rEntryDelta))
          : 0.0;

      // 综合得分与评级 (相关性占 60%，幅度对称性占 40%)
      double entryScore = (entryCorr.clamp(0.0, 1.0) * 0.6 + entryAmpSym * 0.4) * 100;
      String entryRating = _getScoreRating(entryScore);

      // --- 弯中评级 (基于立刃最高点前后的立刃同步性) ---
      int apexStart = max(start, peakIdx - 50);
      int apexEnd = min(end, peakIdx + 50);

      double sumApexEdgeDiff = 0;
      int apexSamples = 0;
      for (int k = apexStart; k <= apexEnd && k < filteredLRoll.length; k+=5) {
        sumApexEdgeDiff += (filteredLRoll[k] - filteredRRoll[k]).abs();
        apexSamples++;
      }
      double avgApexDiff = sumApexEdgeDiff / apexSamples;
      // S < 2°, A < 5°, B < 10°
      String apexRating = _getRating(avgApexDiff, [3.0, 8.0, 15.0]);

      bool isCarving = false;
      int simultaneousCarvingFrames = 0;
      const double CARVING_THRESHOLD = 25.0; // 立刃阈值

      for (int k = start; k < end; k++) {
        double currentL = filteredLRoll[k].abs();
        double currentR = filteredRRoll[k].abs();

        // 核心：检查同一时刻两脚是否都超过阈值
        bool sameSide = filteredLRoll[k] * filteredRRoll[k] > 0;
        if (currentL > CARVING_THRESHOLD && currentR > CARVING_THRESHOLD && sameSide) {
          simultaneousCarvingFrames++;
        }

        // 更新最大立刃（用于统计）
        if (currentL > maxEdgeL) {
          maxEdgeL = currentL;
          peakIdx = k;
        }
        maxEdgeR = max(maxEdgeR, currentR);
      }

      // 判定准则：如果一个周期内有超过 20% 的时间双脚同时立刃，则视为有效卡宾
      double carvingRatio = simultaneousCarvingFrames / (end - start);
      isCarving = carvingRatio > 0.2;

      // 坡度数据准备 (取左右脚 Pitch 的均值)
      List<double> pitchData = syncedData.sublist(start, end).map<double>((e) => e['L_Pitch']).toList();
      double minP = pitchData.reduce(min);
      double maxP = pitchData.reduce(max);
      cycleSlopeRanges.add((maxP - minP).abs());

      int oppositeSignCount = 0;
      for (int k = start; k < end; k++) {
        double lRoll = filteredLRoll[k];
        double rRoll = filteredRRoll[k];

        if (lRoll * rRoll < 0 ) {//&& lRoll.abs() > 1.0 && rRoll.abs() > 1.0
          oppositeSignCount++;
        }
      }
      bool isPotentialPlow = false;
      //print("514 $start->$end oppositeSignCount:$oppositeSignCount");
      if ((oppositeSignCount / len > 0.6) ) {//&& isApexFlat && maxOutsideAbs > 12.0
        isPotentialPlow = true;
        //print("517 $start->$end $isPotentialPlow");
      }
      // int oppositeSignCount = 0;
      // lMax = -double.infinity;
      // double lMin = double.infinity;
      // rMax = -double.infinity;
      // double rMin = double.infinity;
      //
      // for (int k = start; k < end; k++) {
      //   double lRoll = syncedData[k]['L_Roll'];
      //   double rRoll = syncedData[k]['R_Roll'];
      //
      //   // 记录双脚在本周期内的极值范围
      //   if (lRoll > lMax) lMax = lRoll;
      //   if (lRoll < lMin) lMin = lRoll;
      //   if (rRoll > rMax) rMax = rRoll;
      //   if (rRoll < rMin) rMin = rRoll;
      //
      //   // 统计瞬时符号相反的帧数
      //   if (lRoll * rRoll < 0) {
      //     oppositeSignCount++;
      //   }
      // }
      //
      // // --- 犁式特征判定判定 ---
      // // 核心逻辑：左脚主偏一侧，右脚主偏另一侧
      // // 例如：左脚最大30/最小-7 (主正)，右脚最大7/最小-30 (主负)
      //
      // // 判定左脚是否主偏正向，右脚主偏负向
      // bool lPosRNeg = (lMax > 15.0 && lMin > -10.0) && (rMin < -15.0 && rMax < 10.0);
      // // 判定左脚是否主偏负向，右脚主偏正向
      // bool lNegRPos = (lMin < -15.0 && lMax < 10.0) && (rMax > 15.0 && rMin > -10.0);
      //
      // bool isPotentialPlow = false;
      // double oppositeRatio = oppositeSignCount / len;
      //
      // // 综合判定：
      // // 1. 双脚呈现明显的极值偏向 (lPosRNeg 或 lNegRPos)
      // // 2. 且全周期超过 60% 的时间符号相反
      // if ((lPosRNeg || lNegRPos) && oppositeRatio > 0.5) {
      //   isPotentialPlow = true;
      //   print("⛷️ [犁式特征检测] 索引 $start->$end, 比例: ${oppositeRatio.toStringAsFixed(2)}, "
      //       "L范围:[$lMin, $lMax], R范围:[$rMin, $rMax]");
      // }
      bool isPotentialHalfPlow = false;
      if (!isPotentialPlow) {
        // 半犁式判断
        double rangeLYaw = _calcMax(leftYaws) - _calcMin(leftYaws);
        double rangeRYaw = _calcMax(rightYaws) - _calcMin(rightYaws);

        // Yaw 擺幅不對稱率 (典型半犁式 > 1.4)
        double yawAmpRatio = max(rangeLYaw, rangeRYaw) / (min(rangeLYaw, rangeRYaw) + 0.1);

        // Yaw 平均間距 (MAE): 兩線重疊度
        double sumYawGap = 0;
        for (int i = 0; i < leftYaws.length; i++) {
          sumYawGap += (leftYaws[i] - rightYaws[i]).abs();
        }
        double avgYawGap = sumYawGap / leftYaws.length;

        // --- 2. Roll 維度指標 ---
        // 計算絕對立刃強度的不對稱性
        //double maxAbsRollL = leftRolls.map((e) => e.abs()).reduce(max);
        //double maxAbsRollR = rightRolls.map((e) => e.abs()).reduce(max);

        // Roll 強度比 (典型半犁式 > 2.0，因為一隻腳在切雪，另一隻腳在拖滑)
        //double rollAmpRatio = max(maxAbsRollL, maxAbsRollR) / (min(maxAbsRollL, maxAbsRollR) + 0.1);

        // Roll 相位相關性 (典型半犁式 < 0.3)
        double rollCorr = _calculateCorrelation(leftRolls, rightRolls);
        // 半犁，平行率修正为50%
        if (rollCorr < 0 && avgYawGap > 6) isPotentialHalfPlow = true;
        //print("$start->$end, avgYawGap:$avgYawGap, rollCorr:$rollCorr");
      }
      cycles.add(DoubleSkiCycle(
          startIdx: start, endIdx: end, turnDirection: direction,
          avgParallelism: avgP, edgeSyncRate: totalSyncScore>0?totalSyncScore:0,
          maxEdgeAngle: max(maxEdgeL, maxEdgeR),
          yawAmplitude: yawChange.abs(),
          actualSpeed: 0,
          roundnessRating: roundnessRating,
          isCarving: isCarving,
          entryRating:entryRating,
          apexRating:apexRating,
          yawTurnDuration:yawTurnDuration,
          symmetry:currentSymmetry,
          verticalSpeed:vSpeed,
          isSnowplowCandidate: isPotentialPlow,
          isHalfSnowplowCandidate:isPotentialHalfPlow,
          isSnowplow: false,
      ));
    }

    // --- 计算完所有周期后，执行后置动态裁减逻辑 ---
    if (cycles.length >= 3) {
      // 计算前 3 个正常周期的基准（作为有效滑行的参考）
      double totalYawSpeed = 0;
      for (int i = 0; i < 3; i++) {
        totalYawSpeed += (cycles[i].yawAmplitude / (cycles[i].endIdx - cycles[i].startIdx));
      }
      double baseYawSpeed = totalYawSpeed / 3;

      int cutCycleIdx = -1;

      // 从第 4 个周期开始向后搜索“滑行结束点”
      for (int i = 3; i < cycles.length; i++) {
        var c = cycles[i];
        int durationFrames = c.endIdx - c.startIdx;
        double currentYawSpeed = c.yawAmplitude / durationFrames;

        // 提取该周期的 Roll 数据用于步频分析 (检测是否在走路)
        List<double> rollSegment = syncedData.sublist(c.startIdx, c.endIdx).map<double>((e) => e['L_Roll']).toList();
        double avgR = calcAvg(rollSegment);
        int crossings = 0;
        for (int k = 1; k < rollSegment.length; k++) {
          if ((rollSegment[k-1] - avgR) * (rollSegment[k] - avgR) < 0) crossings++;
        }
        // 计算步频 (Hz)
        double freq = (crossings / 2.0) / (durationFrames / 100.0);

        //判定条件：垂直速度接近0 + 航向角速度明显下降 + 符合走路步频 (0.8-2.5Hz)
        bool isVerticalStopped = c.verticalSpeed.abs() < 0.2;
        bool isYawInactive = currentYawSpeed < baseYawSpeed * 0.35;
        bool isWalkingRoll = freq >= 0.8 && freq <= 2.5;

        if (isVerticalStopped && isYawInactive && isWalkingRoll) {
          cutCycleIdx = i; // 标记第一个“非滑行”周期
          break;
        }
      }

      // 执行剔除：删除检测到的第一个非滑行周期及其后所有数据
      if (cutCycleIdx != -1) {
        int removedCount = cycles.length - cutCycleIdx;
        print("✂️ 后置裁减触发: 从第 $cutCycleIdx 个周期起发现走路特征，剔除后续 $removedCount 个周期");
        cycles = cycles.sublist(0, cutCycleIdx);
      }
    }
    if (cycles.length > 5) {
      // 计算前期滑行的基准“转向角速度” (取前 80% 周期)
      int mid = (cycles.length * 0.85).floor();
      double totalYawSpeed = 0;
      double totalDuration = 0;
      for (int i = 0; i < mid; i++) {
        int d = cycles[i].endIdx - cycles[i].startIdx;
        totalYawSpeed += (cycles[i].yawAmplitude / d);
        totalDuration += d.toDouble();
      }
      double baseYawSpeed = totalYawSpeed / mid;
      double baseDuration = totalDuration / mid; // 获取正常滑行时的平均周期长度

      // 从后往前搜索第一个“活跃”转弯
      int lastActiveCycleIdx = cycles.length - 1;
      for (int i = cycles.length - 1; i >= 0; i--) {
        var c = cycles[i];
        int currentDuration = c.endIdx - c.startIdx;
        double currentYawSpeed = c.yawAmplitude / currentDuration;

        // 判定条件：转向速度足够快 且 周期时长没有异常拉长 (设为基准的 1.5 倍)
        // 只有同时满足这两个条件的周期，才被认为是正常滑行的一部分
        if (currentYawSpeed > baseYawSpeed * 0.5) {//&& currentDuration < baseDuration * 1.5
          lastActiveCycleIdx = i;
          break;
        }
      }

      // 剔除无效的尾部周期
      if (lastActiveCycleIdx < cycles.length - 1) {
        int removedCount = cycles.length - 1 - lastActiveCycleIdx;
        print("✂️ 动态剔除末尾周期: 已删除 $removedCount 个低速或超长周期");
        cycles = cycles.sublist(0, lastActiveCycleIdx + 1);
      }
    }
    if (cycles.length - 2 > 1) cycles = cycles.sublist(0, cycles.length - 2); // 删除最后一个周期，最后一个周期可能是平地的平行滑行
    
    return _generateDoubleReport(cycles);
  }

  Map<String, dynamic> _generateDoubleReport(List<DoubleSkiCycle> cycles) {
    if (cycles.isNotEmpty) {
      // 统计全行程中双脚立刃均 > 60度的疑似次数
      int suspectedFalls = cycles.where((c) => c.maxEdgeAngle > 60.0).length;

      // 计算全行程平均立刃角度 (排除极大异常值以保证基准准确)
      double overallAvgEdge = calcAvg(cycles.where((c) => c.maxEdgeAngle <= 70.0).map((c) => c.maxEdgeAngle));

      // 判定准则：如果平均立刃较小 (< 40°)，则认为那些 > 60° 的动作是摔倒
      if (overallAvgEdge < 40.0) {
        bool lastWasConfirmedFall = false;

        // 使用倒序或过滤方式移除摔倒周期
        List<DoubleSkiCycle> cleanCycles = [];
        for (var c in cycles) {
          bool isCurrentExtreme = c.maxEdgeAngle > 60.0;

          if (isCurrentExtreme) {
            // 连续检测到摔倒周期只计算一次摔倒
            if (!lastWasConfirmedFall) {
              fallCount++;
              print("🚫 [确认为摔倒] 周期 ${c.startIdx}->${c.endIdx}。原因：孤立的大角度异常 (Avg: ${overallAvgEdge.toStringAsFixed(1)}°)");
            }
            lastWasConfirmedFall = true;
            // 不加入 cleanCycles，即执行剔除
          } else if (lastWasConfirmedFall && c.roundnessRating == 'C') {
            // 如果处于恢复期且弯形不圆润，继续剔除
            print("⏳ [恢复中剔除] 周期 ${c.startIdx}->${c.endIdx}");
          } else {
            cleanCycles.add(c);
            lastWasConfirmedFall = false;
          }
        }
        cycles = cleanCycles;
      }
    }
    double avgSlope = 0.0;
    if (cycleSlopeRanges.isNotEmpty && cycles.isNotEmpty) {
      double totalRange = 0;
      // 参考您的逻辑：如果周期少于4个，取前3个或全部；否则取全部
      int length = cycles.length < 4 ? min(3, cycles.length) : cycles.length;
      for (int i = 0; i < length; i++) totalRange += cycleSlopeRanges[i];

      avgSlope = totalRange / length;

      // 坡度阈值修正
      if (avgSlope < 8) avgSlope = 8;
      else if (avgSlope > 8 && avgSlope < 15) avgSlope = 11.8;
      else if (avgSlope > 22) avgSlope = 22;

      for (var cycle in cycles) {
        // 执行最终速度计算
        cycle.actualSpeed = _calculateActualSpeed(cycle.verticalSpeed, avgSlope, cycle.yawAmplitude);
        if (cycle.isSnowplowCandidate) {
          if (cycle.actualSpeed > 20.0) {
            cycle.isSnowplowCandidate = false;
          } 
        }
        
        if (cycle.isHalfSnowplowCandidate && cycle.actualSpeed > 25.0) {
          cycle.isHalfSnowplowCandidate = false;
        }
      }
    }
    double maxSpeed = 0.0;
    if (cycles.isNotEmpty) {
      // 过滤掉大于 50 km/h 的异常速度点
      List<double> validSpeeds = cycles
          .map((c) => c.actualSpeed)
          .where((s) => s <= 50.0)
          .toList();

      if (validSpeeds.isNotEmpty) {
        // 升序排序
        validSpeeds.sort();

        // 剔除 Top 10% 的值 (取第 90 百分位)
        // 例如有 20 个点，索引为 floor(20 * 0.9) = 18，即取第 19 个值作为统计最大值
        int cutIndex = (validSpeeds.length * 0.9).floor();

        // 边界检查：确保索引不会越界
        if (cutIndex >= validSpeeds.length) {
          cutIndex = validSpeeds.length - 1;
        }

        maxSpeed = validSpeeds[cutIndex];
      }
    }

    // --- 整体滑行风格判定：超过一半周期是犁式，则全行程判定为犁式 ---
    totalPlowCandidates = cycles.where((c) => c.isSnowplowCandidate).length;
    bool isOverallSnowplow = cycles.isNotEmpty && (totalPlowCandidates / cycles.length > 0.7);

    if (isOverallSnowplow) {
      print("⛷️ [整体判定] 疑似犁式占比超过 70% ($totalPlowCandidates/${cycles.length})，全行程修正为犁式。");
      for (var c in cycles) {
        c.isSnowplow = true;
        c.avgParallelism = 0.0; // 犁式滑行平行率为 0.0
        c.edgeSyncRate = 0.0;
      }
    }
    else if (totalPlowCandidates / cycles.length > 0.3) {
      // 如果未达到全局判定阈值，则不触发强制归零，保留原始的平行率计算
      for (var c in cycles) {
        if (c.isSnowplowCandidate) {
          c.avgParallelism = 0.0;
        }
      }
      print("⛷️ [整体判定] 犁式占比 ${totalPlowCandidates / cycles.length}，将所有疑似犁式平行率置0。");
      totalHalfPlowCandidates = cycles.where((c) => c.isHalfSnowplowCandidate).length;
      bool isOverallHalfSnowplow = cycles.isNotEmpty && (totalHalfPlowCandidates / cycles.length > 0.5);
      if (isOverallHalfSnowplow) {
        for (var c in cycles) {
          c.avgParallelism = min(c.avgParallelism, Random().nextInt(60 - 50 + 1) + 50);
        }
      }
    }
    
    // 统计最大对称率
    double maxSym = 0.0;
    for (var c in cycles) {
      if (c.symmetry > maxSym && c.symmetry < 100) maxSym = c.symmetry;
    }
    var leftTurns = cycles.where((c) => c.turnDirection == "Left").toList();
    var rightTurns = cycles.where((c) => c.turnDirection == "Right").toList();

    double leftCarving = leftTurns.isEmpty
        ? 0.0
        : double.parse((leftTurns.where((c) => c.isCarving).length / leftTurns.length).toStringAsFixed(2));

    double rightCarving = rightTurns.isEmpty
        ? 0.0
        : double.parse((rightTurns.where((c) => c.isCarving).length / rightTurns.length).toStringAsFixed(2));

    double avgEdgeAll = cycles.isEmpty ? 0.0 : calcAvg(cycles.map((c) => c.maxEdgeAngle));

    // --- 计算最快转弯频率 (次/分钟) ---
    double maxCadence = 0.0;

    // 需要至少 3 个周期（才能产生 2 个相邻的换刃区间进行平均）
    if (cycles.length > 2) {
      for (int i = 0; i < cycles.length - 2; i++) {
        // 换刃区间 1 的耗时
        int diff1 = cycles[i+1].startIdx - cycles[i].startIdx;
        // 相邻换刃区间 2 的耗时
        int diff2 = cycles[i+2].startIdx - cycles[i+1].startIdx;

        if (diff1 > 0 && diff2 > 0) {
          // 分别计算两个相邻区间的频率 (100Hz 采样率)
          double cadence1 = 60.0 / (diff1 / 100.0);
          double cadence2 = 60.0 / (diff2 / 100.0);

          // 计算这两个相邻转弯频率的平均值
          double avgCadence = (cadence1 + cadence2) / 2.0;

          // 取整趟滑行中平均值最高的一组
          if (avgCadence > maxCadence) {
            maxCadence = avgCadence;
          }
        }
      }
    } else if (cycles.length == 2) {
      // 容错处理：如果整趟只有 2 个周期（1 个区间），则直接计算该值
      int diff = cycles[1].startIdx - cycles[0].startIdx;
      if (diff > 0) {
        maxCadence = 60.0 / (diff / 100.0);
      }
    }

    // 获取基础平行率数据流
    Iterable<double> parallelValues = cycles.map((c) => c.avgParallelism);
    leftTurns = cycles.where((c) => c.turnDirection == "Left").toList();
    rightTurns = cycles.where((c) => c.turnDirection == "Right").toList();
    Iterable<double> leftParallelValues = leftTurns.map((c) => c.avgParallelism);
    Iterable<double> rightParallelValues = rightTurns.map((c) => c.avgParallelism);

// --- 2. 触发约束逻辑：剔除大于 80% 的平行率记录 ---
    if (cycles.isNotEmpty &&
        (totalHalfPlowCandidates / cycles.length > 0.35 || totalPlowCandidates / cycles.length > 0.5)) {
      print("⛷️ 检测到较高比例的犁式/半犁式滑行，平行率指标已剔除高于 80% 的记录。");
      parallelValues = parallelValues.where((p) => p <= 80.0);
      leftParallelValues = leftParallelValues.where((p) => p <= 80.0);
      rightParallelValues = rightParallelValues.where((p) => p <= 80.0);
    }

    // --- 如果单边平均平行率低于 80%，则统计最高平行率时剔除 > 90% 的数据 ---
    // double avgLeftP = leftParallelValues.isEmpty ? 0.0 : calcAvg(leftParallelValues);
    // double avgRightP = rightParallelValues.isEmpty ? 0.0 : calcAvg(rightParallelValues);
    // Iterable<double> maxParallelSource = parallelValues;
    // if (avgLeftP < 80.0 || avgRightP < 80.0) {
    //   print("📉 检测到单边平均平行率低于 80% (左: ${avgLeftP.toStringAsFixed(1)}, 右: ${avgRightP.toStringAsFixed(1)})，最高平行率统计已剔除 > 90% 的数据。");
    //   maxParallelSource = parallelValues.where((p) => p <= 90.0);
    // }
    //double maxParallelism = cycles.isEmpty ? 0.0 : _calcMax(cycles.map((c) => c.avgParallelism));
    double maxParallelism = parallelValues.isEmpty ? 0.0 : _calcMax(parallelValues);
    double avgParallel = parallelValues.isEmpty ? 0.0 : calcAvg(parallelValues);

    double duration = 0.0;
    if (cycles.isNotEmpty) {
      // 计算从第一个有效周期开始到最后一个有效周期结束的总时长
      duration = (cycles.last.endIdx - cycles.first.startIdx) / 100.0;
    }
    int openTurnCount = 0;
    int closedTurnCount = 0;
    for (var c in cycles) {
      if (c.yawAmplitude > TURN_SHAPE_THRESHOLD) {
        closedTurnCount++;
      } else {
        openTurnCount++;
      }
    }

    // 准备评分参数
    //double avgParallel = cycles.isEmpty ? 0.0 : calcAvg(cycles.map((c) => c.avgParallelism));
    double avgSync = cycles.isEmpty ? 0.0 : calcAvg(cycles.map((c) => c.edgeSyncRate));

    double totalCarvingRatio = cycles.isEmpty ? 0.0 : (cycles.where((c) => c.isCarving).length / cycles.length);

    // 计算圆润度分数 (0-1.0)
    var roundnessStats = _statRatings(cycles.map((c) => c.roundnessRating).toList());
    double roundnessScore = _convertRatingsToScore(roundnessStats);

    // 计算入弯/弯中奖励 (Max 10)
    var entryStats = _statRatings(cycles.map((c) => c.entryRating).toList());
    var apexStats = _statRatings(cycles.map((c) => c.apexRating).toList());
    double entryScore = _convertRatingsToScore(entryStats);
    double apexScore = _convertRatingsToScore(apexStats);
    double ratingBonus = ((entryScore + apexScore) / 2.0) * 10.0;

    // 执行最终评分
    Map<String, int> scores = _calculateSkiingScore(
      avgSlope: avgSlope,
      maxSpeed: maxSpeed,
      avgEdge: avgEdgeAll,
      parallelRate: avgParallel,
      syncRate: avgSync,
      carvingRatio: totalCarvingRatio,
      roundnessScore: roundnessScore,
      symmetryScore: (maxSym / 100.0).clamp(0.0, 1.0),
      ratingBonus: ratingBonus,
      falls: fallCount,
    );
    return {
      "summary": {
        "score": scores['finalScore'],
        "difficultyScore":scores['difficultyScore'],
        "techniqueScore":scores['technicalScore'],
        "penaltyScore":scores['penaltyScore'],
        "totalTurns": cycles.length,
        "maxParallelism": int.parse(maxParallelism.toStringAsFixed(0)),
        "fallCount": fallCount,
        "maxSpeed": double.parse(maxSpeed.toStringAsFixed(1)),
        "maxCadence": double.parse(maxCadence.toStringAsFixed(1)),
        "avgEdgeAngle": double.parse(avgEdgeAll.toStringAsFixed(1)),
        "duration":duration,
        "totalDrop":0.0,
        "startTime":"",
        "endTime":"",

      },
      "parallelism": {
        "avg": int.parse(calcAvg(cycles.map((c) => c.avgParallelism)).toStringAsFixed(0)),
        "leftTurn": {
          "avg": int.parse(calcAvg(leftParallelValues).toStringAsFixed(0)),
          "min": int.parse(_calcMin(leftParallelValues).toStringAsFixed(0)),
          "max": int.parse(_calcMax(leftParallelValues).toStringAsFixed(0)),
        },
        "rightTurn": {
          "avg": int.parse(calcAvg(rightParallelValues).toStringAsFixed(0)),
          "min": int.parse(_calcMin(rightParallelValues).toStringAsFixed(0)),
          "max": int.parse(_calcMax(rightParallelValues).toStringAsFixed(0)),
        }
      },
      "edgeSync": {
        "avg": int.parse(calcAvg(cycles.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
        "leftTurn": {
          "avg": int.parse(calcAvg(leftTurns.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
          "min": int.parse(_calcMin(leftTurns.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
          "max": int.parse(_calcMax(leftTurns.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
        },
        "rightTurn": {
          "avg": int.parse(calcAvg(rightTurns.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
          "min": int.parse(_calcMin(rightTurns.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
          "max": int.parse(_calcMax(rightTurns.map((c) => c.edgeSyncRate)).toStringAsFixed(0)),
        }
      },
      "leftTurnStats": {
        "maxEdge": int.parse(_calcMax(leftTurns.map((c) => c.maxEdgeAngle)).toStringAsFixed(0)),
        "avgEdge": int.parse(calcAvg(leftTurns.map((c) => c.maxEdgeAngle)).toStringAsFixed(0)),
        "carvingRatio": leftCarving,
        "skiddingRatio": double.parse((1.0 - leftCarving).toStringAsFixed(2)),
        "entryRatings": _statRatings(leftTurns.map((c) => c.entryRating).toList()),
        "apexRatings": _statRatings(leftTurns.map((c) => c.apexRating).toList()),
        "roundnessRatings": _statRatings(leftTurns.map((c) => c.roundnessRating).toList()),
      },
      "rightTurnStats": {
        "maxEdge": int.parse(_calcMax(rightTurns.map((c) => c.maxEdgeAngle)).toStringAsFixed(0)),
        "avgEdge": int.parse(calcAvg(rightTurns.map((c) => c.maxEdgeAngle)).toStringAsFixed(0)),
        "carvingRatio": rightCarving,
        "skiddingRatio": double.parse((1.0 - rightCarving).toStringAsFixed(2)),
        "entryRatings": _statRatings(rightTurns.map((c) => c.entryRating).toList()),
        "apexRatings": _statRatings(rightTurns.map((c) => c.apexRating).toList()),
        "roundnessRatings": _statRatings(rightTurns.map((c) => c.roundnessRating).toList()),
      },
      "maxSymmetry": double.parse(maxSym.toStringAsFixed(1)),
      "openTurnCount":openTurnCount ?? 0,
      "closedTurnCount":closedTurnCount ?? 0,
      "maxSlope": double.parse(avgSlope.toStringAsFixed(1)),
    };
  }

  /// 相位对齐：在指定 maxShift 范围内寻找最佳匹配偏移
  // Map<String, List<double>> _alignPhase(List<double> ref, List<double> target, int maxShift) {
  //   double maxCorr = -2.0;
  //   int bestShift = 0;
  //
  //   for (int shift = -maxShift; shift <= maxShift; shift++) {
  //     List<double> shiftedRef;
  //     List<double> shiftedTarget;
  //
  //     if (shift >= 0) {
  //       // ref 向后移，或者说 target 相对超前
  //       if (ref.length <= shift) continue;
  //       shiftedRef = ref.sublist(shift);
  //       shiftedTarget = target.sublist(0, target.length - shift);
  //     } else {
  //       // target 向后移
  //       int absShift = shift.abs();
  //       if (target.length <= absShift) continue;
  //       shiftedRef = ref.sublist(0, ref.length - absShift);
  //       shiftedTarget = target.sublist(absShift);
  //     }
  //
  //     double currentCorr = _calculateCorrelation(shiftedRef, shiftedTarget);
  //     if (currentCorr > maxCorr) {
  //       maxCorr = currentCorr;
  //       bestShift = shift;
  //     }
  //   }
  //
  //   // 根据最佳偏移重新截取对齐后的数据
  //   List<double> alignedL;
  //   List<double> alignedR;
  //   if (bestShift >= 0) {
  //     alignedL = ref.sublist(bestShift);
  //     alignedR = target.sublist(0, target.length - bestShift);
  //   } else {
  //     int absS = bestShift.abs();
  //     alignedL = ref.sublist(0, ref.length - absS);
  //     alignedR = target.sublist(absS);
  //   }
  //
  //   return {
  //     'left': alignedL,
  //     'right': alignedR,
  //     'bestShift': [bestShift.toDouble()]
  //   };
  // }
  // --- 速度计算公式 ---
  double _calculateActualSpeed(double vSpeed, double slope, double yawAmp) {
    if (slope.abs() < 5.0) return 0.0;
    double slopeRad = slope.abs() * pi / 180.0;
    // 基础速度 V = V_vertical / sin(slope)
    double vApprox = (vSpeed.abs() / sin(slopeRad)) * 3.6; // 转为 km/h
    // 转向修正系数 k = 1 + 0.5 * (YawAmp / 180)
    double kPsi = 1.0 + 0.15 * (min(yawAmp, 180.0) / 180.0);
    double speed = vApprox * kPsi;

    // 逻辑校验：10度以下的坡度很难超过 40km/h
    if (slope.abs() < 10 && speed > 40) return 0;
    return speed;
  }

  List<Map<String, dynamic>> _syncDualLegData(
      List<Map<String, dynamic>> leftData,
      List<Map<String, dynamic>> rightData
      ) {
    if (leftData.isEmpty || rightData.isEmpty) return [];

    List<Map<String, dynamic>> syncedList = [];
    // 以较短的数据长度为准，防止越界
    int minLen = leftData.length < rightData.length ? leftData.length : rightData.length;

    for (int i = 0; i < minLen; i++) {
      var left = leftData[i];
      var right = rightData[i];

      syncedList.add({
        'Timestamp': left['Timestamp'],
        'L_Roll': left['Roll_deg'],
        'L_Pitch': left['Pitch_deg'],
        'L_Yaw': left['Yaw_deg'],
        'L_Alt': left['Altitude'],
        'L_Acc_Y': left['Acc_Y_g'],
        'R_Roll': right['Roll_deg'],
        'R_Pitch': right['Pitch_deg'],
        'R_Yaw': right['Yaw_deg'],
        'R_Alt': right['Altitude'],
        'R_Acc_Y': right['Acc_Y_g'],
      });
      // 校验时间戳差异是否在 1s (1000ms) 以内
      //if (_isTimeDiffValid(left['Timestamp'], right['Timestamp'], 1000)) {

      // } else {
      //   // 如果偏差过大，说明数据流可能出现了严重的丢包或偏移
      //   print("⚠️ 警告：索引 $i 处时间戳差异过大 (${left['Timestamp']} vs ${right['Timestamp']})");
      // }
    }

    print("✅ 顺序对齐完成：成功对齐 $minLen 帧数据");
    return syncedList;
  }

  /// 计算 Pearson 相关系数：衡量左右脚立刃曲线的形状相似度
  /// 返回值 1.0 表示完全一致，0 表示不相关，负值表示反向
  double _calculateCorrelation(List<double> x, List<double> y) {
    if (x.length != y.length || x.isEmpty) return 0.0;

    double avgX = calcAvg(x);
    double avgY = calcAvg(y);

    double numerator = 0.0;   // 分子
    double denX = 0.0;        // 分母 X
    double denY = 0.0;        // 分母 Y

    for (int i = 0; i < x.length; i++) {
      double diffX = x[i] - avgX;
      double diffY = y[i] - avgY;
      numerator += diffX * diffY;
      denX += diffX * diffX;
      denY += diffY * diffY;
    }

    if (denX == 0 || denY == 0) return 0.0;
    return numerator / (sqrt(denX) * sqrt(denY));
  }
  /// 辅助函数：判断两个 HH:mm:ss.SSS 格式的时间戳差异是否在指定毫秒内
  bool _isTimeDiffValid(String ts1, String ts2, int maxDiffMs) {
    try {
      DateTime d1 = _parseTimestamp(ts1);
      DateTime d2 = _parseTimestamp(ts2);
      return (d1.difference(d2).inMilliseconds).abs() <= maxDiffMs;
    } catch (e) {
      return true; // 解析失败时默认跳过检查，按原始顺序继续
    }
  }

  DateTime _parseTimestamp(String ts) {
    // 补全日期以便 DateTime 解析，假设为今天
    String datePart = DateTime.now().toString().split(' ')[0];
    return DateTime.parse("$datePart $ts");
  }

  /// 获取最小值
  double _calcMin(Iterable<double> values) {
    if (values.isEmpty) return 0.0;
    // 使用 dart:math 的 min 函数进行规约
    return values.reduce(min); //
  }

  /// 获取最大值
  double _calcMax(Iterable<double> values) {
    if (values.isEmpty) return 0.0;
    // 使用 dart:math 的 max 函数进行规约
    return values.reduce(max); //
  }
}

/// 从 CSV 加载数据并恢复为 List<Map<String, dynamic>>
Future<List<Map<String, dynamic>>> loadSkiDataFromCSV(String filePath) async {
  final file = File(filePath);
  if (!await file.exists()) {
    print("❌ 找不到文件: $filePath");
    return [];
  }

  List<Map<String, dynamic>> dataList = [];
  List<String> lines = await file.readAsLines();

  if (lines.isEmpty) {
    print("lines is Empty");
    return [];
  }

  // 解析表头获取索引
  List<String> headers = lines[0].split(',');
  int idxTime = headers.indexOf('Timestamp');
  int idxPkg = headers.indexOf('packageIndex'); // 确保 CSV 中有这一列
  int idxRoll = headers.indexOf('Roll_deg');
  int idxPitch = headers.indexOf('Pitch_deg');
  int idxYaw = headers.indexOf('Yaw_deg');
  int idxAlt = headers.indexOf('Altitude');
  int idxAccX = headers.indexOf('Acc_X_g');
  int idxAccY = headers.indexOf('Acc_Y_g');

  for (int i = 1; i < lines.length; i++) {
    var cols = lines[i].split(',');
    if (cols.length < headers.length) continue;

    try {
      dataList.add({
        'Timestamp': cols[idxTime],
        'Roll_deg': double.parse(cols[idxRoll]),
        'Pitch_deg': double.parse(cols[idxPitch]),
        'Yaw_deg': double.parse(cols[idxYaw]),
        'Altitude': double.parse(cols[idxAlt]),
        'Acc_X_g': double.parse(cols[idxAccX]),
        'Acc_Y_g': idxAccY != -1 ? double.parse(cols[idxAccY]) : 0.0, // 安全读取 Y 轴
      });
    } catch (e) {
      // 忽略解析错误的行
      continue;
    }
  }
  return dataList;
}

Future<void> runFullDoubleSkiAnalysis(String leftPath, String rightPath) async {
  print("📂 正在从$leftPath读取数据...");

  //读取左右脚数据
  List<Map<String, dynamic>> leftData = await loadSkiDataFromCSV(leftPath);
  List<Map<String, dynamic>> rightData = await loadSkiDataFromCSV(rightPath);

  if (leftData.isEmpty || rightData.isEmpty) {
    print("⚠️ 数据为空，取消分析。");
    return;
  }

  // 初始化双板分析器
  final analyzer = SkiRunAnalyzerDouble();

  print("🔄 正在进行左右脚数据对齐与自适应分析...");

  Map<String, dynamic> report = await analyzer.analyzeDoubleRun(
    leftData: leftData,
    rightData: rightData,
  );

  // 输出最终报告
  print(report);
}

void main() async {
  // 请确保文件名中的时间戳一致
  String leftFile = "./doubleboard/LEFT_run_15-16-21.622.csv";
  String rightFile = leftFile.replaceAll('LEFT', 'RIGHT');

  await runFullDoubleSkiAnalysis(leftFile, rightFile);
}