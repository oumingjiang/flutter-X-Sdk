import 'dart:math';
double SAMPLING_RATE = 100;
//// 行走检测参数
double WALKING_FREQ_MIN = 0.8;   // 0.8Hz
double WALKING_FREQ_MAX = 2.5;   // 2.5Hz (步频上限)
double WALKING_YAW_LIMIT = 20.0;  // 行走时 2秒内的 Yaw 变化不应超过 20度
double WALKING_ROLL_AMP_MIN = 8.0; // 行走时 Roll 的摆动幅度应有一定规模

/// analysis 功能函数
/// 识别行走区间：特征为 Roll/Pitch 同步高频摆动，且 Yaw 无大幅度转向
List<List<int>> detectWalkingSegments(List<double> rollData, List<double> pitchData, List<double> yawData) {
  List<List<int>> segments = [];
  int windowSize = 200; // 2秒窗口
  int step = 100;       // 1秒步长

  for (int i = 0; i <= rollData.length - windowSize; i += step) {
    var rollWin = rollData.sublist(i, i + windowSize);
    var pitchWin = pitchData.sublist(i, i + windowSize);

    double rFreq = calculateFrequency(rollWin);
    double pFreq = calculateFrequency(pitchWin);

    // 行走时 Yaw 应该只是抖动，没有明显的转弯弧度
    double yawRange = calculateAngleRangeInWindow(yawData, i + windowSize, windowSize);

    // 计算幅度，确保不是完全静止的噪声
    double rMax = rollWin.reduce(max);
    double rMin = rollWin.reduce(min);
    double rAmp = (rMax - rMin).abs();

    // 判断逻辑：Roll 和 Pitch 频率均在行走区间，且无明显转向
    if (rFreq >= WALKING_FREQ_MIN && rFreq <= WALKING_FREQ_MAX &&
        pFreq >= WALKING_FREQ_MIN && pFreq <= WALKING_FREQ_MAX &&
        yawRange < WALKING_YAW_LIMIT && rAmp > WALKING_ROLL_AMP_MIN) {

      if (segments.isNotEmpty && segments.last[1] >= i) {
        segments.last[1] = i + windowSize;
      } else {
        segments.add([i, i + windowSize]);
      }
    }
  }
  return segments;
}
///////////////////////////////////
bool checkYawSmoothness(List<double> yawSegment) {
  print("utils 47 length:${yawSegment.length}");
  if (yawSegment.length < 5) return false;

  // 方法 1: 使用之前定义的 evaluateRoundness (R-Squared)
  // 走刃时的 Yaw 变化通常是平滑的曲线，接近线性变化（恒定角速度）
  String roundness = evaluateRoundness(yawSegment);
  print("utils 52 roundness:$roundness");
  // 如果 Yaw 变化非常线性 (S/A/B)，视为平滑
  if (roundness == 'S' || roundness == 'A' || roundness == 'B') return true;

  // 方法 2: 补充检查 Yaw 效率 (Feature A: Amplitude vs Path)
  // 如果搓雪，会有很多微小的震荡，导致路径长度远大于净幅度
  double netChange = (yawSegment.last - yawSegment.first).abs();
  double pathLength = 0.0;
  for(int i=1; i<yawSegment.length; i++) {
    pathLength += (yawSegment[i] - yawSegment[i-1]).abs();
  }

  if (netChange < 1.0) return false; // 几乎没转
  double efficiency = netChange / pathLength;

  // 效率 > 0.85 说明 Yaw 变化非常直接，没有太多震荡 (Low Frequency)
  return efficiency > 0.85;
}
/// 换刃时机评级
String rateEdgeTiming(double pNorm) {
  if (pNorm < 0.15) return 'S';
  if (pNorm <= 0.3) return 'A';
  if (pNorm <= 0.45) return 'B';
  return 'C';
}
/// 圆润度评级
String evaluateRoundness(List<double> yaw) {
  if (yaw.length < 5) return "C";

  int n = yaw.length;
  double sumX = 0.0, sumY = 0.0, sumXY = 0.0, sumX2 = 0.0;

  for (int i = 0; i < n; i++) {
    double x = i.toDouble();
    double y = yaw[i];
    sumX += x;
    sumY += y;
    sumXY += x * y;
    sumX2 += x * x;
  }

  double slope = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);
  double intercept = (sumY - slope * sumX) / n;

  double ssTot = 0.0;
  double ssRes = 0.0;
  double meanY = sumY / n;

  for (int i = 0; i < n; i++) {
    double y = yaw[i];
    double yPred = slope * i + intercept;
    ssRes += (y - yPred) * (y - yPred);
    ssTot += (y - meanY) * (y - meanY);
  }

  if (ssTot < 0.001) return "C";

  double rSquared = 1.0 - (ssRes / ssTot);
  // double totalTurnAngle = (yaw.last - yaw.first).abs();
  // if (totalTurnAngle < 10.0) return "Straight";

  if (rSquared >= 0.99) return "S";
  if (rSquared >= 0.97) return "A";
  if (rSquared >= 0.935) return "B";
  if (rSquared >= 0.80) return "C";
  return "C";
}
List<int> findEdgeTransitions(List<double> segment) {
  List<int> transitions = [];
  if (segment.length < 2) return [];
  for (int i = 1; i < segment.length; i++) {
    if (segment[i].sign != segment[i - 1].sign && segment[i-1] != 0) {
      transitions.add(i - 1);
    }
  }
  return transitions;
}

// // 计算连续的垂直速度 (用于判断摔倒后的静止)
// List<double> calculateContinuousVSpeed(List<double> altitude) {
//   List<double> vSpeed = List.filled(altitude.length, 0.0);
//   int window = 100; // 1秒窗口
//   for (int i = window; i < altitude.length; i++) {
//     // 这里的 vSpeed 是单位 m/s (假设采样率100Hz，100个点间隔即1秒)
//     vSpeed[i] = altitude[i] - altitude[i - window];
//   }
//   return vSpeed;
// }

double calculateAngleRangeInWindow(List<double> data, int endIndex, int windowSize) {
  // 增加边界检查，防止索引越界
  if (endIndex >= data.length) endIndex = data.length - 1;
  if (endIndex < windowSize) return 0.0;

  int startIndex = endIndex - windowSize;

  // 我们通过累加相邻两点的“最小夹角”来重建一段连续的相对角度曲线
  // 然后取这段曲线的最大值减最小值
  double currentRelativeAngle = 0.0;
  double maxRel = 0.0;
  double minRel = 0.0;

  for (int k = startIndex + 1; k <= endIndex; k++) {
    // double diff = data[k] - data[k - 1];
    //
    // // 处理跨越 ±180 度的情况 (解缠)
    // // 例如：从 179 变到 -179，diff 为 -358，实际应为 +2
    // if (diff > 180) diff -= 360;
    // if (diff < -180) diff += 360;
    //
    // currentRelativeAngle += diff;

    if (data[k] > maxRel) maxRel = data[k];
    if (data[k] < minRel) minRel = data[k];
  }

  // 返回窗口内的最大波动幅度 (Range)
  return maxRel - minRel;
}
/// 中值滤波器：用于平滑坡度序列，剔除孤立异常值
List<double> medianFilter(List<double> data, int windowSize) {
  if (data.isEmpty) return [];
  if (data.length < windowSize) return List.from(data);

  List<double> result = List.filled(data.length, 0.0);
  int offset = windowSize ~/ 2;

  for (int i = 0; i < data.length; i++) {
    int start = (i - offset).clamp(0, data.length - 1);
    int end = (i + offset).clamp(0, data.length - 1);
    List<double> window = data.sublist(start, end + 1);
    window.sort();
    result[i] = window[window.length ~/ 2];
  }
  return result;
}

/// 计算一段信号的过零频率 (用于识别 1-2Hz 的步频)
double calculateFrequency(List<double> data) {
  if (data.length < 10) return 0.0;
  double mean = data.reduce((a, b) => a + b) / data.length;
  int crossings = 0;
  for (int j = 1; j < data.length; j++) {
    if ((data[j] - mean).sign != (data[j - 1] - mean).sign && (data[j] - data[j-1]).abs() > 0.1) {
      crossings++;
    }
  }
  // 频率 f = (过零数/2) / 时间(秒)
  return (crossings / 2.0) / (data.length / SAMPLING_RATE);
}

/// 计算动态 Roll 基准：取滑行开始后、转向发起前的平均 Roll
double calculateDynamicRollBase(List<double> rollData, List<double> yawData) {
  if (rollData.isEmpty || yawData.isEmpty) return 0.0;

  double initialYaw = yawData[0];
  // 设定搜索窗口：最多查看滑行开始后的 3 秒 (300个点)
  int windowLimit = rollData.length > 300 ? 300 : rollData.length;
  int straightEndIdx = 0;

  // 寻找 Yaw 角偏移超过 10 度的位置，判定为第一次转向开始
  for (int i = 0; i < windowLimit; i++) {
    if ((yawData[i] - initialYaw).abs() > 10.0) {
      break;
    }
    straightEndIdx = i;
  }

  // 稳定性保障：
  // 如果 straightEndIdx 太小（立刻就开始转弯），则强制取前 0.5 秒 (50个点)
  // 如果一直没转弯，则取满 3 秒
  int finalEndIdx = straightEndIdx < 50 ? (rollData.length > 50 ? 50 : rollData.length - 1) : straightEndIdx;

  double sum = 0;
  for (int i = 0; i <= finalEndIdx; i++) {
    sum += rollData[i];
  }

  double dynamicBase = sum / (finalEndIdx + 1);
  print("🎯 [动态基准] 识别到直滑段长度: $finalEndIdx, 开始roll角度:${rollData[0]}, 选取 Roll 基准: ${dynamicBase.toStringAsFixed(2)}°");
  return dynamicBase;
}

// ==========================================
// 辅助函数：一阶低通滤波器
// ==========================================
// data: 输入的原始数据列表
// alpha: 平滑系数 (0 < alpha <= 1)。
//        alpha 越小，滤波越强（更平滑，延迟更高）；alpha = 1 不滤波。
//        针对 100Hz 采样率，若想保留 15Hz 以上特征但滤除高频噪声，建议 alpha 取值 0.3 ~ 0.6 之间。
List<double> emaLowPass(List<double> data, double alpha) {
  if (data.isEmpty) return [];

  List<double> filtered = List<double>.filled(data.length, 0.0);
  filtered[0] = data[0]; // 初始值直接赋值

  for (int i = 1; i < data.length; i++) {
    // 公式: Y[n] = Y[n-1] + alpha * (X[n] - Y[n-1])
    filtered[i] = filtered[i - 1] + alpha * (data[i] - filtered[i - 1]);
  }
  return filtered;
}
/// 低通滤波器 (Butterworth 4th Order)
List<double> lowPassFilter(List<double> data, double cutoff) {
  int n = data.length;
  if (n < 10) return data;

  double dt = 1.0 / SAMPLING_RATE;
  double rc = 1.0 / (2 * pi * cutoff);
  double alpha = dt / (rc + dt);

  List<double> filtered = List.filled(n, 0.0);
  filtered[0] = data[0];

  for (int i = 1; i < n; i++) {
    filtered[i] = filtered[i - 1] + (alpha * (data[i] - filtered[i - 1]));
  }
  for (int i = n - 2; i >= 0; i--) {
    filtered[i] = filtered[i + 1] + (alpha * (filtered[i] - filtered[i + 1]));
  }
  return filtered;
}
// 辅助函数：从极值列表中寻找与targetIdx最接近的极值的索引
int findNearestIdx(List<int> extremes, int targetIdx) {//, int startFrom
  int nearestListIndex=0; // 用于记录在 extremes 列表中的索引
  int minDiff = 1000000; // 初始设为一个很大的值

  for (int i = 0; i < extremes.length; i++) {
    int extremeValue = extremes[i]; // 当前极值（数据点索引）
    //if (extremeValue < startFrom) continue;
    int diff = extremeValue - targetIdx;
    int absDiff = diff.abs();

    if ((diff > 0 && absDiff < 50) ||(diff < 0 && absDiff < minDiff)) {
      minDiff = absDiff;
      nearestListIndex = i; // 记录列表索引
    }

    // 优化：由于 extremes 是升序排列的
    // 如果当前极值已经超过了 targetIdx，则下一个极值的绝对误差一定会变大
    // 所以在处理完当前这个“超过 targetIdx”的点后，就可以提前结束循环
    if (diff > 0) break;
  }

  return nearestListIndex;
}
/// 寻找极值点
List<int> findExtremaIndices(List<double> data, int distance, double prominence, bool findPeaks) {
  List<int> candidates = [];
  int n = data.length;

  for (int i = 1; i < n - 1; i++) {
    bool isLocal = findPeaks
        ? (data[i] > data[i - 1] && data[i] >= data[i + 1])
        : (data[i] < data[i - 1] && data[i] <= data[i + 1]);
    if (isLocal) candidates.add(i);
  }

  List<int> keep = [];
  for (int idx in candidates) {
    double lMin = data[idx];
    for (int l = idx - 1; l >= 0; l--) {
      lMin = findPeaks ? min(lMin, data[l]) : max(lMin, data[l]);
      if (findPeaks ? data[l] > data[idx] : data[l] < data[idx]) break;
    }
    double rMin = data[idx];
    for (int r = idx + 1; r < n; r++) {
      rMin = findPeaks ? min(rMin, data[r]) : max(rMin, data[r]);
      if (findPeaks ? data[r] > data[idx] : data[r] < data[idx]) break;
    }

    double currentProm = findPeaks ? (data[idx] - max(lMin, rMin)) : (min(lMin, rMin) - data[idx]);
    if (currentProm >= prominence) keep.add(idx);
  }

  if (keep.isEmpty) return [];
  List<int> finalKeep = [];
  keep.sort((a, b) => data[b].abs().compareTo(data[a].abs()));

  for (int idx in keep) {
    bool tooClose = finalKeep.any((k) => (k - idx).abs() < distance);
    if (!tooClose) finalKeep.add(idx);
  }
  finalKeep.sort();
  return finalKeep;
}

int findArgMaxInRange(List<double> data, int start, int end) {
  int maxIdx = start;
  double maxVal = data[start];
  for (int i = start + 1; i < end; i++) {
    if (data[i] > maxVal) {
      maxVal = data[i];
      maxIdx = i;
    }
  }
  return maxIdx;
}
int findArgMinInRange(List<double> data, int start, int end) {
  int minIdx = start;
  double minVal = data[start];
  for (int i = start + 1; i < end; i++) {
    if (data[i] < minVal) {
      minVal = data[i];
      minIdx = i;
    }
  }
  return minIdx;
}
double findMaxInRange(List<double> data, int start, int end) {
  double m = data[start];
  for (int i = start + 1; i < end; i++) if (data[i] > m) m = data[i];
  return m;
}
double findMinInRange(List<double> data, int start, int end) {
  double m = data[start];
  for (int i = start + 1; i < end; i++) if (data[i] < m) m = data[i];
  return m;
}

/// 计算平均值
double calcAvg(Iterable<double> values) {
  if (values.isEmpty) return 0.0; //
  return values.reduce((a, b) => a + b) / values.length; //
}

List<double> convertToWorldFrame(double ax, double ay, double az, double roll, double pitch) {
  double r = roll * pi / 180.0;
  double p = pitch * pi / 180.0;

  double cr = cos(r);
  double sr = sin(r);
  double cp = cos(p);
  double sp = sin(p);

  // 1. 旋转 Pitch 轴：获取纵向加速度分量
  double ax_p = ax * cp + az * sp;

  // 2. 旋转 Roll 轴：获取真正的水平侧向加速度 (向心力核心)
  // 注意：ay 测得的是板面侧向力，我们需要将其投影回地平面
  double ay_world = ay * cr - az * sr;

  // 3. 纵向水平分量
  double ax_world = ax_p;

  return [ax_world, ay_world];
}