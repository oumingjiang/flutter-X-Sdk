import 'dart:math';

class MadgwickFilter {
  final double sampleFreq; // 采样频率 (Hz)
  final double beta;       // 算法增益 (Beta) - 决定了加速度计修正陀螺仪权重的程度
  final double aThreshold;
  final double bindingAngleDeg;
  // 四元数状态 (q0 = w, q1 = x, q2 = y, q3 = z)
  double q0 = 1.0;
  double q1 = 0.0;
  double q2 = 0.0;
  double q3 = 0.0;

  /// 构造函数
  /// [sampleFreq]: 传感器数据的采样率，例如 100.0
  /// [beta]: 增益系数，通常在 0.01 到 0.5 之间。
  /// 值越大，对加速度计信任度越高（修正越快但噪音越大）；
  /// 值越小，对陀螺仪信任度越高（越平滑但漂移修正慢）。

  MadgwickFilter({
    this.sampleFreq = 100.0,
    this.beta = 0.1,
    this.aThreshold = 0.5,
    this.bindingAngleDeg = 15.0,
  });
  /// 初始化四元数
  void initializeFromAccel(double ax, double ay, double az) {
    double norm = sqrt(ax * ax + ay * ay + az * az);
    if (norm == 0) return;

    double axN = ax / norm;
    double ayN = ay / norm;
    double azN = az / norm;

    double roll = atan2(ayN, azN);
    double pitch = asin(-axN);
    double yaw = 0.0; //初始 Yaw 设为 0

    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);

    q0 = cr * cp * cy + sr * sp * sy;
    q1 = sr * cp * cy - cr * sp * sy;
    q2 = cr * sp * cy + sr * cp * sy;
    q3 = cr * cp * sy - sr * sp * cy;

    // 归一化
    double n = sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 /= n; q1 /= n; q2 /= n; q3 /= n;
  }
  /// 更新 6-DOF IMU 数据 (无磁力计)
  /// [gx, gy, gz]: 陀螺仪角速度，单位必须是 **弧度/秒 (rad/s)**
  /// [ax, ay, az]: 加速度计读数，单位可以是 g 或 m/s² (会被归一化)
  void update6DOF(double gx, double gy, double gz, double ax, double ay, double az) {
    double recipNorm;
    double s0, s1, s2, s3;
    double qDot1, qDot2, qDot3, qDot4;
    double _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

    //动态调整beta
    double accNorm = sqrt(ax * ax + ay * ay + az * az);
    double currentBeta = this.beta;
    double error = (accNorm - 1.0).abs();
    if (error > 0.15) {
      // 偏差超過 0.15g，認為加速度計不可信
      // 線性衰減 Beta，或者直接設為 0
      // 這裡採用"陡峭衰減"策略：一旦超過閾值，迅速將 Beta 歸零
      // 這樣能最大程度保護轉彎時的立刃角度不被修正掉
      double suppressionFactor = max(0.0, 1.0 - (error - 0.15) * 10.0);
      currentBeta = this.beta * suppressionFactor;

      // 如果偏差非常大（>0.25g），直接強制為 0，純依賴陀螺儀積分
      if (error > 0.25) currentBeta = 0.0;
    }
    // 1. 转换角速度变化率 (Rate of change of quaternion from gyroscope)
    qDot1 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

    // 2. 如果加速度计数据无效，仅使用陀螺仪积分
    if (!((ax == 0.0) && (ay == 0.0) && (az == 0.0))) {

      // 3. 归一化加速度计数据
      recipNorm = 1.0 / sqrt(ax * ax + ay * ay + az * az);
      ax *= recipNorm;
      ay *= recipNorm;
      az *= recipNorm;

      // 辅助变量，减少重复计算
      _2q0 = 2.0 * q0;
      _2q1 = 2.0 * q1;
      _2q2 = 2.0 * q2;
      _2q3 = 2.0 * q3;
      _4q0 = 4.0 * q0;
      _4q1 = 4.0 * q1;
      _4q2 = 4.0 * q2;
      _8q1 = 8.0 * q1;
      _8q2 = 8.0 * q2;
      q0q0 = q0 * q0;
      q1q1 = q1 * q1;
      q2q2 = q2 * q2;
      q3q3 = q3 * q3;

      // 4. 梯度下降算法修正步长 (Gradient Decent)
      // 计算目标函数 (Objective Function) 和 雅可比矩阵 (Jacobian) 的乘积
      s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
      s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
      s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
      s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay;

      // 归一化梯度步长
      recipNorm = 1.0 / sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
      s0 *= recipNorm;
      s1 *= recipNorm;
      s2 *= recipNorm;
      s3 *= recipNorm;

      // 5. 应用反馈增益 Beta
      qDot1 -= currentBeta * s0;
      qDot2 -= currentBeta * s1;
      qDot3 -= currentBeta * s2;
      qDot4 -= currentBeta * s3;
    }

    // 6. 积分更新四元数
    double dt = 1.0 / sampleFreq;
    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    // 7. 归一化四元数 (防止漂移)
    recipNorm = 1.0 / sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;
  }

  /// 转换至雪板 RPY (包含固定器角度修正)
  Map<String, double> getBoardRPY() {
    double qw = q0, qx = q1, qy = q2, qz = q3;
    double theta = (-bindingAngleDeg) * pi / 180.0;

    // 旋转修正 (右乘绕Z轴四元数)
    double cq = cos(theta * 0.5);
    double sq = sin(theta * 0.5);

    double bw = qw * cq - qz * sq;
    double bx = qx * cq + qy * sq;
    double by = qy * cq - qx * sq;
    double bz = qz * cq + qw * sq;

    double roll = atan2(2 * (bw * bx + by * bz), 1 - 2 * (bx * bx + by * by));
    double sinp = 2 * (bw * by - bz * bx);
    double pitch = sinp.abs() >= 1 ? (pi / 2 * sinp.sign) : asin(sinp);
    double yaw = atan2(2 * (bw * bz + bx * by), 1 - 2 * (by * by + bz * bz));

    return {
      'roll': roll * 180 / pi,
      'pitch': pitch * 180 / pi,
      'yaw': yaw * 180 / pi,
    };
  }
  Map<String, double> getRPY() {

    double roll = atan2(2 * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
    double sinp = 2 * (q0 * q2 - q3 * q1);
    double pitch = sinp.abs() >= 1 ? (pi / 2 * sinp.sign) : asin(sinp);
    double yaw = atan2(2 * (q0 * q3 + q1 * q2), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);

    return {
      'roll': roll * 180 / pi,
      'pitch': pitch * 180 / pi,
      'yaw': yaw * 180 / pi,
    };
  }
}

