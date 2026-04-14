import 'dart:typed_data';

class SensorSample {
  final String source;
  final int packageIndex;
  final List<double> accG;
  final List<double> gyrDPS;
  final List<double> magGauss;
  final double temperature;
  final double press;

  SensorSample({
    required this.source, required this.packageIndex, required this.accG, required this.gyrDPS,
    required this.magGauss, required this.temperature, required this.press,
  });
}

// ==========================================
// 2. 数据解析器
// ==========================================
class SnowSensorParser {
  List<SensorSample> parsePacket(Uint8List data) {
    if (data.length != 484 || data[0] != 0xBE || data[1] != 0xBB) return [];

    int packageFoot = data[2];
    int packageIndex = data[3];
    String source = (packageFoot == 0x41) ? "LEFT" : (packageFoot == 0x42 ? "RIGHT" : "UNKNOWN");
    bool isLeft = (packageFoot == 0x41);

    List<SensorSample> samples = [];
    ByteData bd = ByteData.sublistView(data, 4);

    for (int i = 0; i < 16; i++) {
      int offset = i * 30;
      double ax = bd.getInt16(offset + 0, Endian.little) / 2048.0;
      double ay = bd.getInt16(offset + 2, Endian.little) / 2048.0;
      double az = bd.getInt16(offset + 4, Endian.little) / 2048.0;
      double gx = bd.getInt16(offset + 6, Endian.little) * 0.061;
      double gy = bd.getInt16(offset + 8, Endian.little) * 0.061;
      double gz = bd.getInt16(offset + 10, Endian.little) * 0.061;
      double mx = bd.getInt32(offset + 12, Endian.little) / 1000.0;
      double my = bd.getInt32(offset + 16, Endian.little) / 1000.0;
      double mz = bd.getInt32(offset + 20, Endian.little) / 1000.0;
      double temp = bd.getInt16(offset + 24, Endian.little) / 1000.0;
      double press = bd.getUint32(offset + 26, Endian.little) / 1000.0;

      samples.add(SensorSample(
        source: source,
        packageIndex:packageIndex,
        accG: isLeft ? [az, ax, ay] : [-az, -ax, ay],
        gyrDPS: isLeft ? [gz, gx, gy] : [-gz, -gx, gy],
        magGauss: isLeft ? [mz, mx, my] : [-mz, -mx, my],
        temperature: temp,
        press: press,
      ));
    }
    return samples;
  }
}

class SnowSensorParserDoubleBoard {
  List<SensorSample> parsePacket(Uint8List data) {
    if (data.length != 484 || data[0] != 0xBE || data[1] != 0xBB) return [];

    int packageFoot = data[2];
    int packageIndex = data[3];
    String source = (packageFoot == 0x41) ? "LEFT" : (packageFoot == 0x42 ? "RIGHT" : "UNKNOWN");

    List<SensorSample> samples = [];
    ByteData bd = ByteData.sublistView(data, 4);

    for (int i = 0; i < 16; i++) {
      int offset = i * 30;
      double ax = bd.getInt16(offset + 0, Endian.little) / 2048.0;
      double ay = bd.getInt16(offset + 2, Endian.little) / 2048.0;
      double az = bd.getInt16(offset + 4, Endian.little) / 2048.0;
      double gx = bd.getInt16(offset + 6, Endian.little) * 0.061;
      double gy = bd.getInt16(offset + 8, Endian.little) * 0.061;
      double gz = bd.getInt16(offset + 10, Endian.little) * 0.061;
      double mx = bd.getInt32(offset + 12, Endian.little) / 1000.0;
      double my = bd.getInt32(offset + 16, Endian.little) / 1000.0;
      double mz = bd.getInt32(offset + 20, Endian.little) / 1000.0;
      double temp = bd.getInt16(offset + 24, Endian.little) / 1000.0;
      double press = bd.getUint32(offset + 26, Endian.little) / 1000.0;

      samples.add(SensorSample(
        source: source,
        packageIndex:packageIndex,
        accG:[-az, -ax, ay],
        gyrDPS:[-gz, -gx, gy],
        magGauss:[-mz, -mx, my],
        temperature: temp,
        press: press,
      ));
    }
    return samples;
  }
}