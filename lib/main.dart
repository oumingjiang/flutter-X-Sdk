import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:flutter_module/streamer_doubleboard.dart' as doubleboard;
import 'package:flutter_module/streamer_leaffall.dart';
import 'package:flutter_module/streamer_pizza.dart';
import 'package:flutter_module/streamer_sideslip.dart';
import 'package:flutter_module/streamer_skating.dart';
import 'package:flutter_module/streamer_skatingjturn.dart';

import 'streamer.dart'; // 导入SnowboardStreamer

void main() => runApp(const MyApp());

class MyApp extends StatefulWidget {
  const MyApp({super.key});

  @override
  State<MyApp> createState() => _MyAppState();
}

class _MyAppState extends State<MyApp> {
  static const MethodChannel _channel = MethodChannel('ski_sdk');
  SnowboardStreamer? _streamer;
  SnowboardStreamerSkating? _skating; //单脚滑行练习
  SnowboardStreamerSkatingJturn? _jturn; //单脚J型转弯
  SnowboardStreamerSideSlip? _sideslip; //后刃推坡练习
  SnowboardStreamerLeafFall? _leaffall; //推坡斜滑降练习，前刃落叶飘
  doubleboard.SnowboardStreamerDoubleBoard? _doubleBoard;//双脚滑行
  SnowboardStreamerPizza? _pizza;//双板初学者训练

  @override
  void initState() {
    super.initState();
    _setupMethodChannel();
  }

  void _setupMethodChannel() {
    _channel.setMethodCallHandler((MethodCall call) async {
      switch (call.method) {
        case 'initializeStreamer':
          double leftBindingAngle = call.arguments['leftBindingAngle'];
          double rightBindingAngle = call.arguments['rightBindingAngle'];
          bool isLeftLead = call.arguments['isLeftLead'];

          _streamer = SnowboardStreamer(
            leftBindingAngle: leftBindingAngle,
            rightBindingAngle: rightBindingAngle,
            isLeftLead: isLeftLead,
          );

          return {
            'success': true,
            'message': 'Streamer initialized successfully',
          };

        case 'processHexLine': //含基础S弯入门技术
          if (_streamer == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'Streamer not initialized. Call initializeStreamer first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _streamer!.processHexLine(
            hex,
            timestamp,
          );

          return result;

        case 'getStatus':
          if (_streamer == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'Streamer not initialized. Call initializeStreamer first.',
            );
          }

          String side = call.arguments['side'];
          SkiStatus status = _streamer!.getStatusOf(side);

          return {
            'status': status.toString().split('.').last,
            'verticalSpeed': _streamer!.getVerticalSpeedOf(side),
            'altitude': _streamer!.getAltitudeOf(side),
          };

        case 'getCurrentSides':
          if (_streamer == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'Streamer not initialized. Call initializeStreamer first.',
            );
          }

          Iterable<String> sides = _streamer!.getCurrentSides();
          return sides.toList();

        /*****************************start 单脚滑行练习 start**************************/
        case 'initStreamerSkating':
          double leftBindingAngle = call.arguments['leftBindingAngle'];
          double rightBindingAngle = call.arguments['rightBindingAngle'];
          bool isLeftLead = call.arguments['isLeftLead'];

          _skating = SnowboardStreamerSkating(
            leftBindingAngle: leftBindingAngle,
            rightBindingAngle: rightBindingAngle,
            isLeftLead: isLeftLead,
          );

          return {
            'success': true,
            'message': 'StreamerSkating initialized successfully',
          };
        case 'processHexLine_Skating':
          if (_skating == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'StreamerSkating not initialized. Call initStreamerSkating first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _skating!.processHexLine(
            hex,
            timestamp,
          );

          return result;
        /*****************************end 单脚滑行练习 end**************************/

        /*****************************start 单脚J型转弯 start**************************/
        case 'initStreamerSkating_J_turn':
          double leftBindingAngle = call.arguments['leftBindingAngle'];
          double rightBindingAngle = call.arguments['rightBindingAngle'];
          bool isLeftLead = call.arguments['isLeftLead'];

          _jturn = SnowboardStreamerSkatingJturn(
            leftBindingAngle: leftBindingAngle,
            rightBindingAngle: rightBindingAngle,
            isLeftLead: isLeftLead,
          );

          return {
            'success': true,
            'message': 'StreamerSkatingJturn initialized successfully',
          };
        case 'processHexLine_Skating_J_turn':
          if (_jturn == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'processHexLine_Skating_J_turn not initialized. Call initStreamerSkatingJturn first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _jturn!.processHexLine(
            hex,
            timestamp,
          );

          return result;
        /*****************************end 单脚J型转弯 end**************************/

        /*****************************start 前、后刃推坡练习 含关卡通过标准 start**************************/
        case 'initStreamerSideSlip':
          double leftBindingAngle = call.arguments['leftBindingAngle'];
          double rightBindingAngle = call.arguments['rightBindingAngle'];
          bool isLeftLead = call.arguments['isLeftLead'];
          // true 前刃 false 后刃
          bool isToeSide = call.arguments['isToeSide'];

          _sideslip = SnowboardStreamerSideSlip(
            leftBindingAngle: leftBindingAngle,
            rightBindingAngle: rightBindingAngle,
            isLeftLead: isLeftLead,
            isToeSide: isToeSide,
          );

          return {
            'success': true,
            'message': 'StreamerSideSlip initialized successfully',
          };
        case 'processHexLine_SideSlip':
          if (_sideslip == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'StreamerSideSlip not initialized. Call initStreamerSideSlip first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _sideslip!.processHexLine(
            hex,
            timestamp,
          );

          return result;
        /*****************************end 前、后刃推坡练习 end**************************/

        /*****************************start 推坡斜滑降练习，前、后刃落叶飘 含关卡通过标准 start**************************/
        case 'initStreamerLeafFall':
          double leftBindingAngle = call.arguments['leftBindingAngle'];
          double rightBindingAngle = call.arguments['rightBindingAngle'];
          bool isLeftLead = call.arguments['isLeftLead'];
          // true 前刃 false 后刃
          bool isToeSide = call.arguments['isToeSide'];

          _leaffall = SnowboardStreamerLeafFall(
            leftBindingAngle: leftBindingAngle,
            rightBindingAngle: rightBindingAngle,
            isLeftLead: isLeftLead,
            isToeSide: isToeSide,
          );

          return {
            'success': true,
            'message': 'StreamerLeafFall initialized successfully',
          };
        case 'processHexLine_LeafFall':
          if (_leaffall == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'StreamerLeafFall not initialized. Call initStreamerLeafFall first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _leaffall!.processHexLine(
            hex,
            timestamp,
          );

          return result;
        /*****************************end 推坡斜滑降练习，前、后刃落叶飘 end**************************/

        /*****************************start 双板 start**************************/
        case 'initStreamerDoubleBoard':
          _doubleBoard = doubleboard.SnowboardStreamerDoubleBoard();
          return {
            'success': true,
            'message': 'DoubleBoard initialized successfully',
          };

        case 'processHexLine_DoubleBoard':
          if (_doubleBoard == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
                  'DoubleBoard not initialized. Call initStreamerDoubleBoard first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _doubleBoard!.processHexLine(
            hex,
            timestamp,
          );

          return result;

          /*****************************end 双板 end**************************/

      /*****************************start 双板初学者训练 start**************************/
        case 'initStreamerPizza':
          bool isHalfSnowplow = call.arguments['isHalfSnowplow']; // true 半犁式转弯 false 犁式转弯
          _pizza = SnowboardStreamerPizza(isHalfSnowplow: isHalfSnowplow);
          return {
            'success': true,
            'message': 'Pizza initialized successfully',
          };

        case 'processHexLine_Pizza':
          if (_pizza == null) {
            throw PlatformException(
              code: 'NOT_INITIALIZED',
              message:
              'Pizza not initialized. Call initStreamerPizza first.',
            );
          }

          String hex = call.arguments['hex'];
          String timestamp = call.arguments['timestamp'];

          Map<String, dynamic>? result = await _pizza!.processHexLine(
            hex,
            timestamp,
          );

          return result;

      /*****************************end 双板初学者训练 end**************************/
        default:
          throw PlatformException(
            code: 'Unknown method',
            message: 'Method ${call.method} is not implemented',
          );
      }
    });
  }

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      home: Scaffold(
        appBar: AppBar(title: Text('Snowboard SDK')),
        body: Center(
          child: Column(
            mainAxisAlignment: MainAxisAlignment.center,
            children: [
              Text('Snowboard SDK is running'),
              ElevatedButton(
                onPressed: _testMethodCall,
                child: Text('Test SDK Communication'),
              ),
            ],
          ),
        ),
      ),
    );
  }

  void _testMethodCall() async {
    try {
      // 示例调用
      final result = await _channel.invokeMethod('getCurrentSides');
      print('Current sides: $result');
    } catch (e) {
      print('Error calling method: $e');
    }
  }
}
