#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
df_joy_bridge 桥接/处理节点。

功能：
  1. 订阅 /joy_value（df_joy_sbus/msg/JoyValue，原始 SBUS 通道值）；
  2. 把前 10 个通道按各自配置线性映射到微秒（默认 1000~2000）；
  3. 把固定开关通道 ch06/ch07 按阈值转换为开关量 0/1；
  4. 发布 /joy_state（df_joy_bridge/msg/JoyState）。

每个通道的映射区间和开关阈值都通过 config/bridge_config.yaml 配置，
开关通道固定为 6/7（ch06/ch07 的映射值仍然照常发布）。
本文件中所有「修改点」注释都是预留的修改位置，按需调整。
"""

import rclpy
from rclpy.node import Node
from df_joy_sbus.msg import JoyValue
from df_joy_bridge.msg import JoyState
from geometry_msgs.msg import Twist, TwistStamped
import math
# 通道号固定为前 10 个通道，与 JoyState.msg 中的 ch01~ch10 保持一致
CHANNEL_KEYS = [
    'ch01', 'ch02', 'ch03', 'ch04', 'ch05',
    'ch06', 'ch07', 'ch08', 'ch09', 'ch10',
]

# 开关通道固定为 6、7（从 1 开始的通道号）
SWITCH_CHANNELS_1 = 5
SWITCH_CHANNELS_2 = 6


class JoyBridgeNode(Node):
    """订阅原始手柄数据，映射后发布状态消息的节点。"""

    def __init__(self):
        super().__init__('joy_bridge')

        # ---- 声明参数（默认值会被 yaml 覆盖）----
        self.declare_parameter('input_topic', 'joy_value')
        self.declare_parameter('output_topic', 'joy_state')
        self.declare_parameter('switch_threshold', 1500.0)
        # 每个通道单独映射：channel_mapping.<通道号>.{raw_min,raw_max,out_min,out_max}
        for key in CHANNEL_KEYS:
            self.declare_parameter(f'channel_mapping.{key}.raw_min', 192)
            self.declare_parameter(f'channel_mapping.{key}.raw_max', 1792)
            self.declare_parameter(f'channel_mapping.{key}.out_min', 1000.0)
            self.declare_parameter(f'channel_mapping.{key}.out_max', 2000.0)

        # ---- 读取参数 ----
        input_topic = self.get_parameter('input_topic').value  # 订阅的手柄话题
        output_topic = self.get_parameter('output_topic').value # 发布的话题名称

        self._switch_threshold = float(
            self.get_parameter('switch_threshold').value)

        self._channel_maps = {}
        for key in CHANNEL_KEYS:
            self._channel_maps[key] = {
                'raw_min': float(
                    self.get_parameter(f'channel_mapping.{key}.raw_min').value),
                'raw_max': float(
                    self.get_parameter(f'channel_mapping.{key}.raw_max').value),
                'out_min': float(
                    self.get_parameter(f'channel_mapping.{key}.out_min').value),
                'out_max': float(
                    self.get_parameter(f'channel_mapping.{key}.out_max').value),
            }


        # 订阅遥控器的数据话题 100HZ
        self._subscription = self.create_subscription(JoyValue, input_topic, self._on_joy, 10)
        # 发布话题  100HZ，手柄回调驱动的频率
        self._pub_joy = self.create_publisher(JoyState, output_topic, 10)
        self._pub_cmd_vel_joy = self.create_publisher(Twist, '/cmd_vel_joy', 10)


        # ===== 订阅导航的话题 /joy =====
        self.cmd_vel_navsub = self.create_subscription(Twist, '/cmd_vel_nav', self.navsub_listener_callback, 10)

        # ===== 发布 /cmd_vel ===== 100HZ
        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/ackermann_steering_controller/reference', 10)

        # ===== 定时器 =====
        # self.publish_rate = 50  # 发布频率
        # self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_cmd_vel)

        self.last_joy_twist = Twist()  # 最近一次的手柄 属性更新
        self.last_nav_twist = Twist()  # 最近一次的导航 属性更新
        # self.cmd_vel_pub_ = Twist()
        # 时间戳
        self.last_joy_time = self.get_clock().now()
        self.last_nav_time = self.get_clock().now()

        self.manual_mode = False  # True=导航控制，False=手动控制
        self.cli_yaw_mode = False # 标定航向模式
        self._last_switch06 = False  # 记录上一帧开关状态
        self.time_out = 10.0

        self.get_logger().info('nav/joy 选择器已启动，初始模式：手动(手柄)')

        self.get_logger().info(
            f'手柄桥接话题程序准备: {input_topic} -> {output_topic}')
        self.get_logger().info(
            f'开关通道固定为 6/7，判定阈值 {self._switch_threshold} us')


    def navsub_listener_callback(self, msg: Twist):
        """接收 导航控制twist"""
        self.last_nav_twist = msg
        self.last_nav_time = self.get_clock().now()


    def publish_cmd_vel(self):
        """定时回调：根据当前模式及超时/介入情况，发布最终cmd_vel"""
        now = self.get_clock().now()
        dt_joy = (now - self.last_joy_time).nanoseconds / 1e9
        dt_nav = (now - self.last_nav_time).nanoseconds / 1e9

        # 1. 手柄有非零速度输入（人为介入）
        joy_nonzero = (abs(self.last_joy_twist.linear.x) > 0.01 or
                       abs(self.last_joy_twist.angular.z) > 0.01)
        if joy_nonzero and self.manual_mode:
            self.manual_mode = False
            self.get_logger().warn(f'人工介入，已切换到手动模式,请关闭手柄右上角自主导航按钮')

        # 2. 导航超时（10秒未收到新指令）
        if self.manual_mode and dt_nav > self.time_out:
            self.manual_mode = False
            self.get_logger().warn(f'导航超时(>{self.time_out}秒)，自动切回手柄控制')

        # --- 选择输出 ---
        if self.manual_mode:
            output = self.last_nav_twist
        else:
            output = self.last_joy_twist

        # 构造 TwistStamped 消息
        twist_stamped = TwistStamped()
        twist_stamped.header.stamp = now.to_msg()
        twist_stamped.header.frame_id = 'base_link'  # 可改为其他坐标系
        twist_stamped.twist = output
        # 安全保护：若无任何有效输入且超时，发布零速
        # if dt_joy > 5.0 and dt_nav > 5.0:
        #     output = Twist()
        # output = self.last_nav_twist
        self.cmd_vel_pub.publish(twist_stamped)



    # 修改点：映射规则（每个通道独立映射）
    def _map_channel(self, key, raw):
        """把指定通道的原始值按该通道自己的区间线性映射并限幅。"""
        m = self._channel_maps[key]
        span = m['raw_max'] - m['raw_min']
        if span == 0.0:
            return m['out_min']
        us = m['out_min'] + (raw - m['raw_min']) * \
            (m['out_max'] - m['out_min']) / span
        lo, hi = sorted((m['out_min'], m['out_max']))
        us = max(lo, min(hi, us))
        return us
    # 修改点：开关判定规则
    def _switch_state(self, us_value):
        """把微秒值转换为 0/1，默认 >= 阈值判为 1。"""
        return 1 if us_value >= self._switch_threshold else 0

    def _on_joy(self, msg):
        """收到原始数据后的处理回调。"""
        # 1. 取出前 10 个通道原始值
        # 修改点：若增减通道，需同步修改 JoyState.msg 和下方赋值
        raw_channels = [
            msg.ch01, msg.ch02, msg.ch03, msg.ch04, msg.ch05,
            msg.ch06, msg.ch07, msg.ch08, msg.ch09, msg.ch10,
        ]

        # 2. 每个通道按各自配置线性映射到微秒（ch06/ch07 也照常映射并发布）
        us_values = [
            self._map_channel(key, v)
            for key, v in zip(CHANNEL_KEYS, raw_channels)
        ]

        # 3. 组装输出消息
        out = JoyState()
        out.header = msg.header
        out.ch01 = us_values[0] # 转向
        out.ch02 = us_values[1]
        out.ch03 = us_values[2] # 前进后退
        out.ch04 = us_values[3]
        out.ch05 = us_values[4]
        out.ch06 = us_values[5] # 航向标定
        out.ch07 = us_values[6] # 启动导航 上升沿有效
        out.ch08 = us_values[7] # 复位转向电机故障
        out.ch09 = us_values[8]
        out.ch10 = us_values[9]

        # 4. 开关量：开关通道固定为 6/7，按 switch_threshold 转换
        out.switch06 = self._switch_state(us_values[5])
        out.switch07 = self._switch_state(us_values[6])

        if out.switch06 != self._last_switch06:
            if out.switch06:
                self.get_logger().warn('切换到 -> 航向标定')
                self.cli_yaw_mode = True
            else:
                self.get_logger().warn('关闭 -> 航向标定')
                self.cli_yaw_mode = False
            self._last_switch06 = out.switch06  # 更新记忆，避免重复打印

        if out.switch07 and self.manual_mode == False:
            self.last_nav_time = self.get_clock().now()
            self.manual_mode = True
            self.get_logger().warn(f'START按钮切换模式 -> 自动导航')
            self.get_logger().warn(f'导航超时 -> {self.time_out} 自动退出导航')

        # 需要添加开关状态，用来打开以后，固定前进速度，方便调试
        # if out.switch07:
        #     out.ch01 = us_values[0]
        self._pub_joy.publish(out)

        """将Joy消息转为Twist并发布"""
        # 检查轴数组长度是否足够
        twist = Twist()
        # 线速度 (前后)
        twist.linear.x = us_values[2]  # 前进后退
        twist.angular.z = us_values[0]  # 转向
        # if abs(twist.linear.x) < 0.15:
        #     twist.angular.z = 0.0
        self._pub_cmd_vel_joy.publish(twist)
        self.last_joy_twist = twist   #给阿克曼控制器的输入进行赋值
        self.publish_cmd_vel()


def main(args=None):
    """节点主入口。"""
    rclpy.init(args=args)
    node = JoyBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
