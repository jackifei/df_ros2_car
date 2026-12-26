#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""前轮转向角标定数据采集脚本（分段版）。

按「命令转向角」分段：
  - 命令角变化超过 cmd_change_deg，结束上一段、开始新段；
  - 命令角稳定持续 settle_time 秒、且车在动，才把样本累积进当前段；
  - 车停（|v| < min_speed）时结束当前段；
  - 每一段取平均后输出一行。

输出 CSV 字段：
  cmd_angle_deg, actual_angle_deg, vyaw_rad_s, v_m_s, pulse, n_samples, duration_s

用法：
  1. 启动整车；
  2. ros2 run df_motor_ctr steering_calib_collect
  3. 打一个转向角后【保持不动几秒】（中间角也可以），再换下一个角度；
  4. Ctrl+C 结束。
"""

import csv
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, Float64MultiArray


class SteeringCalibCollector(Node):
    def __init__(self):
        super().__init__('steering_calib_collector')

        self.declare_parameter('wheelbase', 0.7)
        self.declare_parameter('sample_rate', 20.0)
        self.declare_parameter('min_speed', 0.05)
        self.declare_parameter('settle_time', 1.0)
        self.declare_parameter('cmd_change_deg', 1.0)
        self.declare_parameter('min_samples', 20)
        self.declare_parameter('output_dir', '~/df_motor_ctr_calib')

        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.sample_rate = float(self.get_parameter('sample_rate').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.settle_time = float(self.get_parameter('settle_time').value)
        self.cmd_change_deg = float(self.get_parameter('cmd_change_deg').value)
        self.min_samples = int(self.get_parameter('min_samples').value)
        output_dir = os.path.expanduser(
            self.get_parameter('output_dir').value)

        # 最新值
        self.cmd_angle_rad = None
        self.vyaw = None
        self.v = None
        self.pulse = None

        # 订阅
        self.create_subscription(
            Float64MultiArray, '/hardware/front_steering_cmd', self.cmd_cb, 10)
        self.create_subscription(Imu, '/imu/data_raw', self.imu_cb, 10)
        self.create_subscription(
            Odometry, '/ackermann_steering_controller/odometry',
            self.odom_cb, 10)
        self.create_subscription(
            Float64, '/hardware/steer_pulse', self.pulse_cb, 10)

        # 输出文件
        os.makedirs(output_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.csv_path = os.path.join(output_dir, f'steering_calib_{stamp}.csv')
        self.file = open(self.csv_path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            'cmd_angle_deg', 'actual_angle_deg', 'vyaw_rad_s',
            'v_m_s', 'pulse', 'n_samples', 'duration_s',
        ])
        self.get_logger().info(f'标定采集开始，输出到 {self.csv_path}')

        # 分段状态
        self.last_cmd_deg = None
        self.settle_start = None
        self.segment = {'cmd': [], 'vyaw': [], 'v': [], 'pulse': []}
        self.last_log = None

        self.timer = self.create_timer(1.0 / self.sample_rate, self.sample)

    def cmd_cb(self, msg: Float64MultiArray):
        if msg.data:
            self.cmd_angle_rad = (msg.data[0] + msg.data[1]) / 2.0

    def imu_cb(self, msg: Imu):
        self.vyaw = msg.angular_velocity.z

    def odom_cb(self, msg: Odometry):
        self.v = msg.twist.twist.linear.x

    def pulse_cb(self, msg: Float64):
        self.pulse = msg.data

    def _start_segment(self):
        self.segment = {'cmd': [], 'vyaw': [], 'v': [], 'pulse': []}

    def _finish_segment(self):
        n = len(self.segment['cmd'])
        if n >= self.min_samples:
            cmd = sum(self.segment['cmd']) / n
            vyaw = sum(self.segment['vyaw']) / n
            v = sum(self.segment['v']) / n
            pulse = sum(self.segment['pulse']) / n

            ratio = vyaw * self.wheelbase / v
            ratio = max(-10.0, min(10.0, ratio))
            actual = math.degrees(math.atan(ratio))

            duration = n / self.sample_rate
            self.writer.writerow([
                round(cmd, 2), round(actual, 2), round(vyaw, 4),
                round(v, 3), round(pulse, 1), n, round(duration, 2),
            ])
            self.file.flush()
            self.get_logger().info(
                f'记录一段: cmd={cmd:+.2f}° actual={actual:+.2f}° '
                f'vyaw={vyaw:+.4f} v={v:.3f} pulse={round(pulse)} n={n}')
        self._start_segment()

    def sample(self):
        """定时采样，按命令角分段累积。"""
        if self.cmd_angle_rad is None or self.vyaw is None or self.v is None:
            return
        if self.pulse is None:
            self.get_logger().warn(
                '未收到 /hardware/steer_pulse，请确认 front_steering_test '
                '已重新编译并重启（该节点负责发布此话题）',
                throttle_duration_sec=5.0,
            )
            return

        now = self.get_clock().now()
        cmd_deg = math.degrees(self.cmd_angle_rad)

        # 命令角变化超过阈值：结束上一段，开始新段，重置 settle 计时
        if (self.last_cmd_deg is not None
                and abs(cmd_deg - self.last_cmd_deg) > self.cmd_change_deg):
            self._finish_segment()
            self.settle_start = now
        if self.last_cmd_deg is None or self.settle_start is None:
            self.settle_start = now
        self.last_cmd_deg = cmd_deg

        # 车停：结束当前段
        if abs(self.v) < self.min_speed:
            self._finish_segment()
            return

        # 命令角稳定满 settle_time 后才累积
        elapsed = (now - self.settle_start).nanoseconds / 1e9
        if elapsed >= self.settle_time:
            self.segment['cmd'].append(cmd_deg)
            self.segment['vyaw'].append(self.vyaw)
            self.segment['v'].append(self.v)
            self.segment['pulse'].append(self.pulse)

        # 每秒打印一次状态，便于观察是否在累积
        if self.last_log is None or (now - self.last_log).nanoseconds >= 1e9:
            self.last_log = now
            self.get_logger().info(
                f'状态: cmd={cmd_deg:+.1f}° v={self.v:.3f} '
                f'pulse={self.pulse:.0f} 已累积={len(self.segment["cmd"])}帧')

    def destroy_node(self):
        try:
            self._finish_segment()
            self.file.close()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SteeringCalibCollector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
