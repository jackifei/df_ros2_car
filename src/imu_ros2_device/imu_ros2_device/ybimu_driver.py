#!/usr/bin/env python
# encoding: utf-8

# public lib
import sys
import math
import random
import threading

from YbImuLib import YbImuSerial

# ros lib
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import Float32MultiArray


class ybimu_driver(Node):
    def __init__(self, name):
        super().__init__(name)
        self.robot = None


        # ---- 低通滤波器状态 ----
        self._gyro_alpha = 0.05  # 陀螺仪滤波系数，越小越平滑（0~1）越平滑延迟越大
        self._yaw_alpha = 0.05   # 航向滤波系数
        self._gx_f = 0.0
        self._gy_f = 0.0
        self._gz_f = 0.0
        self._yaw_f = None

    @staticmethod
    def _normalize_angle(a):
        """把角度归一到 [-pi, pi]，处理 ±pi 回绕。"""
        a = math.fmod(a + math.pi, 2.0 * math.pi)
        if a < 0:
            a += 2.0 * math.pi
        return a - math.pi

    @staticmethod
    def _yaw_from_quaternion(w, x, y, z):
        """四元数 -> yaw。"""
        return math.atan2(2.0 * (w * z + x * y),
                          1.0 - 2.0 * (y * y + z * z))


    def init_topic(self):
        port_list = ["/dev/ttyIMU"]
        for port in port_list:
            try:
                self.robot = YbImuSerial(port)
                self.robot.set_algo_type(algo=9)
                self.get_logger().info("Open Ybimu Port OK:%s" % port)
                break
            except:
                pass
        if self.robot is None:
            self.get_logger().error(f"---------Fail To Open Ybimu Serial-  {port}---------")
            return
        self.robot.create_receive_threading()

        # create publisher
        self.imuPublisher = self.create_publisher(Imu, "imu/data_raw", 100)
        self.magPublisher = self.create_publisher(MagneticField, "imu/mag", 100)
        self.baroPublisher = self.create_publisher(Float32MultiArray, "baro", 100)
        self.eulerPublisher = self.create_publisher(Float32MultiArray, "euler", 100)

        # create timer
        self.timer = self.create_timer(0.02, self.pub_data)


    # pub data
    def pub_data(self):
        if self.robot is None:
            return
        time_stamp = Clock().now()
        imu = Imu()
        mag = MagneticField()
        baro = Float32MultiArray()
        euler = Float32MultiArray()

        [ax, ay, az] = self.robot.get_accelerometer_data()
        # self.get_logger().info("ax = {}, ay = {}, az = {} ".format(ax,ay,az))
        [gx, gy, gz] = self.robot.get_gyroscope_data()
        # self.get_logger().info("gx = {}, gy = {}, gz = {} ".format(gx,gy,gz))
        [mx, my, mz] = self.robot.get_magnetometer_data()
        # self.get_logger().info("mx = {}, my = {}, mz = {} ".format(mx,my,mz))
        [q0, q1, q2, q3] = self.robot.get_imu_quaternion_data()
        [height, temperature, pressure, pressure_contrast] = self.robot.get_baro_data()
        [roll, pitch, yaw] = self.robot.get_imu_attitude_data(True)

        # 发布陀螺仪的数据
        # Publish gyroscope data
        imu.header.stamp = time_stamp.to_msg()
        imu.header.frame_id = "imu_link"
        imu.linear_acceleration.x = ax * 1.0
        imu.linear_acceleration.y = ay * 1.0
        imu.linear_acceleration.z = az * 1.0
        # imu.angular_velocity.x = gx * 1.0
        # imu.angular_velocity.y = gy * 1.0
        # imu.angular_velocity.z = gz * 1.0
        # imu.orientation.w = q0
        # imu.orientation.x = q1
        # imu.orientation.y = q2
        # imu.orientation.z = q3
        # ---------- 陀螺仪一阶低通滤波 ----------
        self._gx_f = self._gyro_alpha * gx + (1.0 - self._gyro_alpha) * self._gx_f
        self._gy_f = self._gyro_alpha * gy + (1.0 - self._gyro_alpha) * self._gy_f
        self._gz_f = self._gyro_alpha * gz + (1.0 - self._gyro_alpha) * self._gz_f

        imu.angular_velocity.x = self._gx_f
        imu.angular_velocity.y = self._gy_f
        imu.angular_velocity.z = self._gz_f
        # ---------- 航向 yaw 低通滤波（带角度回绕） ----------
        yaw_raw = self._yaw_from_quaternion(q0, q1, q2, q3)
        if self._yaw_f is None:
            self._yaw_f = yaw_raw
        else:
            diff = self._normalize_angle(yaw_raw - self._yaw_f)
            self._yaw_f = self._normalize_angle(self._yaw_f + self._yaw_alpha * diff)

        yaw_filtered = self._yaw_f

        # 用滤波后的 yaw 重建四元数（2D 车只关心 yaw，roll/pitch 置 0）
        imu.orientation.w = math.cos(yaw_filtered / 2.0)
        imu.orientation.x = 0.0
        imu.orientation.y = 0.0
        imu.orientation.z = math.sin(yaw_filtered / 2.0)


        mag.header.stamp = time_stamp.to_msg()
        mag.header.frame_id = "imu_link"
        mag.magnetic_field.x = mx * 1.0
        mag.magnetic_field.y = -my * 1.0
        mag.magnetic_field.z = mz * 1.0

        baro.data = [height, temperature, pressure, pressure_contrast]
        euler.data = [roll, pitch, yaw]
        imu.orientation_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01,
        ]
        imu.angular_velocity_covariance = [
            0.005, 0.0, 0.0,
            0.0, 0.005, 0.0,
            0.0, 0.0, 0.005,
        ]
        imu.linear_acceleration_covariance = [
            0.05, 0.0, 0.0,
            0.0, 0.05, 0.0,
            0.0, 0.0, 0.05,
        ]
        self.imuPublisher.publish(imu)
        self.magPublisher.publish(mag)
        self.baroPublisher.publish(baro)
        self.eulerPublisher.publish(euler)

    def ready(self):
        if self.robot is None:
            return False
        else:
            return True

    def destroy_node(self):
        self.get_logger().info('停止节点...')

        # 1) 停止定时器，避免销毁后还往已关闭的串口取数据
        if getattr(self, 'timer', None) is not None:
            try:
                self.timer.cancel()
            except Exception:
                pass

        # 2) 直接关闭底层串口。
        #    YbImuLib 未暴露 close()，只能操作 self.robot._dev。
        #    关闭后，_data_handle 线程里的 inWaiting()/read_all()
        #    会抛 SerialException，daemon 线程随之终止。
        if self.robot is not None:
            try:
                # self.robot._dev()
                dev = getattr(self.robot, '_dev', None)
                if dev is not None and getattr(dev, 'is_open', False):
                    dev.close()
                    self.get_logger().info('YbImu serial closed')
            except Exception as e:
                self.get_logger().warn(f'close serial error: {e}')

            # 3) 释放引用，让 YbImuSerial.__del__ 有机会执行（其内部 close 幂等）
            self.robot = None

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ybimu_driver("ybimu_node")
    try:
        node.init_topic()
        if not node.ready():
            return
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
