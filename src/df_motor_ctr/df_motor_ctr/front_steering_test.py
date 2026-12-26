#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
df_motor_ctr 前轮转向驱动节点

驱动对象：ZDT 闭环步进电机（Emm 固件），MODBUS RTU 协议。
寄存器地址已按《ZDT闭环步进电机MODBUS协议使用说明V1.0.1》确认。

主要功能：
1. MODBUS RTU 驱动前轮转向步进电机；
2. 上电使能 -> 无限位碰撞回零 -> 归中定位（补偿参数 center_pos）；
3. 订阅 /hardware/front_steering_cmd（弧度）并换算为目标脉冲位置；
4. IMU 航向保持 PID（移植自 wheel_dir_pwm.py）；
5. 航向修正标定：遥控按钮触发 -> 锁定当前航向 -> PID 保持 ->
   稳定后把当前修正量折算进 center_pos 并自动保存，掉电不丢。

前轮转向的机械零点位于左转向极限，因此回零完成后必须再按 center_pos
运动到"车轮回正"位置。center_pos 即本节点的归中补偿参数。·
"""

import math
import threading
import time
from pathlib import Path

import rclpy
from pymodbus.client import ModbusSerialClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState, Joy
from std_msgs.msg import Bool, Float64, Float64MultiArray
from df_joy_bridge.msg import JoyState

from bisect import bisect_left

# ---- ZDT(Emm) MODBUS 寄存器地址 ----
REG_ENABLE = 0xF3        # 电机使能（2 寄存器）
REG_POS_PARAMS = 0xF1    # 位置模式参数：方向/加速度、速度、运动模式/同步标志
REG_POS_TARGET = 0xFC    # 快速位置模式目标位置（有符号 int32 脉冲数，高字在前）
REG_HOME_TRIGGER = 0x9A  # 触发回零（回零模式 << 8 | 同步标志）
REG_HOME_STATUS = 0x3B   # 回零状态标志
REG_STATUS = 0x3A        # 电机状态标志
REG_POSITION = 0x36      # 实时位置（符号 + 16bit，65536 = 360°）
REG_STOP = 0xFE          # 立即停止
REG_CLEAR_ERROR = 0x0E   # 解除堵转/过热/过流保护

# 回零状态标志位 (0x3B)
HOME_ORG_SF = 0x04 # 正在回零
HOME_ORG_CF = 0x08  # 回零失败

# 电机状态标志位 (0x3A)
STATUS_ENS = 0x01   # 使能
STATUS_PRF = 0x02   # 位置到达
STATUS_CGI = 0x04   # 堵转
STATUS_CGP = 0x08   # 堵转保护



class FrontSteeringNode(Node):
    """前轮转向驱动 + 航向保持 + 归中补偿节点。"""

    def __init__(self):
        super().__init__('df_front_steering')

        # ==================== 串口参数 ====================
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('timeout', 0.5)
        self.declare_parameter('slave_id', 1)

        # ==================== 车辆参数 ====================
        self.declare_parameter('wheelbase', 0.75)      # 前后轴距
        self.declare_parameter('track_width', 0.75)    # 轮距
        self.declare_parameter('wheel_diameter_m', 0.255)
        self.declare_parameter('max_linear_velocity', 0.5)

        self.declare_parameter('max_steer_angle', 0.5236)
        self.declare_parameter('max_steer_angle_deg', 30.0)

        self.declare_parameter('min_speed', 0.15)  # 低于此线速度进入低速保护
        self.declare_parameter('steer_eps', 0.02)  # 转向意图死区
        self.declare_parameter('low_speed_hysteresis_ratio', 1.5)  # 退出低速保护的倍率

        self.declare_parameter('max_delta_step_deg', 10.0)  # 转向意图死区


        self.declare_parameter('steer_sign', 1.0)  #
        self.declare_parameter('min_pulse', 0)  #
        self.declare_parameter('max_pulse', 3000)  #

        # ==================== 转向角映射表 ====================
        self.declare_parameter('steer_table_motordeg', [400.0,   800.0, 1200.0, 1600.0, 2000.0, 2400.0, 2800.0])  # 电机角度
        self.declare_parameter('steer_table_wheeldeg', [-30.0, -20.0, -10.0, 0.0,      10.0, 20.0,     30.0])  # 车轮角度

        # ==================== 位置 / 归中补偿参数 ====================
        # center_pos: 车轮回正时对应的电机绝对位置（脉冲数）。零点=左转向极限。
        self.declare_parameter('center_pos', -8000)

        # 每度转向角对应的电机脉冲数。默认 16 细分：3200 脉冲/圈 => 3200/360。
        # 若转向机构有减速比，按实车标定后修改。
        self.declare_parameter('pulses_per_degree', 3200.0 / 360.0)
        self.declare_parameter('steering_angle_limit_deg', 30.0)
        self.declare_parameter('steering_sign', 1.0)  # 转向方向反了改成 -1.0
        self.declare_parameter('pos_speed_rpm', 100)    # 定位速度
        self.declare_parameter('pos_accel', 150)    # 定位加速度
        self.declare_parameter('home_mode', 2)  # 2 = 无限位碰撞回零··

        # ====================· 航向修正标定参数 ====================
        self.declare_parameter('calibration_button', 6)  # /joy 按钮索引··
        self.declare_parameter('calibration_settle_time', 2.0)
        self.declare_parameter(
            'calibration_file',
            '~/.df_motor_ctr/front_steering_center.yaml',
        )

        # ==================== IMU 与航向 PID 参数 ====================
        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('heading_control_enabled', True)# 航向保持总开关
        self.declare_parameter('straight_steering_threshold', 0.03)# 转向角在 [-0.1, 0.1]
        self.declare_parameter('heading_settle_time', 1.0)# 转弯后重新直行时，等待航向稳定再锁定参考航向的时间(s)
        self.declare_parameter('imu_timeout', 0.5)# 超过该时间没有收到 IMU 消息则判定 IMU 故障(s)
        self.declare_parameter('yaw_jump_max_deg', 8.0)# 单帧 yaw 跳变超过该角度则视为异常数据(°)
        self.declare_parameter('imu_invalid_frames_before_fault', 10)# 连续异常帧数达到该值后判定 IMU 故障
        self.declare_parameter('imu_recover_time', 1.0)# IMU 连续正常多长时间后才允许恢复 PID(s)
        self.declare_parameter('max_yaw_error_deg', 10.0)# 直行偏航误差超过该值时关闭 PID，使用原始转向(°)
        self.declare_parameter('heading_kp', 0.8)# PID 比例系数：1°偏航 -> 0.6°转向修正
        self.declare_parameter('heading_ki', 0.001)# PID 积分系数··，通常先设 0，有稳态误差再调
        self.declare_parameter('heading_kd', 0.0)# PID 微分系数，通常先设 0
        self.declare_parameter('heading_correction_sign', -1.0)# 修正方向；方向反了改成 +1.0
        self.declare_parameter('heading_correction_limit_deg', 8.0)# 单次航向修正最大角度(°)
        self.declare_parameter('heading_integral_limit_deg', 5.0)# 积分项限幅，防止积分饱和````
        self.declare_parameter('yaw_median_window', 9)
        self.declare_parameter('yaw_lowpass_alpha', 0.2)


        # ==================== 创建参数属性 ====================
        # ---- 读取串口参数 ----
        self._port = self.get_parameter('port').value
        self._baudrate = self.get_parameter('baudrate').value
        self._timeout = self.get_parameter('timeout').value
        self._slave_id = int(self.get_parameter('slave_id').value)

        # 车辆参数
        self.wheelbase = self.get_parameter('wheelbase').value       # 前后轴距
        self.track_width = self.get_parameter('track_width').value   # 轮距

        self.wheel_diameter_m = self.get_parameter('wheel_diameter_m').value
        self.max_linear_velocity = self.get_parameter('max_linear_velocity').value

        self.max_steer_angle = self.get_parameter('max_steer_angle').value
        self.max_steer_angle_deg = self.get_parameter('max_steer_angle_deg').value

        self.min_speed = self.get_parameter('min_speed').value
        self.low_speed_hysteresis_ratio = self.get_parameter('low_speed_hysteresis_ratio').value
        self.steer_eps = self.get_parameter('steer_eps').value

        self.max_delta_step_deg = self.get_parameter('max_delta_step_deg').value

        self.steer_sign = self.get_parameter('steer_sign').value
        self.min_pulse = self.get_parameter('min_pulse').value
        self.max_pulse = self.get_parameter('max_pulse').value

        # 读取转向角度映射表
        self.steer_table_motordeg = self.get_parameter('steer_table_motordeg').value
        self.steer_table_wheeldeg = self.get_parameter('steer_table_wheeldeg').value
        # self.steer_pulse_table = self.get_parameter('steer_pulse_table').value


        # ---- 读取位置参数 ----
        self.center_pos = int(self.get_parameter('center_pos').value)
        self._pulses_per_degree = float(self.get_parameter('pulses_per_degree').value)
        self._angle_limit_deg = float(self.get_parameter('steering_angle_limit_deg').value)
        self._steering_sign = float(self.get_parameter('steering_sign').value)
        self._pos_speed_rpm = int(self.get_parameter('pos_speed_rpm').value)
        self._pos_accel = int(self.get_parameter('pos_accel').value)
        self._home_mode = int(self.get_parameter('home_mode').value)

        # ---- 读取航向修正参数 ----
        self._calibration_button = int(self.get_parameter('calibration_button').value)
        self._calibration_settle_time = float(
            self.get_parameter('calibration_settle_time').value)
        self._calibration_file = self.get_parameter('calibration_file').value
        # 若之前标定过，则用保存的归中值覆盖默认值
        self.center_pos = self._load_center_pos(self.center_pos)

        # ---- 读取 IMU / PID 参数 ----
        self._imu_topic = self.get_parameter('imu_topic').value
        self._heading_control_enabled = bool(
            self.get_parameter('heading_control_enabled').value)
        self._straight_steering_threshold = float(
            self.get_parameter('straight_steering_threshold').value)
        self._heading_settle_time = float(
            self.get_parameter('heading_settle_time').value)
        self._imu_timeout = float(self.get_parameter('imu_timeout').value)
        self._yaw_jump_max_deg = float(
            self.get_parameter('yaw_jump_max_deg').value)
        self._imu_invalid_frames_before_fault = int(
            self.get_parameter('imu_invalid_frames_before_fault').value)
        self._imu_recover_time = float(self.get_parameter('imu_recover_time').value)
        self._max_yaw_error_deg = float(self.get_parameter('max_yaw_error_deg').value)
        self._heading_kp = float(self.get_parameter('heading_kp').value)
        self._heading_ki = float(self.get_parameter('heading_ki').value)
        self._heading_kd = float(self.get_parameter('heading_kd').value)
        self._heading_correction_sign = float(
            self.get_parameter('heading_correction_sign').value)
        self._heading_correction_limit_deg = float(
            self.get_parameter('heading_correction_limit_deg').value)
        self._heading_integral_limit_deg = float(
            self.get_parameter('heading_integral_limit_deg').value)
        self._yaw_median_window = int(self.get_parameter('yaw_median_window').value)
        self._yaw_lowpass_alpha = float(self.get_parameter('yaw_lowpass_alpha').value)

        # ---- 运行状态 ----
        # 标志
        self._low_speed = False
        self.current_delta = 0.0

        self.ser = None
        self.state = 'close'
        self.running = False
        # self.ready = False  # 回零 + 归中完成，允许响应转向指令
        self.home_state = 'idle'  # idle / homing /homedone / ready / failed
        self._saw_homing_active = False
        self._home_trigger_time = None
        self._home_retry_count = 0
        self._max_home_retry = 3

        self.real_pulse_ = 0.0

        # 转向命令状态
        self._cmd_angle_rad = 0.0
        self._last_heading_correction_deg = 0.0
        self._current_target_pulses = None
        self._last_sent_pulses = None

        # ---- 单线程串口访问的请求标志（只有通讯线程会读写串口） ----
        self._req_enable = None      # None=无请求, True=使能, False=断使能
        self._req_pos_params = False  # 请求设置定位参数
        self._req_home = False
        self._req_stop = False
        self._req_clear_error = False

        self._pos_last_ = 0.0    # 上次扫描周期的数据
        self._pos_change_trig = False      # 是否有新目标位置待写入

        # 实时前轮转向角（通讯线程读取并发布）
        self._real_steering_deg = 0.0
        self._real_steering_rad = 0.0
        self._real_pos_valid = False

        # ---- IMU / 航向 PID 状态 ----
        self._imu_received = False
        self._current_yaw = None
        self._heading_reference = None
        self._heading_control_active = False
        self._straight_start_time = None
        self._last_imu_time = None
        self._imu_fault = False
        self._imu_invalid_count = 0
        self._imu_recover_start_time = None
        self._last_control_time = None
        self._last_yaw_error = 0.0
        self._yaw_integral = 0.0
        self._yaw_median_queue = []
        self._yaw_lowpass_prev = None

        # ---- 航向修正标定状态 ----
        self.motor_pid_plus = 0.0   # PID 航向修正补偿量

        self._calibrating = False
        self._calib_start_time = None
        self._calib_button_prev = False
        self.is_straight = False

        # 按钮被按下状态
        self._button_preess_status = False
        self._reset_btn_prev = False

        # ---- 串口线程 ----
        self._stop_event = threading.Event()
        self._comm_thread = threading.Thread(target=self._loop_start, daemon=True)

        # # 订阅IMU话题
        self._imu_sub = self.create_subscription(
            Imu, self._imu_topic, self._imu_callback, 10)

        # =====================话题=============================================
        # ---- 订阅，订阅的阿克曼控制器发下的前轮转向角度话题 50HZ ---- 从此处降频
        self._steer_sub = self.create_subscription(
            Float64MultiArray,
            '/hardware/front_steering_cmd',
            self._dir_callback,
            10,
        )
        # ---- 接收的50HZ 发布关节状态到阿克曼控制器反馈节点 通过阿克曼控制器下发的转向角度话题转发 50HZ----
        self.steer_feedback_pub = self.create_publisher(
            JointState, '/hardware/steer_feedback', 10)

        # =====================手柄节点=============================================
        # 订阅手柄的桥接节点，100HZ频率，不再使用事件触发····
        self._calib_sub = self.create_subscription(
           JoyState, '/joy_state', self._joy_state_callback, 10)

        # 发布当前目标脉冲，供标定脚本采集
        # self.steer_pulse_pub = self.create_publisher(Float64, '/hardware/steer_pulse', 10)

        # # ---- 标定完成检测定时器（20Hz） ----
        # self._calib_timer = self.create_timer(0.02, self._calibration_tick)

        # ---- 打开串口并启动 ----
        self.get_logger().info(f'前轮转向节点初始化，归中补偿 center_pos={self.center_pos}')
        self.close_port()
        self.open_port()

    """线速度与角速度限幅"""
    def cmd_vel_to_delta(self, linear_x, angular_z):
        v, w = float(linear_x), float(angular_z)

        if not (math.isfinite(v) and math.isfinite(w)):
            return self.current_delta

        # 1) 低速保护（带滞回）
        if abs(v) < self.min_speed:
            self._low_speed = True
        elif abs(v) > self.min_speed * 1.5:
            self._low_speed = False

        if self._low_speed:
            delta = 0.0 if abs(w) < self.steer_eps else self.current_delta
            delta = max(-self.max_steer_angle,
                        min(self.max_steer_angle, delta))
            self.current_delta = delta
            return delta

        # 2) 按 v 动态缩放角速度（在 atan 之前）
        Rmin = self.wheelbase / math.tan(self.max_steer_angle)
        w_max = abs(v) / Rmin
        w_eff = max(-w_max, min(w_max, w))

        # 3) 计算等效转角（天然不超限）
        delta = math.atan(self.wheelbase * w_eff / v)

        # 4) 兜底限幅
        delta = max(-self.max_steer_angle,
                    min(self.max_steer_angle, delta))

        # 5) 变化率限制（步进电机友好）
        max_step = math.radians(10.0)  # 按控制周期调，10° 比较温和
        delta = max(self.current_delta - max_step,
                    min(self.current_delta + max_step, delta))

        self.current_delta = delta
        return delta

    # 串口打开 / 关闭··
    def open_port(self):
        """打开串口：使能 -> 配置位置模式 -> 触发回零 -> 启动线程。"""
        if self.state != 'close':
            self.get_logger().info('转向串口已打开')
            return False
        try:
            self.ser = ModbusSerialClient(
                port=self._port,
                baudrate=256000,
                parity='N',
                stopbits=1,
                bytesize=8,
            )
            self.ser.connect()
            time.sleep(0.1)
            self.state = 'open'
            self.get_logger().info(f'前轮转向串口 {self._port} 打开成功')

            # 所有串口写入都通过请求标志交给通讯线程，保证串口单线程访问

            self._comm_thread.start()
            self.get_logger().info('请求使能...')
            self._req_enable = True
            time.sleep(0.1)
            self.get_logger().info('启动位置参数...')
            self._req_pos_params = True
            time.sleep(0.1)
            self.get_logger().info('启动回零...')
            self._req_home = True
            return True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'前轮转向串口打开失败: {exc}')
            return False

    # ===================== 端口操作 =============================================
    def close_port(self):
        """关闭串口。"""
        if self.state == 'close':
            return
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:  # noqa: BLE001
            pass
        finally:
            self.ser = None
            self.state = 'close'
    def stop(self):
        """停止通讯线程。"""
        self.running = False
        self.state = 'close'
    """错误处理"""
    def _quick_stop(self):
        """立即停止（0xFE: 0x98 << 8 | 同步标志）。"""
        try:
            self.ser.write_register(
                address=REG_STOP, value=0x9800, device_id=self._slave_id)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'急停失败: {exc}')
    def _clear_error(self):
        """解除堵转/过热/过流保护（0x0E = 1）。"""
        try:
            self.ser.write_register(
                address=REG_CLEAR_ERROR, value=1, device_id=self._slave_id)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'清除保护失败: {exc}')

    # ==================== 底层modbus指令 =====================================
    def _read_real_position(self):
        """读取实时位置（0x36），返回带符号的角度（度）。失败返回 None。"""
        regs = self._read_regs(REG_POSITION, 3)
        if regs is None or len(regs) < 3:
            return None
        sign, high, low = regs[0], regs[1], regs[2]
        raw = ((high << 8) | low) & 0xFFFF
        angle = raw * 360.0 / 65536.0
        return -angle if sign else angle
    def _read_regs(self, address, count):
        """读取保持寄存器，失败返回 None。"""
        if self.ser is None:
            return None
        try:
            resp = self.ser.read_holding_registers(
                address=address, count=count, device_id=self._slave_id)
            if resp is None or resp.isError():
                return None
            return list(resp.registers)
        except Exception:  # noqa: BLE001
            return None
    # ==================== 初始化指令 =====================================
    def _enable_motor(self, flag):
        """使能/失能电机（0xF3: 0xAB 开头 + 状态 + 同步标志）。"""
        try:
            self.ser.write_registers(
                address=REG_ENABLE,
                values=[(0xAB << 8) | (1 if flag else 0), 0x0000],
                device_id=self._slave_id,
            )
            if flag:
                self.get_logger().info(f'使能电机')
            else:
                self.get_logger().info(f'断使能电机')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'写入使能失败: {exc}')
    def _set_pos_params(self):
        """设定位置模式的速度/加速度/运动模式/同步标志（0xF1）。"""
        # reg1 = 方向(0) + 加速度；reg2 = 速度；reg3 = 运动模式(1=绝对位置) + 同步(0)
        try:
            self.ser.write_registers(
                address=REG_POS_PARAMS,
                values=[self._pos_accel & 0xFF,
                        self._pos_speed_rpm & 0xFFFF,
                        (0x01 << 8) | 0x00],
                device_id=self._slave_id,
            )
            self.get_logger().info(f'设置速度/加速度/运动模式')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'设定位置模式参数失败: {exc}')
    def _trigger_home(self):
        """触发回零。mode 2 = 无限位碰撞回零。"""
        try:
            self.ser.write_register(
                address=REG_HOME_TRIGGER,
                value=(self._home_mode << 8) | 0x00,
                device_id=self._slave_id,
            )
            self.home_state = 'homing'
            self._saw_homing_active = False
            self._home_trigger_time = time.time()
            # self.ready = False
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'触发回零失败: {exc}')
            self.home_state = 'failed'

    # ==================== 定位指令 =====================================
    @staticmethod
    def _int32_to_words(value):
        """有符号 int32 转两个 MODBUS 寄存器，高字在前。"""
        value = int(value)
        if value < 0:
            value += 1 << 32
        value &= 0xFFFFFFFF
        return [(value >> 16) & 0xFFFF, value & 0xFFFF]
    """启动定位"""
    def _set_position(self, pulses):
        """写入目标绝对位置（0xFC，有符号 int32 脉冲数）。"""
        pulses = int(pulses)
        if pulses == self._last_sent_pulses:
            return
        try:
            self.ser.write_registers(
                address=REG_POS_TARGET,
                values=self._int32_to_words(pulses),
                device_id=self._slave_id,
            )
            self._last_sent_pulses = pulses
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'写入目标位置失败: {exc}')
    """回零状态控制"""
    def _handle_homing_state(self):
        """回零状态机。"""
        # 如果不是在寻零过程中，就return··
        # 回零状态读取
        home_status = self._read_regs(REG_HOME_STATUS, 1)
        if home_status is None:
            return
        org_state = home_status[0] & (HOME_ORG_SF | HOME_ORG_CF)
        # self.get_logger().error(f'{org_state}-{home_status}')
        # [0]-[3]代表回零完成
        if self.home_state == 'homing':
            if org_state == 0: # 回零完成
                self.get_logger().warn(f'回零成功')
                self.home_state = 'homedone'
                return
        # 回零失败的话，不允许自动重试回零，只可以通过人工手柄启动回零
        # org_state == 0x00：可能是"未开始"或"已完成"。
        # 需看到过"正在回零"，或距触发超过 0.5s，才判定完成。
        if self.home_state == 'homedone':
            time.sleep(0.2)
            self.get_logger().info('回零完成，执行归中定位')
            self._set_position(self.center_pos) # 直接设置位置即可进行定位，参数已经在初始化的时候进行了设置
            self.home_state = 'ready'
            # self.ready = True # 回零归中完成，允许后续定位指令
            self._last_sent_pulses = None # 最后一次的脉冲数
            self.get_logger().info(f'前轮转向就绪，归中位置={self.center_pos}')

    def _read_real_pulse(self):
        """读取实时脉冲数（带符号）。失败返回 None。"""
        regs = self._read_regs(0x32, 3)
        if regs is None or len(regs) < 3:
            return None
        sign, high, low = regs[0], regs[1], regs[2]
        raw = ((high << 8) | low) & 0xFFFF
        return -raw if sign else raw  # 带符号脉冲数
    
    """更新当前电机角度"""
    def _update_real_steering_angle(self):
        """读取实时位置（0x36）并换算为前轮转向角（度/弧度）。"""
        self._real_steering_deg = self._read_real_position()
        # if motor_deg is None:
        #     return
        # # 电机轴角度 -> 电机脉冲数（默认 16 细分：3200 脉冲/圈）
        # motor_pulses = motor_deg * 3200.0 / 360.0
        # steering_pulses = motor_pulses - self.center_pos
        # steering_deg = steering_pulses / self._pulses_per_degree
        # # 前轮转向角，前轮转向弧度
        # self._real_steering_deg = steering_deg
        # self._real_steering_rad = math.radians(self._real_steering_deg)
        # self._real_pos_valid = True

    # ==================== 循环线程 =====================================
    def _loop_start(self):
        self.running = True
        log_counter = 0
        while not self._stop_event.is_set():
            if self._stop_event.wait(timeout=0.02):
                break
            if self.ser is None:
                continue
            try:
                # 1. 处理一次性写请求和位置目标写入，代码直接写线程里了，方便调试
                if self._req_stop:
                    self._req_stop = False
                    self._quick_stop()
                    # 清除错误
                if self._req_clear_error:
                    self._req_clear_error = False
                    self._clear_error()
                    # 使能
                if self._req_enable is not None:
                    flag = self._req_enable
                    self._req_enable = None
                    self._enable_motor(flag)
                    # 设置位置
                if self._req_pos_params:
                    self._req_pos_params = False
                    self._set_pos_params()
                    # 触发回零
                if self._req_home:
                    self._req_home = False
                    self._trigger_home()

                    # 值改变写入新数据
                if self._pos_change_trig and self.home_state == 'ready' and self._current_target_pulses is not None:
                    target_plue = self._steering_sign * (self._current_target_pulses + self.motor_pid_plus)
                    self._set_position(target_plue)
                    # self._pos_last_ = self._current_target_pulses
                    self._pos_change_trig = False

                # 2. 回零状态机
                self._handle_homing_state()

                # 3. 发布实测前轮转向角反馈
                # self._publish_real_feedback()

                # 4.每个周期读取实时位置，更新前轮转向角
                # self._update_real_steering_angle()
                self.real_pulse_ = self._read_real_pulse()
                # 状态日志更新部分，后期运行可删除
                log_counter += 1
                if log_counter % 50 == 0:
                    status = self._read_regs(REG_STATUS, 1)
                    # self.get_logger().info(resp)
                    if status is not None:
                        status_val = status[0]
                        self.get_logger().info(
                            f'实时转向角={self._real_steering_deg:.2f}°, '
                            f'使能={bool(status_val & STATUS_ENS)}, '
                            f'到位={bool(status_val & STATUS_PRF)}, '
                            f'堵转={bool(status_val & STATUS_CGI)}')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().debug(f'通讯循环异常: {exc}')
        # 退出前断开使能（串口仍由本线程独占）
        if self.ser is not None:
            try:
                self._enable_motor(False)
            except Exception:  # noqa: BLE001
                pass
        self.close_port()
        self.get_logger().info('前轮转向通讯线程已停止')

    # 转向指令回调
    def _dir_callback(self, msg: Float64MultiArray):
        """50HZ 接收 /hardware/front_steering_cmd（rad），计算目标位置并下发。"""
        if not msg.data:
            return
        self.base_rad = (msg.data[0] + msg.data[1]) / 2.0

        # 航向保持 PID 修正（度）
        # heading_correction_deg = self._compute_heading_correction(base_rad)
        # 根据线速度和角速度以及车架计算前轮转向角
        # delta  = self.cmd_vel_to_delta_(linear_x=linear_x,angular_z=angular_z)
        pulse,deg = self.delta_to_pulse(self.base_rad)
        real_deg = self.pulse_to_wheel_angle(self.real_pulse_)
        # 角度转换成弧度
        base_rad = math.radians(real_deg)
        # self.get_logger().info(
        #     f'{real_deg:.1f}-Acker平均{self.base_rad:.1f}/{self.real_pulse_:.1f}/{self._current_yaw:.2f}')
        # PID补偿添加位置
        self._current_target_pulses = pulse

        # 发布目标脉冲（标定用）
        # pulse_msg = Float64()
        # pulse_msg.data = float(self._current_target_pulses)
        # self.steer_pulse_pub.publish(pulse_msg)

        # 值改变发送一次标志位
        if self._pos_last_ != self._current_target_pulses and self._pos_change_trig == False:
            self._pos_change_trig = True
            self._pos_last_ = self._current_target_pulses

        self._publish_feedback(base_rad)

    def pulse_to_wheel_angle(self, pulse: float) -> float:
        """脉冲 -> 前轮角度(deg)。兼容 steer_table_motordeg 升序或降序。"""
        xs = list(self.steer_table_motordeg)  # 脉冲
        ys = list(self.steer_table_wheeldeg)  # 车轮角度

        # 若脉冲表是降序，把两表一起反转成升序，bisect_left 才能用
        if xs[0] > xs[-1]:
            xs = xs[::-1]
            ys = ys[::-1]

        if pulse <= xs[0]:
            return float(ys[0])
        if pulse >= xs[-1]:
            return float(ys[-1])

        i = bisect_left(xs, pulse) - 1
        if i < 0:
            i = 0
        x0, x1 = xs[i], xs[i + 1]
        t = (pulse - x0) / (x1 - x0)
        return ys[i] + t * (ys[i + 1] - ys[i])
    def _publish_feedback(self, steer_rad):
        """根据专项指令，将关节状态发布，给后轮驱动节点，然后通过后轮驱动节点将数据再发布成关节状态。"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['lh_joint', 'lq_joint', 'rh_joint', 'rq_joint']
        msg.position = [0.0, steer_rad, 0.0, steer_rad]
        msg.velocity = [0.0, 0.0, 0.0, 0.0]
        self.steer_feedback_pub.publish(msg)

    # ===================IMU 与航向保持 PID（移植自 wheel_dir_pwm.py）====================================
    """IMU回调"""
    def _imu_callback(self, msg: Imu):
        now = self.get_clock().now()
        yaw = self._yaw_from_quaternion(
            msg.orientation.x, msg.orientation.y,
            msg.orientation.z, msg.orientation.w)
        if yaw is None:
            self._handle_invalid_imu(now)
            return
        # ---------- 加速度计 (m/s^2) ----------
        # ax = msg.linear_acceleration.x
        # ay = msg.linear_acceleration.y
        # az = msg.linear_acceleration.z
        #
        # # ---------- 陀螺仪 (rad/s) ----------
        # gx = msg.angular_velocity.x
        # gy = msg.angular_velocity.y
        # gz = msg.angular_velocity.z
        #
        # self.get_logger().info(f'航{yaw:.2F},陀螺仪={gx:.2F}-{gy:.2F}-{gz:.2F},加速度={ax:.2F}-{ay:.2F}-{az:.2F}')

        # self._accept_valid_imu(now, yaw_filtered)
        # 航向角滤波器，得到中指滤波和一阶低通滤波器之后的数据
        yaw_filtered = self._filter_yaw(yaw)
        self._current_yaw = yaw_filtered
        heading_correction_deg = 0.0

        # 采集初始化角度

        # 当执行状态标志为真时，启动定时器，定时2秒，超过2秒后，启动PID，如果没有超过2秒，执行标志变假，则计时清零
        if self.is_straight:
            settle = (now - self._straight_start_time).nanoseconds / 1e9
            # self.get_logger().info(f'直行等待时间：{settle}')

            if settle < self._heading_settle_time:  # 航向稳定时间
                self._last_heading_correction_deg = 0.0
                self._heading_reference = self._current_yaw
                # self.get_logger().info(f'直行等待时间:{settle:.1f}，等待航向稳定中...')
                self._last_control_time = now
                self.motor_pid_plus = 0.0
                # self.get_logger().info(f'等待航向稳定中...')
            else:
                # 采样航向角度

                # 启动PID计算 航向角滤波器，得到中指滤波和一阶低通滤波器之后的数据
                heading_correction_deg = self._compute_heading_correction(self._current_yaw)
                self.motor_pid_plus = heading_correction_deg * 300
                self._pos_change_trig = True
                # self.get_logger().info(f'锁定航向:{self._heading_reference:.2f},实时航向:{self._current_yaw:.2f},'
                #                        f'电机位置:{self._current_target_pulses},PID:{self.motor_pid_plus}')

        else:
            # self.get_logger().info(f'直行标志:{self.is_straight}')
            self.motor_pid_plus = 0.0
            self._straight_start_time = now

        # 航向保持 PID 修正（度）
        # heading_correction_deg = self._compute_heading_correction(yaw_filtered)
        # total_deg =
        # total_deg = max(-self._angle_limit_deg,
        #                 min(self._angle_limit_deg, total_deg))
        #
        # target_pulses = self.center_pos + int(round(total_deg * self._pulses_per_degree))
        # target_pulses = max(0, target_pulses)
        # self.get_logger().info(f'航向={self._current_yaw:.2F},PID={heading_correction_deg},参数={target_pulses}')
        # self._accept_valid_imu(now, yaw_filtered)

    @staticmethod
    def _yaw_from_quaternion(x, y, z, w):
        values = (x, y, z, w)
        if not all(math.isfinite(v) for v in values):
            return None
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if norm < 1e-6:
            return None
        x, y, z, w = x / norm, y / norm, z / norm, w / norm
        return math.atan2(2.0 * (w * z + x * y),
                          1.0 - 2.0 * (y * y + z * z))
    @staticmethod
    def _normalize_angle(angle):
        angle = math.fmod(angle + math.pi, 2.0 * math.pi)
        if angle < 0:
            angle += 2.0 * math.pi
        return angle - math.pi
    """IMU滤波器"""
    def _filter_yaw(self, yaw_raw):
        """中值滤波 + 一阶低通滤波。"""
        self._yaw_median_queue.append(yaw_raw)
        window = self._yaw_median_window
        if window > 1:
            if len(self._yaw_median_queue) > window:
                self._yaw_median_queue = self._yaw_median_queue[-window:]
            if len(self._yaw_median_queue) < window:
                median_yaw = yaw_raw
            else:
                base = self._yaw_median_queue[0]
                diffs = sorted(
                    self._normalize_angle(a - base)
                    for a in self._yaw_median_queue)
                median_yaw = self._normalize_angle(base + diffs[len(diffs) // 2])
        else:
            median_yaw = yaw_raw

        if self._yaw_lowpass_prev is None:
            self._yaw_lowpass_prev = median_yaw
            return median_yaw
        delta = self._normalize_angle(median_yaw - self._yaw_lowpass_prev)
        self._yaw_lowpass_prev = self._normalize_angle(
            self._yaw_lowpass_prev + self._yaw_lowpass_alpha * delta)
        return self._yaw_lowpass_prev
    def _handle_invalid_imu(self, now):
        self._last_imu_time = now
        self._imu_invalid_count += 1
        self._imu_recover_start_time = None
        if self._imu_invalid_count >= self._imu_invalid_frames_before_fault:
            self._mark_imu_fault()
    def _accept_valid_imu(self, now, yaw):
        self._current_yaw = yaw
        self._imu_received = True
        self._last_imu_time = now
        self._imu_invalid_count = 0
        if not self._imu_fault:
            self._imu_recover_start_time = None
            return
        if self._imu_recover_start_time is None:
            self._imu_recover_start_time = now
        elapsed = (now - self._imu_recover_start_time).nanoseconds / 1e9
        if elapsed >= self._imu_recover_time:
            self._imu_fault = False
            self._imu_recover_start_time = None
            self.get_logger().info('IMU 已恢复，允许重新启用航向保持')
    def _mark_imu_fault(self):
        if self._imu_fault:
            return
        self._imu_fault = True
        self._imu_recover_start_time = None
        self._disable_heading_control()
        self.get_logger().warn('检测到 IMU 异常，关闭航向 PID')

    # ===================IMU 与航向保持 PID（移植自 wheel_dir_pwm.py）====================================
    def _disable_heading_control(self):
        self._heading_control_active = False
        self._heading_reference = None
        self._straight_start_time = None
        self._reset_heading_pid()

    def _reset_heading_pid(self):
        self._last_control_time = None
        self._last_yaw_error = 0.0
        self._yaw_integral = 0.0

    # ===================航向保持计算=======================
    def _compute_heading_correction(self, current_yaw):
        """计算直线航向保持修正量（度）。标定模式下强制保持锁定航向。
        current_yaw 航向角度，不是弧度
        """
        now = self.get_clock().now()
        if self._last_control_time is None:
            self._last_control_time = now
            return 0.0

        # ---------- dt ----------
        dt = (now - self._last_control_time).nanoseconds / 1e9
        if dt <= 0.0:
            self._last_heading_correction_deg = 0.0
            self._last_control_time = now
            self._last_yaw_error = 0.0
            return 0.0
        # 防止积分微分被异常放大
        if dt > 0.2:
            dt = 0.2

        # 相对偏航误差，统一到 [-180°, 180°]。
        yaw_error_rad = self._normalize_angle(current_yaw - self._heading_reference)
        yaw_error_deg = math.degrees(yaw_error_rad)
        # 偏航误差过大：直接关闭 PID，使用原始手柄转向角
        if abs(yaw_error_deg) > self._max_yaw_error_deg:
            self._mark_imu_fault()
            self._last_heading_correction_deg = 0.0
            return 0.0
        # 积分项，并做抗饱和限幅。
        self._yaw_integral += yaw_error_deg * dt
        int_limit = self._heading_integral_limit_deg
        self._yaw_integral = max(-int_limit, min(int_limit, self._yaw_integral))
        # 微分项：误差变化率，用于抑制振荡；kd=0 时该项为 0
        derivative = (yaw_error_deg - self._last_yaw_error) / dt
        self._last_yaw_error = yaw_error_deg
        # 标准位置式 PID 输出，单位 °
        pid = (self._heading_kp * yaw_error_deg
               + self._heading_ki * self._yaw_integral
               + self._heading_kd * derivative)

        correction = self._heading_correction_sign * pid
        limit = self._heading_correction_limit_deg
        # 负反馈：航向偏左（yaw 增大）时，需要输出右转修正（转向角减小）
        # 如果实车方向相反，把参数 heading_correction_sign 改成 +1.0
        correction = max(-limit, min(limit, correction))

        self._last_control_time = now
        self._last_heading_correction_deg = correction
        # 调试时可打开下面这行日志，观察 yaw / 误差 / 修正量。
        # self.get_logger().info(
        #     f'yaw={math.degrees(self._current_yaw):.2f}° '
        #     f'error={yaw_error_deg:.2f}° correction={correction:.2f}°'
        # )
        return correction

    # ==================遥控的回调函数  各个通道的数值回调更新 ==============================================
    def _joy_state_callback(self, msg: JoyState):
        """遥控触发的各个通道的数值回调"""
        """50HZ 接收 /hardware/front_steering_cmd（rad），计算目标位置并下发。"""
        now = self.get_clock().now()
        raw_channels = [
            msg.ch01, msg.ch02, msg.ch03, msg.ch04, msg.ch05,
            msg.ch06, msg.ch07, msg.ch08, msg.ch09, msg.ch10,
        ]
        switch06 = msg.switch06
        switch07 = msg.switch07
        # self.get_logger().info(f'{raw_channels}')
        channel_8 = raw_channels[7]
        # self.get_logger().info(f'{channel_8}')
        # ---- 复位前轮转向电机故障：switch07 上升沿触发一次 ----
        if channel_8 >= 1700 and not self._reset_btn_prev:
            self._req_clear_error = True
            self.get_logger().warn('手柄触发：复位前轮转向电机故障')
            self._reset_btn_prev = True
        if channel_8 <= 1700:
            self._reset_btn_prev = False

        # 增加开关状态，用来启动定速前进
        if not switch06 :
            self._button_preess_status = False
            angular_z = raw_channels[0]
        else:
            angular_z = 0.0
            if not self._button_preess_status:
                self._button_preess_status = True
        linear_x = raw_channels[2]

        # ==================航向保持状态判定 =========================
        if abs(angular_z) > 0.0:
            self.is_straight = False  # 如果角速度大于0，那么肯定在转向，所以肯定不是直行状态
        else:
            if linear_x > 0.0:
                self.is_straight = True
            else:
                self.is_straight = False
        #
        # # 根据线速度和角速度以及车架计算前轮转向角
        # delta  = self.cmd_vel_to_delta_(linear_x=linear_x,angular_z=angular_z)
        # pulse,deg = self.delta_to_pulse(delta)
        # # PID补偿添加位置
        #
        # self._current_target_pulses = pulse
        # # 值改变发送一次标志位
        # if self._pos_last_ != self._current_target_pulses and self._pos_change_trig == False:
        #     self._pos_change_trig = True
        #     self._pos_last_ = self._current_target_pulses


    # ==================twist转换成前轮转向角 ================================================
    """线速度限制角速度，互相锁定速度，方便原地掉头等"""
    """互锁计算，前轮转向角和线速度互关"""
    def cmd_vel_to_delta_(self, linear_x, angular_z):
        """对输入的线速度和角速度进行限幅调整"""
        v, w = float(linear_x), float(angular_z)
        # 查看是否有非法数据，none，或者其他数据
        if not (math.isfinite(v) and math.isfinite(w)):
            return self.current_delta

        # 1) 低速保护（带滞回）
        # 当线速度低于最小速度的时候，进行低速保护，当恢复速度的时候，需要大于低速的1.5倍
        if abs(v) < self.min_speed:
            self._low_speed = True
        elif abs(v) > self.min_speed * 1.5:
            self._low_speed = False

        # 线速度过低标志，对角速度进行限制
        if self._low_speed:
            delta = 0.0 if abs(w) < self.steer_eps else self.current_delta
            delta = max(-self.max_steer_angle,
                        min(self.max_steer_angle, delta))
            self.current_delta = delta
            return delta

        # 2) 按 v 动态缩放角速度（在 atan 之前）
        # 最小转弯半径
        Rmin = self.wheelbase / math.tan(self.max_steer_angle)
        # 随线速度变化的允许的最大角速度
        w_max = abs(v) / Rmin
        # 限幅后实际生效的角速度，指令想转100，但是max不够100，所有有此限幅
        w_eff = max(-w_max, min(w_max, w))

        # 3) 计算等效转角（天然不超限）
        delta = math.atan(self.wheelbase * w_eff / v)

        # 4) 兜底限幅
        delta = max(-self.max_steer_angle,
                    min(self.max_steer_angle, delta))

        # 5) 变化率限制（步进电机友好）
        max_step = math.radians(10.0)  # 按控制周期调，10° 比较温和
        delta = max(self.current_delta - max_step,
                    min(self.current_delta + max_step, delta))

        self.current_delta = delta
        return delta
    # 将转向角弧度转换成前轮电机转向脉冲
    # 核心 2：delta（rad） -> 步进电机绝对脉冲
    def delta_to_pulse(self, delta_rad: float) -> int:
        """
        前轮等效转角 delta_rad（rad）→ 步进电机绝对目标脉冲。
        表值直接作为绝对脉冲输出，再做软限位。
        """
        if not math.isfinite(delta_rad):
            # 非法值：回零位（0° 对应值）
            return self._interp_pulse(0.0)

        # 弧度 → 角度，并按机械限位 clamp
        deg = math.degrees(delta_rad)
        deg = max(-self.max_steer_angle_deg,
                  min(self.max_steer_angle_deg, deg))

        # 查表 → 绝对脉冲
        target = self._interp_pulse(deg)
        # self.get_logger().info(f'映射表脉冲：{target}')

        # 软限位兜底
        target = max(self.min_pulse, min(self.max_pulse, target))
        return target,deg
    # 映射表的插值计算
    def _interp_pulse(self, deg: float) -> int:
        """
        根据前轮角度 deg（deg），在映射表上插值得到电机目标位置（脉冲）。
        表外 clamp 到端点，不外推。
        """
        xs = self.steer_table_wheeldeg  # 前轮角度，升序
        ys = self.steer_table_motordeg  # 电机目标值，单调递增

        # 表外：夹到端点，不外推
        if deg <= xs[0]:
            return int(round(ys[0]))
        if deg >= xs[-1]:
            return int(round(ys[-1]))

        i = bisect_left(xs, deg) - 1  # 比 bisect_right 更贴合原逻辑
        x0 = xs[i]
        t = (deg - x0) / (xs[i + 1] - x0)
        return round(ys[i] + t * (ys[i + 1] - ys[i]))

    # ==================================================================





    # ================== 遥控触发 保存航向修正量 ================================================
    def _finalize_calibration(self):
        if self._imu_fault or not self._imu_received:
            self.get_logger().warn('航向修正失败：IMU 不可用，未保存补偿')
            self._calibrating = False
            self._calib_start_time = None
            return

        # 把当前 PID 修正量折算成脉冲偏移，累加到 center_pos
        offset = int(round(
            self._steering_sign * self._last_heading_correction_deg
            * self._pulses_per_degree))
        new_center = max(0, self.center_pos + offset)

        self.center_pos = new_center
        self.set_parameters([
            Parameter('center_pos', Parameter.Type.INTEGER, new_center)])
        self._persist_center_pos()

        # 归中补偿已更新，重新锁定航向并复位 PID
        self._calibrating = False
        self._calib_start_time = None
        self._heading_reference = self._current_yaw
        self._reset_heading_pid()
        self._last_control_time = self.get_clock().now()
        self.get_logger().info(
            f'航向修正完成：center_pos {self.center_pos - offset} -> '
            f'{self.center_pos}（偏移 {offset}）')

    # =================== 读取和保存补偿位置 ===============================================
    """读取补偿位置"""
    def _load_center_pos(self, default):
        path = Path(self._calibration_file).expanduser()
        if not path.exists():
            return default
        try:
            for line in path.read_text(encoding='utf-8').splitlines():
                line = line.strip()
                if line.startswith('center_pos:'):
                    return int(line.split(':', 1)[1].strip())
        except Exception:  # noqa: BLE001
            pass
        return default

    """保存补偿位置"""
    def _persist_center_pos(self):
        path = Path(self._calibration_file).expanduser()
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f'center_pos: {int(self.center_pos)}\n',
                            encoding='utf-8')
            self.get_logger().info(f'归中补偿已保存到 {path}')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'保存归中补偿失败: {exc}')

    # 节点销毁
    def destroy_node(self):
        self.get_logger().info('正在停止前轮转向节点...')
        self._req_enable = False
        self._stop_event.set()
        if self._comm_thread.is_alive():
            self._comm_thread.join(timeout=2.0)
        self.close_port()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FrontSteeringNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
