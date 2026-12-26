from setuptools import find_packages, setup

package_name = 'df_motor_ctr'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (f'share/{package_name}/config', ['config/motor_control.yaml']),
        # (f'share/{package_name}/config', ['config/wheel_dir_pwm.yaml']),
        (f'share/{package_name}/config', ['config/front_steering.yaml']),
        (f'share/{package_name}/launch', ['launch/df_joy_control.launch.py']),
        (f'share/{package_name}/launch', ['launch/front_steering.launch.py']),
        (f'share/{package_name}/launch', ['launch/rear_drive.launch.py']),
        (f'share/{package_name}/launch', ['launch/front_steering_test.launch.py'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dengfei',
    maintainer_email='793709242@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'get_topic_joy = df_motor_ctr.get_topic_joy:main',
            'motor_ctr = df_motor_ctr.motor_control:main',   # 电机控制
            # 'wheel_dir = df_motor_ctr.wheel_dir_pwm:main',   # 转向控制（旧舵机版）
            'front_steering = df_motor_ctr.front_steering:main',  # 转向控制（步进电机版）
            'front_steering_test = df_motor_ctr.front_steering_test:main',  # 转向控制测试程序（步进电机版）
            'steering_calib_collect = df_motor_ctr.steering_calib_collect:main',  # 转向角标定采集
        ],
    },
)
