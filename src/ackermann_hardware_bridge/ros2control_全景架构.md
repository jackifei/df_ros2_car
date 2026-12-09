┌────────────────────────────────────────────────────────────────────────────────┐
│                     ros2_control_node / controller_manager                     │
│                 （进程内，100Hz update loop，所有 interface 是内存数组）           │
│                                                                                │
│  ┌──────────────────────────────────────────────────────────────────────────┐  │
│  │                         控制器层（Controller Layer）                       │  │
│  │                                                                          │  │
│  │   ┌───────────────────────────┐        ┌──────────────────────────────┐  │  │
│  │   │  [4] joint_state_         │        │  [5] ackermann_steering_     │  │  │
│  │   │      broadcaster          │        │      controller              │  │  │
│  │   │  （只读分支）               │        │  （读写分支）                 │  │  │
│  │   │                           │        │                              │  │  │
│  │   │  update():                │        │  update():                   │  │  │
│  │   │   读 state_interface       │        │  ① 写 command_interface     │  │  │
│  │   │        │                  │        │   ② 读 state_interface       │  │  │
│  │   │        ▼                  │        │   ③ 运动学积分算 odom        │  │  │
│  │   │   发 /joint_states        │        │   ④ 发 odom + odom→base TF   │  │  │
│  │   └────────────┬──────────────┘        └───────────┬──────────┬───────┘  │  │
│  └────────────────┼───────────────────────────────────┼──────────┼──────────┘  │
│                   │ 读 state_interface                 │ 写 cmd    │ 读 state   │
│                   │                                   │ interface │ interface  │
│                   ▼                                   ▼           ▼            │
│  ┌──────────────────────────────────────────────────────────────────────────┐  │
│  │                    AckermannBridgeHardware（SystemInterface 插件）        │  │
│  │                                                                           │  │
│  │  read():  缓存 ← /hardware/joint_feedback  →  写 state_interface           │  │
│  │  write(): command_interface  →  发 /hardware/rear_wheel_cmd               │  │
│  │                              →  发 /hardware/front_steering_cmd           │  │
│  └──────────────┬───────────────────────────────────────────┬───────────────┘  │
│                 │ 订阅                                       │ 发布               │
└─────────────────┼───────────────────────────────────────────┼──────────────────┘
                  │                                           │
                  │  /hardware/joint_feedback                 │  /hardware/rear_wheel_cmd
                  │  (sensor_msgs/JointState)                  │  /hardware/front_steering_cmd
                  │                                           │
                  ▼                                           ▼
       ┌─────────────────────────────────────────────────────────────┐
       │                    df_motor_ctr（外部硬件驱动）                │
       │   订阅 cmd → 驱动电机/舵机 → 读编码器 → 发 /hardware/joint_feedback │
       └─────────────────────────────────────────────────────────────┘

════════════════════════ 以下是进程外的话题消费者 ═════════════════════════

   [/joint_states]  ──►  robot_state_publisher  ──►  /tf (base_link → 各 link)
        ▲                （订阅 /joint_states + /robot_description）
        │                ──►  RViz（可视化各关节姿态）
        │
   由 [4] joint_state_broadcaster 发布

   [/ackermann_steering_controller/odometry]  ──►  robot_localization (odom0)
   [/tf: odom → base_link]                     ──►  Nav2 / RViz
        ▲
   由 [5] ackermann_steering_controller 发布