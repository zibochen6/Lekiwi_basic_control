# 自动追踪系统配置文件
TARGET_NAME = "Tissue paper"
# 摄像头设置
CAMERA_CONFIG = {
    'camera_id': 0,
    'frame_width': 640,
    'frame_height': 480,
    'fps': 30
}


# 串口通信设置
SERIAL_CONFIG = {
    'port': "/dev/ttyTHS1",  # 串口号
    'baudrate': 921600,  # 波特率
    'timeout': 1,  # 超时时间
    'command_interval': 0.04  # 命令发送间隔(秒)
}

# PID控制参数
PID_CONFIG = {
    'kp': 0.8,  # 比例系数，控制响应速度
    'ki': 0.2,  # 积分系数，消除稳态误差
    'kd': 0.1,  # 微分系数，减少超调
    'max_output': 20000,  # 最大输出限制
    'min_output': -300,  # 最小输出限制
}

# 追踪控制参数
TRACKING_CONFIG = {
    'min_error_threshold': 40,  # 最小误差阈值(像素)，小于此值不移动
    'max_no_target_time': 1.0,  # 最大无目标时间(秒)
    'frame_center_x': 320,  # 画面中心X坐标 (640/2)
    'frame_center_y': 240,  # 画面中心Y坐标 (480/2)
}

# 运动映射参数 (根据您的底盘调整)
MOTION_MAPPING = {
    'invert_x': False,   # 是否反转X轴方向
    'invert_y': False,   # 是否反转Y轴方向
    'scale_factor': 3,  # 速度缩放因子
}

# 调试设置
DEBUG_CONFIG = {
    'show_detection_info': True,  # 显示检测信息
    'show_pid_info': True,  # 显示PID信息
    'print_commands': False,  # 打印发送的命令
}

SPEED_CONFIG = {
    'max_output': 20000,  # 轮子转速最大输出限制
    'min_output': -300,  # 最小输出限制
}

