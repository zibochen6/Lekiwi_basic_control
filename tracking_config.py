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
    'command_interval': 0.05  # 命令发送间隔(秒)
}

# PID控制参数
PID_CONFIG = {
    # X轴PID参数
    'x_axis': {
        'kp': 0.8,  # 比例系数，控制响应速度
        'ki': 0,  # 积分系数，消除稳态误差
        'kd': 0.5,  # 微分系数，减少超调
        'max_output': 500,  # 最大输出限制
        'min_output': -500,  # 最小输出限制
        'integral_limit': 800,  # 积分项限制
        'deadband': 8  # 死区范围
    },
    # Y轴PID参数
    'y_axis': {
        'kp': 0.8,  # 比例系数，控制响应速度
        'ki': 0,  # 积分系数，消除稳态误差
        'kd': 0.5,  # 微分系数，减少超调
        'max_output': 500,  # 最大输出限制
        'min_output': -500,  # 最小输出限制
        'integral_limit': 800,  # 积分项限制
        'deadband': 8  # 死区范围
    }
}

# 追踪控制参数
TRACKING_CONFIG = {
    'min_error_threshold': 30,  # 最小误差阈值(像素)，小于此值不移动
    'max_no_target_time': 0.01,  # 最大无目标时间(秒)
    'frame_center_x': 640, 
    'frame_center_y': 240, 
    'target_offset_y': -120,  # Y轴目标点偏移
    'enable_pid': True,  # 启用PID控制
    'smooth_factor': 0.8,  # 平滑因子，用于输出平滑
    'distance_control': {
        'enabled': True,  # 启用距离控制
        'max_distance': 200,  # 最大距离(像素)，超过此距离使用最大速度
        'min_speed_factor': 0.1,  # 最小速度因子，防止速度过小
        'distance_curve': 'linear',  # 距离曲线类型: 'linear', 'quadratic', 'exponential'
    }
}

# 运动映射参数 (根据您的底盘调整)
MOTION_MAPPING = {
    'invert_x': False,   # 是否反转X轴方向
    'invert_y': False,   # 是否反转Y轴方向
    'scale_factor': 0.007,  # 速度缩放因子 (降低以减小轮子速度)
}

# 调试设置
DEBUG_CONFIG = {
    'show_detection_info': True,  # 显示检测信息
    'show_pid_info': False,  # 显示PID信息
    'print_commands': False,  # 打印发送的命令和速度计算过程
}

SPEED_CONFIG = {
    'max_output': 500,  # 轮子转速最大输出限制
    'min_output': -300,  # 最小输出限制
}

