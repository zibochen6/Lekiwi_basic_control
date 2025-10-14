# 自动追踪系统配置文件
from torch import pixel_shuffle


TARGET_NAME = "Tissue paper"

DETECT_CONFIDENCE = 0.8

#像素与距离的比例 (最大启动速度)
pixel_distance_ratio = 4.0
distance_factor = 38
min_speed_factor_scale = 0.1

# 摄像头设置
CAMERA_CONFIG = {
    'camera_id': 0,
    'frame_width': 640,
    'frame_height': 480,
    'fps': 30
}


# # 串口通信设置
# SERIAL_CONFIG = {
#     'port': "/dev/ttyTHS1",  # 串口号
#     'baudrate': 921600,  # 波特率
#     'timeout': 1,  # 超时时间
#     'command_interval': 0.05  # 命令发送间隔(秒)
# }

scale = 0.7
# PID控制参数
PID_CONFIG = {
    # X轴PID参数
    'x_axis': {
        'kp': 0.6,  # 比例系数，提高响应性
        'ki': 0.1,  # 积分系数，消除稳态误差 (减少)
        'kd': 1.8,  # 微分系数，减少超调 (适度阻尼，提高响应性)
        'max_output': 120,  # 最大正向输出
        'min_output': -120,  # 最大负向输出
        'integral_limit': 800,  # 积分项限制
        'deadband': 8  # 死区范围
    },
    # Y轴PID参数
    'y_axis': {
        'kp': 0.6,  # 比例系数，提高响应性
        'ki': 0.1,  # 积分系数，消除稳态误差 (减少)
        'kd': 1.8,  # 微分系数，减少超调 (适度阻尼，提高响应性)
        'max_output': 120,  # 最大正向输出
        'min_output': -120,  # 最大负向输出
        'integral_limit': 800,  # 积分项限制
        'deadband': 8  # 死区范围
    }
}

# 追踪控制参数
TRACKING_CONFIG = {
    'min_error_threshold': 10,  # 最小误差阈值(像素)，平衡响应性和稳定性
    'max_no_target_time': 0.01,  # 最大无目标时间(秒)
    'frame_center_x': 640,
    'frame_center_y': 360,
    'target_offset_y': -100,  # Y轴目标点偏移
    'enable_pid': True,  # 启用PID控制
    'smooth_factor': 0.3,  # 平滑因子，平衡响应性和稳定性
    'distance_control': {
        'enabled': True,  # 启用距离控制
        'max_distance': 400,  # 最大距离(像素)，让小车在画面边缘就响应
        'min_speed_factor': 0.7,  # 最小速度因子，平衡速度和稳定性
        'distance_curve': 'linear',  # 距离曲线类型
    }
}

# 运动映射参数 (根据您的底盘调整)
MOTION_MAPPING = {
    'invert_x': False,   # 是否反转X轴方向
    'invert_y': False,   # 是否反转Y轴方向
    'scale_factor': 0.006,  # 速度缩放因子 (提高以增加轮子速度)
}

# 调试设置
DEBUG_CONFIG = {
    'show_detection_info': True,  # 显示检测信息
    'show_pid_info': False,  # 显示PID信息
    'print_commands': False,  # 打印发送的命令和速度计算过程
}

SPEED_CONFIG = {
    'max_output': 250,  # 轮子最大正向速度 (提高响应性)
    'min_output': -250,  # 轮子最大负向速度（反方向）
}

