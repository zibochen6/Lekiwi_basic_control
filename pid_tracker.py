"""
基于PID控制的目标追踪系统
优化版本，解决原系统的控制不稳定问题
"""
import cv2
import numpy as np
import threading
from ultralytics import YOLO
import torch
from collections import defaultdict
import math
import sys
import queue
from tracking_config import *
import serial
import time
from move_control import SerialController, kinematics_solver
from pid_controller import DualAxisPIDController


class PIDTracker:
    """基于PID控制的目标追踪器"""
    
    def __init__(self, model_path):
        """初始化追踪器"""
        self.model = YOLO(model_path, task="detect")
        
        # 串口控制器
        self.serial_controller = SerialController()
        
        # PID控制器
        self.pid_controller = DualAxisPIDController(
            x_pid_params=PID_CONFIG['x_axis'],
            y_pid_params=PID_CONFIG['y_axis']
        )
        
        # 控制参数
        self.min_error_threshold = TRACKING_CONFIG['min_error_threshold']
        self.max_no_target_time = TRACKING_CONFIG['max_no_target_time']
        self.last_target_time = time.time()
        self.enable_pid = TRACKING_CONFIG['enable_pid']
        self.smooth_factor = TRACKING_CONFIG['smooth_factor']
        
        # 目标点设置
        self.target_x = TRACKING_CONFIG['frame_center_x']
        self.target_y = TRACKING_CONFIG['frame_center_y'] + TRACKING_CONFIG['target_offset_y']
        
        # 状态变量
        self.track_history = defaultdict(lambda: [])
        self.last_output = (0.0, 0.0)  # 上次的输出，用于平滑
        self.target_lost_count = 0
        self.max_target_lost_count = 1  # 连续丢失目标的最大次数
        
        # 新增：目标检测状态管理
        self.has_target = False  # 当前是否有目标
        self.last_target_center = None  # 上次目标中心位置
        self.target_confidence_history = []  # 目标置信度历史
        self.max_confidence_history = 10  # 最大历史长度
        
        # 新增：控制状态管理
        self.is_moving = False  # 当前是否在移动
        self.last_move_time = 0  # 上次移动时间
        
        # 新增：安全停止机制
        self.emergency_stop = False  # 紧急停止标志
        self.last_control_time = 0  # 上次控制时间
        self.max_control_interval = 0.1  # 最大控制间隔（秒）
        
        # 新增：性能优化
        self.frame_count = 0  # 帧计数器
        self.display_interval = 5  # 显示间隔（每N帧显示一次）
        self.last_display_time = 0  # 上次显示时间
        
        # 初始化
        self.serial_controller.stop()
        self.pid_controller.set_target(self.target_x, self.target_y)
        
    def calculate_target_center(self, box):
        """计算目标中心点"""
        x, y, w, h = box
        cx = int(x)
        cy = int(y)
        return cx, cy
        
    def is_target_in_range(self, cx, cy, img_width, img_height):
        """检查目标是否在合理范围内"""
        margin = 50  # 边界余量
        return (margin <= cx <= img_width - margin and 
                margin <= cy <= img_height - margin)
        
    def update_target_tracking(self, cx, cy, track_id, confidence):
        """更新目标追踪信息"""
        current_time = time.time()
        
        # 更新追踪历史
        track = self.track_history[track_id]
        track.append((float(cx), float(cy), current_time))
        
        # 限制历史长度
        if len(track) > 50:
            track.pop(0)
            
        # 更新置信度历史
        self.target_confidence_history.append(confidence)
        if len(self.target_confidence_history) > self.max_confidence_history:
            self.target_confidence_history.pop(0)
            
        # 更新最后检测时间和状态
        self.last_target_time = current_time
        self.target_lost_count = 0
        self.has_target = True
        self.last_target_center = (cx, cy)
        
        return True
        
    def calculate_control_output(self, cx, cy):
        """计算控制输出"""
        # 计算误差
        error_x = cx - self.target_x
        error_y = cy - self.target_y
        
        # 计算距离中心点的距离
        distance = math.sqrt(error_x**2 + error_y**2)
        
        # 如果距离太小，直接返回0
        if distance < self.min_error_threshold:
            self.last_output = (0.0, 0.0)
            return 0.0, 0.0
        
        if not self.enable_pid:
            # 使用简单的比例控制，根据距离调整速度
            base_speed = 0.1
            distance_factor = min(distance / 100.0, 1.0)  # 距离因子，最大为1
            speed_factor = max(distance_factor, 0.1)  # 最小速度因子为0.1
            
            vx = -error_y * base_speed * speed_factor  # 前后移动
            vy = error_x * base_speed * speed_factor   # 左右移动
            
            # 应用输出平滑
            smooth_vx = self.smooth_factor * self.last_output[0] + (1 - self.smooth_factor) * vx
            smooth_vy = self.smooth_factor * self.last_output[1] + (1 - self.smooth_factor) * vy
            
            self.last_output = (smooth_vx, smooth_vy)
            return smooth_vx, smooth_vy
        else:
            # 分别控制X轴和Y轴误差，目标为0
            # 注意：PID控制器的逻辑是 error = setpoint - current_value
            # 需要将误差的符号反转
            vx = self.pid_controller.x_pid.update(0, error_y)   # Y轴误差直接控制前后移动
            vy = self.pid_controller.y_pid.update(0, -error_x)  # X轴误差反向控制左右移动
            
            # 根据距离动态调整输出强度
            if TRACKING_CONFIG['distance_control']['enabled']:
                max_distance = TRACKING_CONFIG['distance_control']['max_distance']
                min_speed_factor = TRACKING_CONFIG['distance_control']['min_speed_factor']
                curve_type = TRACKING_CONFIG['distance_control']['distance_curve']
                
                # 计算距离因子
                if curve_type == 'linear':
                    # 线性关系：距离越近，速度越小
                    distance_factor = min(distance / max_distance, 1.0)
                elif curve_type == 'quadratic':
                    # 二次关系：更平滑的速度变化
                    distance_factor = min((distance / max_distance) ** 2, 1.0)
                elif curve_type == 'exponential':
                    # 指数关系：距离很近时速度急剧减小
                    distance_factor = min((distance / max_distance) ** 0.5, 1.0)
                else:
                    distance_factor = min(distance / max_distance, 1.0)
                
                # 应用最小速度限制
                speed_factor = max(distance_factor, min_speed_factor)
                
                # 应用距离因子
                vx *= speed_factor
                vy *= speed_factor
            
            # 输出平滑
            smooth_vx = self.smooth_factor * self.last_output[0] + (1 - self.smooth_factor) * vx
            smooth_vy = self.smooth_factor * self.last_output[1] + (1 - self.smooth_factor) * vy
            
            self.last_output = (smooth_vx, smooth_vy)
            return smooth_vx, smooth_vy
            
    def should_move(self, error_x, error_y):
        """判断是否应该移动"""
        error_magnitude = math.sqrt(error_x**2 + error_y**2)
        return error_magnitude > self.min_error_threshold
        
    def handle_no_target(self):
        """处理无目标情况：一旦丢失目标立即停止移动"""
        # 立即停止所有移动
        self.serial_controller.stop()
        
        # 重置PID控制器
        if self.enable_pid:
            self.pid_controller.reset()
            
        # 重置输出平滑
        self.last_output = (0.0, 0.0)
        
        # 更新状态
        self.has_target = False
        self.is_moving = False
        self.last_target_center = None
        self.emergency_stop = True  # 设置紧急停止标志
        
        # 增加丢失计数
        self.target_lost_count += 1
        
        # 打印提示（可选）
        if self.target_lost_count == 1:  # 只在第一次丢失时打印
            print("目标丢失，立即停止移动")
            
    def check_emergency_stop(self):
        """检查是否需要紧急停止"""
        current_time = time.time()
        
        # 如果控制间隔过长，触发紧急停止
        if current_time - self.last_control_time > self.max_control_interval:
            if self.is_moving:
                print("控制超时，紧急停止")
                self.serial_controller.stop()
                self.is_moving = False
                self.emergency_stop = True
                return True
                
        return False
        
    def is_confidence_stable(self, confidence):
        """检查置信度是否稳定"""
        if len(self.target_confidence_history) < 3:
            return True  # 历史数据不足，认为稳定
            
        # 计算最近几次检测的置信度方差
        recent_confidences = self.target_confidence_history[-3:]
        mean_conf = sum(recent_confidences) / len(recent_confidences)
        variance = sum((c - mean_conf) ** 2 for c in recent_confidences) / len(recent_confidences)
        
        # 如果方差小于阈值，认为置信度稳定
        return variance < 0.01  # 可调整的阈值
                
    def target_track(self, img):
        """主要的目标追踪函数"""
        # 检查紧急停止
        if self.check_emergency_stop():
            return img
            
        # 获取图像尺寸
        img_height, img_width = img.shape[:2]
        
        # 更新目标点（考虑图像尺寸变化）
        self.target_x = img_width // 2
        self.target_y = (img_height // 2) + TRACKING_CONFIG['target_offset_y']
        self.pid_controller.set_target(self.target_x, self.target_y)
        
        # 初始化检测状态
        detected_target = False
        
        # 注意：不在这里预先停止，而是在检测到目标后再决定是否移动
        
        # 绘制目标点
        cv2.circle(img, (self.target_x, self.target_y), radius=8, color=(0, 0, 255), thickness=-1)
        
        # YOLO检测
        result = self.model.track(img, imgsz=640, verbose=False, conf=0.7)[0]
        
        # 检查是否有检测结果
        if result is None or not hasattr(result, 'boxes') or len(result.boxes) == 0:
            self.handle_no_target()
            return img
            
        # 获取检测结果
        names = result.names if hasattr(result, 'names') else {}
        boxes = result.boxes.xywh.cpu()
        trace_ids = result.boxes.id.int().cpu().tolist()
        cls_ids = result.boxes.cls.int().cpu().tolist()
        confs = result.boxes.conf.cpu().tolist()
        
        best_target = None
        best_confidence = 0.0
        
        # 寻找最佳目标
        for box, track_id, cls_id, conf in zip(boxes, trace_ids, cls_ids, confs):
            class_name = names.get(cls_id, str(cls_id))
            if class_name != TARGET_NAME:
                continue
                
            cx, cy = self.calculate_target_center(box)
            
            # 检查目标是否在合理范围内
            if not self.is_target_in_range(cx, cy, img_width, img_height):
                continue
                
            # 选择置信度最高且稳定的目标
            if conf > best_confidence:
                # 检查置信度稳定性（可选）
                if self.is_confidence_stable(conf):
                    best_confidence = conf
                    best_target = {
                        'box': box,
                        'center': (cx, cy),
                        'track_id': track_id,
                        'confidence': conf,
                        'class_name': class_name
                    }
        
        # 处理最佳目标
        if best_target is not None:
            detected_target = True
            box = best_target['box']
            cx, cy = best_target['center']
            track_id = best_target['track_id']
            confidence = best_target['confidence']
            class_name = best_target['class_name']
            
            # 更新追踪信息
            self.update_target_tracking(cx, cy, track_id, confidence)
            
            # 重置目标丢失计数
            self.target_lost_count = 0
            
            # 绘制检测框和轨迹
            x, y, w, h = box
            x1, y1, x2, y2 = int(x - w/2), int(y - h/2), int(x + w/2), int(y + h/2)
            
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 255), 2)
            cv2.circle(img, (cx, cy), radius=5, color=(0, 255, 0), thickness=-1)
            
            # # 绘制轨迹
            # if track_id in self.track_history:
            #     track = self.track_history[track_id]
            #     if len(track) > 1:
            #         points = [(int(p[0]), int(p[1])) for p in track[-20:]]  # 最近20个点
            #         for i in range(1, len(points)):
            #             cv2.line(img, points[i-1], points[i], (255, 255, 0), 2)
            
            # 计算误差
            error_x = cx - self.target_x
            error_y = cy - self.target_y
            
            # 显示信息
            label = f'{class_name} {confidence:.2f}'
            cv2.putText(img, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            
            
            # 判断是否需要移动
            if self.should_move(error_x, error_y):
                # 计算控制输出
                vx, vy = self.calculate_control_output(cx, cy)
                vy = -vy
                print(f"vx={vx},vy={vy}")
                # 检查输出是否有效（不为0）
                if abs(vx) > 0.01 or abs(vy) > 0.01:
                    # 运动学解算并发送命令
                    w = 0.0  # 暂时不旋转
                    v0, v1, v2 = kinematics_solver(vx, vy, w)
                    self.serial_controller.send_command(v0, v1, v2)
                    
                    # 更新移动状态
                    self.is_moving = True
                    self.last_move_time = time.time()
                    self.last_control_time = time.time()
                    self.emergency_stop = False  # 清除紧急停止标志
                    
                    # 显示运动方向（优化：减少频繁的字符串操作）
                    self.frame_count += 1
                    if self.frame_count % self.display_interval == 0:
                        direction_x = "front" if vx > 0 else "back" if vx < 0 else "stop"
                        direction_y = "right" if vy > 0 else "left" if vy < 0 else "mid"
                        direction_text = f'Direction: {direction_x}  {direction_y}'
                        cv2.putText(img, direction_text, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                else:
                    # 输出太小，停止移动
                    self.serial_controller.stop()
                    self.is_moving = False
            else:
                # 误差很小，停止移动
                self.serial_controller.stop()
                self.is_moving = False
        
        # 如果没有检测到目标，立即停止
        if not detected_target:
            # 只有在之前有目标时才处理丢失情况
            if self.has_target:
                self.handle_no_target()            
        return img


def main():  
    # 初始化
    model_path = "./models/best_n_bottle.engine"
    tracker = PIDTracker(model_path)

    # 摄像头设置
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)   
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720) 
    cap.set(cv2.CAP_PROP_FPS, 120)
    
    # 确认设置
    print("摄像头设置:")
    print(f"Width: {cap.get(cv2.CAP_PROP_FRAME_WIDTH)}")
    print(f"Height: {cap.get(cv2.CAP_PROP_FRAME_HEIGHT)}")
    print(f"FPS: {cap.get(cv2.CAP_PROP_FPS)}")
    
    # 检查摄像头是否正常打开
    if not cap.isOpened():
        print("错误：无法打开摄像头！")
        return
    # 控制循环
    p_time = time.time()
    frame_count = 0
    
    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break
                
            frame = cv2.flip(frame, 1)  # 水平镜像
            
            # 追踪处理
            frame = tracker.target_track(frame)
            
            # 计算FPS
            c_time = time.time()
            fps = 1 / (c_time - p_time)
            p_time = c_time
            frame_count += 1
            
            # 显示FPS和系统状态
            cv2.putText(frame, f"FPS: {fps:.1f}", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # 显示图像
            cv2.imshow("Tracker", frame)
            
            # 按键处理
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('r'):
                # 重置PID控制器
                tracker.pid_controller.reset()
                print("PID控制器已重置")
            elif key == ord('p'):
                # 切换PID控制
                tracker.enable_pid = not tracker.enable_pid
                print(f"PID控制: {'启用' if tracker.enable_pid else '禁用'}")
                
    except KeyboardInterrupt:
        print("用户中断")
    finally:
        # 清理资源
        tracker.serial_controller.stop()
        tracker.serial_controller.close()
        cap.release()
        cv2.destroyAllWindows()
        print("系统已关闭")


if __name__ == "__main__":
    main()
