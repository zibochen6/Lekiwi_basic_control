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
from move_control import kinematics_solver
import serial
import time


class PIDController:
    """PID控制器类"""
    def __init__(self, kp=PID_CONFIG['kp'], ki=PID_CONFIG['ki'], kd=PID_CONFIG['kd'], 
                 max_output=PID_CONFIG['max_output'], min_output=PID_CONFIG['min_output']):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_output = max_output
        self.min_output = min_output
        
        self.previous_error = 0
        self.integral = 0
        self.last_time = time.time()
    
    def update(self, error):
        """更新PID控制器"""
        current_time = time.time()
        dt = current_time - self.last_time
        
        if dt <= 0:
            dt = 0.01
        
        # 比例项
        proportional = self.kp * error
        
        # 积分项
        self.integral += error * dt
        integral = self.ki * self.integral
        
        # 微分项
        derivative = self.kd * (error - self.previous_error) / dt
        
        # PID输出
        output = proportional + integral + derivative
        
        # 限制输出范围
        output = max(self.min_output, min(self.max_output, output))
        
        # 更新状态
        self.previous_error = error
        self.last_time = current_time
        
        return output

class SerialController:
    """串口控制器类"""
    def __init__(self):
        self.ser = serial.Serial(
            port=SERIAL_CONFIG['port'],
            baudrate=SERIAL_CONFIG['baudrate'],
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=SERIAL_CONFIG['timeout']
        )
        self.command_queue = queue.Queue()
        self.running = True
        
        # 启动命令发送线程
        self.send_thread = threading.Thread(target=self._send_commands)
        self.send_thread.daemon = True
        self.send_thread.start()
    
    def add_checksum(self, cmd: str) -> str:
        """计算校验和"""
        if not cmd.startswith("$"):
            raise ValueError("命令必须以 $ 开头")
        if "*" not in cmd:
            raise ValueError("命令里必须带 *")

        content = cmd[1:cmd.index("*")]
        checksum = 0
        for c in content:
            checksum ^= ord(c)

        return f"${content}*{checksum:02X}\r\n"
    
    def send_command(self, wheel0_speed, wheel1_speed, wheel2_speed):
        """发送运动命令"""
        # # 应用运动映射
        # if MOTION_MAPPING['invert_x']:
        #     wheel0_speed = -wheel0_speed
        # if MOTION_MAPPING['invert_y']:
        #     wheel1_speed = -wheel1_speed
            
        # 应用缩放因子
        wheel0_speed = int(wheel0_speed * MOTION_MAPPING['scale_factor'])
        wheel1_speed = int(wheel1_speed * MOTION_MAPPING['scale_factor'])
        wheel2_speed = int(wheel2_speed * MOTION_MAPPING['scale_factor'])
        
        # 限制速度范围
        wheel0_speed = max(-500, min(500, wheel0_speed))
        wheel1_speed = max(-500, min(500, wheel1_speed))
        wheel2_speed = max(-500, min(500, wheel2_speed))
        
        cmd = f"$A {wheel0_speed},{wheel1_speed},{wheel2_speed}*"
        full_cmd = self.add_checksum(cmd)
        self.command_queue.put(full_cmd)
        
        if DEBUG_CONFIG['print_commands']:
            print(f"发送命令: {full_cmd.strip()}")
    
    def stop(self):
        """停止小车"""
        stop_cmd = "$A 0,0,0*51\r\n"
        self.command_queue.put(stop_cmd)
    
    def _send_commands(self):
        """命令发送线程"""
        while self.running:
            try:
                if not self.command_queue.empty():
                    cmd = self.command_queue.get(timeout=0.1)
                    self.ser.write(cmd.encode("ascii"))
                time.sleep(SERIAL_CONFIG['command_interval'])
            except queue.Empty:
                continue
            except Exception as e:
                print(f"串口发送错误: {e}")
    
    def close(self):
        """关闭串口"""
        self.running = False
        self.stop()
        time.sleep(0.1)
        if self.ser.is_open:
            self.ser.close()

class Tracker():
    def __init__(self,model_path):
        self.model = YOLO(model_path,task="detect")
        #串口控制器
        self.serial_controller = SerialController()
        #PID控制器
        self.pid_x = PIDController()
        self.pid_y = PIDController()
        # 控制参数
        self.min_error_threshold = TRACKING_CONFIG['min_error_threshold']
        self.max_no_target_time = TRACKING_CONFIG['max_no_target_time']
        self.last_target_time = time.time()
        self.serial_controller.stop()
        print("初始化，停止移动")   

    def target_track(self,img):
        result = self.model.track(img, imgsz=640, verbose=False,conf=0.3)[0]
        if result is None or not hasattr(result, 'boxes'):
            return img
        # 获取类别名称映射
        names = result.names if hasattr(result, 'names') else {}
        # 获取图像尺寸
        image_height, image_width = img.shape[:2]
        # 画面中心区域
        center_x = image_width // 2
        center_y = image_height // 2
        img_center = (center_x,center_y)
        
        detected_target = False
        #过滤其他目标
        for box in result.boxes:
            cls_id = int(box.cls[0])
            class_name = names.get(cls_id, str(cls_id))
            if class_name != TARGET_NAME:
                continue 
            #期望目标信息
            detected_target = True
            if detected_target:
                self.last_target_time = time.time()
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)
                target_center = (cx,cy)
                conf = float(box.conf[0])
                # 获取track id
                track_id = None
                # if hasattr(box, 'id') and box.id is not None:
                #     track_id = int(box.id[0])
                #     valid_track_ids.add(track_id)

                label = f'{class_name} {conf:.2f} ID:{track_id}'
                print(f"目标中心: {cx}, {cy}")
                print(f"画面中心: {center_x}, {center_y}")
                #计算目标中心与画面中心误差
                error_x = cx - center_x
                error_y = cy - center_y
                print(f"误差: {error_x}, {error_y}")
                cv2.line(img, (center_x, center_y), 
                    (cx, cy), (0, 255, 255), 2)
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 255), 2)
                cv2.putText(img, label, (x1, y1 - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                if abs(error_x) > self.min_error_threshold or abs(error_y) > self.min_error_threshold:
                    # PID控制计算输出
                    output_x = self.pid_x.update(error_x)
                    output_y = self.pid_y.update(error_y)

                    print(f"output_x: {output_x}, output_y: {output_y}")

                    # 四象限控制：
                    # 画面右上(error_x>0,error_y<0) -> 向前(+) 右(+)
                    # 画面左上(error_x<0,error_y<0) -> 向前(+) 左(-)
                    # 画面右下(error_x>0,error_y>0) -> 向后(-) 右(+)
                    # 画面左下(error_x<0,error_y>0) -> 向后(-) 左(-)
                    # 将图像误差映射到底盘速度：前后(vx)取 -output_y，左右(vy)取 output_x
                    vx = -output_y
                    vy = output_x
                    w = 0.0

                    v0, v1, v2 = kinematics_solver(vx, vy, w)
                    self.serial_controller.send_command(v0, v1, v2)
                    
                else:
                    # 误差很小，停止移动
                    self.serial_controller.stop()
                    print("目标已居中，停止移动")

    

           
            else:
                self.serial_controller.stop()
                print("目标丢失，停止移动")   
                # 检查是否超过最大无目标时间
                if time.time() - self.last_target_time > self.max_no_target_time:
                    self.target_detected = False
                    self.serial_controller.stop()
                    print("目标丢失，停止移动")   
                    # if DEBUG_CONFIG['print_commands']:
                    #     print("目标丢失，停止移动")                  

        


def main():
    #初始化
    model_path = "./models/yolo11n.engine"
    tracker = Tracker(model_path)
    cap = cv2.VideoCapture(0)
    while True:
        ret, frame = cap.read()
        frame = cv2.flip(frame,  1)  # 水平镜像（参数1表示水平翻转）
        if not ret:
            break
        tracker.target_track(frame)
        cv2.imshow("result", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            serial_controller = SerialController()
            serial_controller.stop()
            print("停止移动")
            break
    cap.release()
    cv2.destroyAllWindows()
    pass



if __name__ == "__main__":
    main()