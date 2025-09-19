'''
控制验证脚本
'''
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
        self.serial_lock = threading.Lock()
        self.latest_wheel_speeds = None
        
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
    
    def _parse_wheel_speed_response(self, response_str):
        """解析底盘轮速响应: $R vx,vy,vz*checksum -> 返回 dict

        返回: {"wheel0": float, "wheel1": float, "wheel2": float, "timestamp": float}
        解析失败返回 None
        """
        try:
            if response_str.startswith("$R ") and "*" in response_str:
                data_part = response_str[3:response_str.rfind("*")]
                vx, vy, vz = data_part.split(",")
                return {
                    "wheel0": float(vx),
                    "wheel1": float(vy),
                    "wheel2": float(vz),
                    "timestamp": time.time()
                }
        except Exception as e:
            if DEBUG_CONFIG.get('print_commands', False):
                print(f"解析轮速响应错误: {e}")
        return None

    def read_wheel_speeds(self):
        """主动查询并读取底盘各个轮子的实际转速。

        协议: 发送 $Q 请求, 期望收到 $R vx,vy,vz* 校验格式的响应。

        返回: dict 或 None, 字段: wheel0, wheel1, wheel2, timestamp
        """
        try:
            # 清理缓冲区，避免历史数据干扰
            try:
                with self.serial_lock:
                    self.ser.flushInput()
                    self.ser.flushOutput()
            except Exception:
                pass

            # 构造并发送查询命令 ($Q 的异或校验为 0x51)
            query_cmd = self.add_checksum("$Q*")
            with self.serial_lock:
                self.ser.write(query_cmd.encode("ascii"))

            # 等待一小段时间以便设备响应
            time.sleep(0.1)

            # 读取响应数据
            with self.serial_lock:
                response = self.ser.read(200)
            if not response:
                return None

            # 尝试逐行解析，找到以 $R 开头的有效行
            try:
                decoded = response.decode("ascii", errors="ignore")
            except Exception:
                return None

            for line in decoded.strip().splitlines():
                speed_data = self._parse_wheel_speed_response(line.strip())
                if speed_data is not None:
                    if DEBUG_CONFIG.get('print_commands', False):
                        print(f"[轮速] w0={speed_data['wheel0']:.2f}, w1={speed_data['wheel1']:.2f}, w2={speed_data['wheel2']:.2f}")
                    self.latest_wheel_speeds = speed_data
                    return speed_data

            return None
        except Exception as e:
            print(f"读取轮速失败: {e}")
            return None

    def get_latest_wheel_speeds(self):
        """返回最近一次读取到的轮速(若有)。"""
        return self.latest_wheel_speeds

    def _speed_monitor_loop(self):
        """后台轮速监控线程，不断发送 $Q 并解析 $R。"""
        interval = SERIAL_CONFIG.get('command_interval', 0.1)
        while self.running:
            try:
                data = self.read_wheel_speeds()
                if data is not None and DEBUG_CONFIG.get('print_commands', False):
                    pass
            except Exception:
                pass
            time.sleep(interval)

    def start_speed_monitor(self):
        """启动轮速监控线程。"""
        if not hasattr(self, 'speed_thread') or self.speed_thread is None or not self.speed_thread.is_alive():
            self.speed_thread = threading.Thread(target=self._speed_monitor_loop)
            self.speed_thread.daemon = True
            self.speed_thread.start()
    def limit_speed(self,speed, min_speed=0, max_speed=1000):
        # 限制最大值，允许速度为0
        if speed > 0:
            speed = min(speed, max_speed)
        elif speed < 0:
            speed = max(speed, -max_speed)
        # speed == 0 时不处理
        return speed

    def send_command(self, wheel0_speed, wheel1_speed, wheel2_speed):
        """发送运动命令"""
        
        # 记录原始输入
        original_speeds = (wheel0_speed, wheel1_speed, wheel2_speed)
        
        # 应用缩放因子
        wheel0_speed = int(wheel0_speed * MOTION_MAPPING["scale_factor"])
        wheel1_speed = int(wheel1_speed * MOTION_MAPPING["scale_factor"])
        wheel2_speed = int(wheel2_speed * MOTION_MAPPING["scale_factor"])
        
        # 记录缩放后的速度
        scaled_speeds = (wheel0_speed, wheel1_speed, wheel2_speed)
        
        # 限制速度范围
        wheel0_speed = self.limit_speed(wheel0_speed)
        wheel1_speed = self.limit_speed(wheel1_speed)
        wheel2_speed = self.limit_speed(wheel2_speed)
        
        # 记录最终速度
        final_speeds = (wheel0_speed, wheel1_speed, wheel2_speed)
        
        cmd = f"$A {wheel0_speed},{wheel1_speed},{wheel2_speed}*"
        full_cmd = self.add_checksum(cmd)
        self.command_queue.put(full_cmd)
        
        # 调试信息
        if DEBUG_CONFIG.get('print_commands', False):
            print(f"速度计算: 原始{original_speeds} -> 缩放{scaled_speeds} -> 最终{final_speeds}")
            print(f"发送命令: {full_cmd.strip()}")
        else:
            print(f"发送命令: {full_cmd.strip()}")
    
    def stop(self):
        """停止小车"""
        stop_cmd = "$A 0,0,0*51\r\n"
        # 立即发送停止命令，不通过队列
        try:
            with self.serial_lock:
                self.ser.write(stop_cmd.encode("ascii"))
            if DEBUG_CONFIG['print_commands']:
                print(f"立即发送停止命令: {stop_cmd.strip()}")
        except Exception as e:
            print(f"发送停止命令失败: {e}")
            # 如果立即发送失败，则放入队列
            self.command_queue.put(stop_cmd)
    
    def _send_commands(self):
        """命令发送线程"""
        while self.running:
            try:
                if not self.command_queue.empty():
                    cmd = self.command_queue.get(timeout=0.1)
                    with self.serial_lock:
                        self.ser.write(cmd.encode("ascii"))
                time.sleep(SERIAL_CONFIG['command_interval'])
            except queue.Empty:
                continue
            except Exception as e:
                print(f"串口发送错误: {e}")
    
    def close(self):
        """关闭串口"""
        self.running = False
        # 不需要再次调用stop()，因为用户应该已经手动调用了
        time.sleep(0.1)
        try:
            if hasattr(self, 'speed_thread') and self.speed_thread is not None and self.speed_thread.is_alive():
                self.speed_thread.join(timeout=1)
        except Exception:
            pass
        if self.ser.is_open:
            self.ser.close()


def cos_deg(angle_deg: float) -> float:
    """
    计算任意角度的余弦值。

    参数:
        angle_deg (float): 输入角度，单位为度

    返回:
        float: 余弦值
    """
    angle_rad = math.radians(angle_deg)  # 转换为弧度
    return math.cos(angle_rad)

def kinematics_solver(vx, vy, w):
    '''
    小车坐标系;vx,vy,w
    映射到三个轮子速度：
    v0 = vx * cos(30) - vy*cos(60) + L*w
    v1 = -vx * cos(30) - vy*cos(60) + w*L
    v2 = vx * 0 + vy + w*L
    '''
    omega = w
    k_w = 668
    k_v = 800  
    L = 0.10
    #转换成实际轮子转速
    vx = vx * k_v
    vy = vy * k_v
    omega = omega * k_w
    
    v0 = vx * cos_deg(30) - vy * cos_deg(60) + L * omega
    v1 = -vx * cos_deg(30) - vy * cos_deg(60) + L * omega
    v2 = vx * 0 + vy + L * omega
    #v1*1.36补齐差速
    return v0, v1, v2


    return v0, v1, v2    


if __name__ == "__main__":
    # 收发命令
    serial_controller = SerialController()
    serial_controller.start_speed_monitor()

    # 运动学解算示例 (vx, vy, w)
    vx = 0.1
    vy = 0
    w = 0

    v0, v1, v2 = kinematics_solver(vx, vy, w)
    print("V0:{},V1:{},V2:{}".format(v0, v1, v2))

    try:
        serial_controller.send_command(v0, v1, v2)
        print("发送命令")

        # 持续打印最新轮速
        # start_t = time.time()
        time.sleep(3)
    except KeyboardInterrupt:
        pass
    finally:
        serial_controller.stop()
        print("停止")
        serial_controller.close()