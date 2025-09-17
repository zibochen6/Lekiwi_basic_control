#!/usr/bin/env python3
"""
测试速度读取进程的独立脚本
"""
import multiprocessing
from multiprocessing import Process, Queue
import time
import serial
from tracking_config import *

class SpeedReader:
    """底盘速度读取进程类"""
    def __init__(self, speed_queue, stop_event):
        self.speed_queue = speed_queue
        self.stop_event = stop_event
        self.ser = None
        
    def parse_response(self, response_str):
        """解析响应数据"""
        try:
            if response_str.startswith("$R "):
                # 提取速度数据 $R vx,vy,vz*checksum
                data_part = response_str[3:response_str.rfind("*")]
                vx, vy, vz = data_part.split(",")
                return {
                    "vx": float(vx),import os
import shutil
import random

# 源目录
src_img_dir = r'C:\Users\seeed\Desktop\data\data_set\img'
src_label_dir = r'C:\Users\seeed\Desktop\data\data_set\TXT'

# 创建dataset目录在与原图片文件夹同级目录
dataset_dir = os.path.join(os.path.dirname(src_img_dir), 'dataset')
train_dir = os.path.join(dataset_dir, 'train')
val_dir = os.path.join(dataset_dir, 'val')
os.makedirs(os.path.join(train_dir, 'images'), exist_ok=True)
os.makedirs(os.path.join(train_dir, 'labels'), exist_ok=True)
os.makedirs(os.path.join(val_dir, 'images'), exist_ok=True)
os.makedirs(os.path.join(val_dir, 'labels'), exist_ok=True)

# 获取源目录下所有文件名
img_filenames = os.listdir(src_img_dir)
label_filenames = os.listdir(src_label_dir)

# 乱序文件列表
random.shuffle(img_filenames)

# 计算训练集和验证集数量
num_images = len(img_filenames)
num_train = int(0.8 * num_images)
num_val = num_images - num_train

# 分割数据
train_images = img_filenames[:num_train]
val_images = img_filenames[num_train:]

for filename in train_images:
    # 检查文件是否为.jpg或.png图片
    if filename.lower().endswith(('.jpg', '.png','.tif','jpeg','.webp')):
        src_img_path = os.path.join(src_img_dir, filename)
        dst_img_path = os.path.join(train_dir, 'images', filename)

        base_name, ext = os.path.splitext(filename)
        label_filename = base_name + '.txt'
        src_label_path = os.path.join(src_label_dir, label_filename)
        dst_label_path = os.path.join(train_dir, 'labels', label_filename)

        # 检查源文件是否存在
        if os.path.exists(src_img_path) and os.path.exists(src_label_path):
            shutil.move(src_img_path, dst_img_path)
            shutil.move(src_label_path, dst_label_path)

for filename in val_images:
    # 检查文件是否为.jpg或.png图片
    if filename.lower().endswith(('.jpg', '.png','.tif','jpeg','.webp')):
        src_img_path = os.path.join(src_img_dir, filename)
        dst_img_path = os.path.join(val_dir, 'images', filename)

        base_name, ext = os.path.splitext(filename)
        label_filename = base_name + '.txt'
        src_label_path = os.path.join(src_label_dir, label_filename)
        dst_label_path = os.path.join(val_dir, 'labels', label_filename)

        # 检查源文件是否存在
        if os.path.exists(src_img_path) and os.path.exists(src_label_path):
            shutil.move(src_img_path, dst_img_path)
            shutil.move(src_label_path, dst_label_path)
print("提取完毕")
                    "vy": float(vy), 
                    "vz": float(vz),
                    "timestamp": time.time()
                }
        except Exception as e:
            print(f"解析响应错误: {e}")
        return None
    
    def run(self):
        """速度读取进程主函数"""
        try:
            # 打开串口
            self.ser = serial.Serial(
                port=SERIAL_CONFIG['port'],
                baudrate=SERIAL_CONFIG['baudrate'],
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=SERIAL_CONFIG['timeout']
            )
            print(f"速度读取进程启动，串口: {self.ser.port}")
            
            query_cmd = "$Q*51\r\n"
            
            while not self.stop_event.is_set():
                try:
                    # 清空缓冲区
                    self.ser.flushInput()
                    self.ser.flushOutput()
                    
                    # 发送查询命令
                    self.ser.write(query_cmd.encode("ascii"))
                    
                    # 等待响应
                    time.sleep(0.1)
                    
                    # 读取响应
                    response = self.ser.read(200)
                    
                    if response:
                        try:
                            decoded = response.decode("ascii")
                            speed_data = self.parse_response(decoded.strip())
                            
                            if speed_data:
                                # 将速度数据放入队列
                                self.speed_queue.put(speed_data)
                                print(f"[速度读取] vx={speed_data['vx']:.2f}, vy={speed_data['vy']:.2f}, vz={speed_data['vz']:.2f}")
                            
                        except UnicodeDecodeError as e:
                            print(f"[速度读取] 解码错误: {e}")
                    
                    time.sleep(0.1)  # 读取间隔
                    
                except Exception as e:
                    print(f"[速度读取] 读取错误: {e}")
                    time.sleep(0.5)
                    
        except Exception as e:
            print(f"[速度读取] 串口初始化错误: {e}")
        finally:
            if self.ser and self.ser.is_open:
                self.ser.close()
            print("[速度读取] 进程结束")

def speed_reader_process(speed_queue, stop_event):
    """速度读取进程入口函数"""
    reader = SpeedReader(speed_queue, stop_event)
    reader.run()

def main():
    """测试主函数"""
    print("开始测试速度读取进程...")
    
    # 创建进程间通信对象
    speed_queue = Queue()
    stop_event = multiprocessing.Event()
    
    # 启动速度读取进程
    speed_process = Process(
        target=speed_reader_process,
        args=(speed_queue, stop_event)
    )
    speed_process.daemon = True
    speed_process.start()
    
    print("速度读取进程已启动，按 Ctrl+C 退出...")
    
    try:
        # 主进程读取速度数据
        while True:
            try:
                if not speed_queue.empty():
                    speed_data = speed_queue.get_nowait()
                    print(f"[主进程] 收到速度数据: vx={speed_data['vx']:.2f}, vy={speed_data['vy']:.2f}, vz={speed_data['vz']:.2f}")
                time.sleep(0.1)
            except:
                pass
                
    except KeyboardInterrupt:
        print("\n用户中断，正在停止...")
    finally:
        # 停止速度读取进程
        stop_event.set()
        speed_process.join(timeout=2)
        if speed_process.is_alive():
            speed_process.terminate()
        print("测试结束")

if __name__ == "__main__":
    main()

