"""
PID参数调优工具
用于实时调整PID参数并观察控制效果
"""
import cv2
import numpy as np
import time
from tracking_config import *
from pid_controller import DualAxisPIDController
from move_control import SerialController, kinematics_solver


class PIDTuner:
    """PID参数调优器"""
    
    def __init__(self):
        """初始化调优器"""
        self.serial_controller = SerialController()
        
        # 创建PID控制器
        self.pid_controller = DualAxisPIDController(
            x_pid_params=PID_CONFIG['x_axis'],
            y_pid_params=PID_CONFIG['y_axis']
        )
        
        # 调优参数
        self.current_params = {
            'x_kp': PID_CONFIG['x_axis']['kp'],
            'x_ki': PID_CONFIG['x_axis']['ki'], 
            'x_kd': PID_CONFIG['x_axis']['kd'],
            'y_kp': PID_CONFIG['y_axis']['kp'],
            'y_ki': PID_CONFIG['y_axis']['ki'],
            'y_kd': PID_CONFIG['y_axis']['kd']
        }
        
        # 参数调整步长
        self.step_size = 0.05
        
        # 目标点
        self.target_x = 640
        self.target_y = 240
        
        # 当前目标位置（模拟）
        self.current_x = 640
        self.current_y = 240
        
        # 控制状态
        self.auto_mode = False
        self.control_active = False
        
        print("PID调优器初始化完成")
        print("按键说明:")
        print("  W/S: 调整Y轴目标位置")
        print("  A/D: 调整X轴目标位置") 
        print("  Q/E: 调整X轴Kp")
        print("  R/T: 调整X轴Ki")
        print("  F/G: 调整X轴Kd")
        print("  Z/X: 调整Y轴Kp")
        print("  C/V: 调整Y轴Ki")
        print("  B/N: 调整Y轴Kd")
        print("  Space: 切换自动/手动模式")
        print("  Enter: 重置PID")
        print("  ESC: 退出")
        
    def update_pid_params(self):
        """更新PID参数"""
        self.pid_controller.set_parameters('x', 
            kp=self.current_params['x_kp'],
            ki=self.current_params['x_ki'],
            kd=self.current_params['x_kd']
        )
        self.pid_controller.set_parameters('y',
            kp=self.current_params['y_kp'],
            ki=self.current_params['y_ki'], 
            kd=self.current_params['y_kd']
        )
        
    def simulate_target_movement(self):
        """模拟目标移动"""
        if self.auto_mode:
            # 简单的圆形运动
            t = time.time()
            radius = 100
            self.current_x = self.target_x + radius * np.cos(t * 0.5)
            self.current_y = self.target_y + radius * np.sin(t * 0.5)
        else:
            # 手动控制，目标位置由按键控制
            pass
            
    def draw_interface(self, img):
        """绘制调优界面"""
        height, width = img.shape[:2]
        
        # 绘制目标点
        cv2.circle(img, (int(self.target_x), int(self.target_y)), 8, (0, 0, 255), -1)
        cv2.circle(img, (int(self.target_x), int(self.target_y)), 15, (0, 0, 255), 2)
        
        # 绘制当前点
        cv2.circle(img, (int(self.current_x), int(self.current_y)), 5, (0, 255, 0), -1)
        
        # 绘制连线
        cv2.line(img, (int(self.target_x), int(self.target_y)), 
                (int(self.current_x), int(self.current_y)), (255, 255, 0), 2)
        
        # 显示参数信息
        y_offset = 30
        cv2.putText(img, f"X轴 PID: Kp={self.current_params['x_kp']:.3f} Ki={self.current_params['x_ki']:.3f} Kd={self.current_params['x_kd']:.3f}", 
                   (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        y_offset += 30
        cv2.putText(img, f"Y轴 PID: Kp={self.current_params['y_kp']:.3f} Ki={self.current_params['y_ki']:.3f} Kd={self.current_params['y_kd']:.3f}", 
                   (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        y_offset += 30
        
        # 显示误差
        error_x = self.current_x - self.target_x
        error_y = self.current_y - self.target_y
        cv2.putText(img, f"误差: X={error_x:.1f} Y={error_y:.1f}", 
                   (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        y_offset += 30
        
        # 显示控制输出
        if self.control_active:
            vx, vy = self.pid_controller.update(self.current_x, self.current_y)
            cv2.putText(img, f"控制输出: VX={vx:.2f} VY={vy:.2f}", 
                       (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            y_offset += 30
            
            # 显示运动方向
            direction = f"方向: {'前' if vx > 0 else '后' if vx < 0 else '停'}, {'右' if vy > 0 else '左' if vy < 0 else '中'}"
            cv2.putText(img, direction, (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            y_offset += 30
        
        # 显示模式
        mode_text = "自动模式" if self.auto_mode else "手动模式"
        cv2.putText(img, f"模式: {mode_text}", (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        y_offset += 30
        
        # 显示控制状态
        control_text = "控制: 激活" if self.control_active else "控制: 停止"
        cv2.putText(img, control_text, (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
    def handle_key(self, key):
        """处理按键输入"""
        if key == ord('w'):  # Y轴目标向上
            self.target_y = max(50, self.target_y - 10)
        elif key == ord('s'):  # Y轴目标向下
            self.target_y = min(430, self.target_y + 10)
        elif key == ord('a'):  # X轴目标向左
            self.target_x = max(50, self.target_x - 10)
        elif key == ord('d'):  # X轴目标向右
            self.target_x = min(590, self.target_x + 10)
            
        # X轴PID参数调整
        elif key == ord('q'):  # X轴Kp增加
            self.current_params['x_kp'] += self.step_size
        elif key == ord('e'):  # X轴Kp减少
            self.current_params['x_kp'] = max(0, self.current_params['x_kp'] - self.step_size)
        elif key == ord('r'):  # X轴Ki增加
            self.current_params['x_ki'] += self.step_size
        elif key == ord('t'):  # X轴Ki减少
            self.current_params['x_ki'] = max(0, self.current_params['x_ki'] - self.step_size)
        elif key == ord('f'):  # X轴Kd增加
            self.current_params['x_kd'] += self.step_size
        elif key == ord('g'):  # X轴Kd减少
            self.current_params['x_kd'] = max(0, self.current_params['x_kd'] - self.step_size)
            
        # Y轴PID参数调整
        elif key == ord('z'):  # Y轴Kp增加
            self.current_params['y_kp'] += self.step_size
        elif key == ord('x'):  # Y轴Kp减少
            self.current_params['y_kp'] = max(0, self.current_params['y_kp'] - self.step_size)
        elif key == ord('c'):  # Y轴Ki增加
            self.current_params['y_ki'] += self.step_size
        elif key == ord('v'):  # Y轴Ki减少
            self.current_params['y_ki'] = max(0, self.current_params['y_ki'] - self.step_size)
        elif key == ord('b'):  # Y轴Kd增加
            self.current_params['y_kd'] += self.step_size
        elif key == ord('n'):  # Y轴Kd减少
            self.current_params['y_kd'] = max(0, self.current_params['y_kd'] - self.step_size)
            
        elif key == ord(' '):  # 切换自动/手动模式
            self.auto_mode = not self.auto_mode
            print(f"切换到{'自动' if self.auto_mode else '手动'}模式")
            
        elif key == 13:  # Enter键，重置PID
            self.pid_controller.reset()
            print("PID控制器已重置")
            
        elif key == ord('1'):  # 启用控制
            self.control_active = True
            print("控制已启用")
        elif key == ord('0'):  # 禁用控制
            self.control_active = False
            self.serial_controller.stop()
            print("控制已禁用")
            
        # 更新PID参数
        self.update_pid_params()
        
    def run(self):
        """运行调优器"""
        # 创建黑色背景
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        
        print("开始PID参数调优...")
        
        try:
            while True:
                # 模拟目标移动
                self.simulate_target_movement()
                
                # 更新目标点
                self.pid_controller.set_target(self.target_x, self.target_y)
                
                # 如果控制激活，计算控制输出
                if self.control_active:
                    vx, vy = self.pid_controller.update(self.current_x, self.current_y)
                    w = 0.0
                    v0, v1, v2 = kinematics_solver(vx, vy, w)
                    self.serial_controller.send_command(v0, v1, v2)
                else:
                    self.serial_controller.stop()
                
                # 绘制界面
                self.draw_interface(img)
                
                # 显示图像
                cv2.imshow("PID Tuner", img)
                
                # 处理按键
                key = cv2.waitKey(30) & 0xFF
                if key == 27:  # ESC键退出
                    break
                elif key != 255:  # 有按键按下
                    self.handle_key(key)
                    
        except KeyboardInterrupt:
            print("用户中断")
        finally:
            self.serial_controller.stop()
            self.serial_controller.close()
            cv2.destroyAllWindows()
            print("调优器已关闭")


if __name__ == "__main__":
    tuner = PIDTuner()
    tuner.run()
