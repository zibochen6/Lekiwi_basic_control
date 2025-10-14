import time
from Rosmaster_Lib import Rosmaster
from ipywidgets import interact
import ipywidgets as widgets
import math
from tracking_config import SPEED_CONFIG

class Controler:
    def __init__(self):
        self.bot = Rosmaster()
        self.bot.create_receive_threading()
        self.bot.set_auto_report_state(True, forever=False)
        self.bot.clear_auto_report_data()
        
    
    def cos_deg(self,angle_deg: float) -> float:
        """
        计算任意角度的余弦值。

        参数:
            angle_deg (float): 输入角度，单位为度

        返回:
            float: 余弦值
        """
        angle_rad = math.radians(angle_deg)  # 转换为弧度
        return math.cos(angle_rad)
    def kinematics_solver(self, vx, vy, w):
        '''
        运动学解算
        :param vx: x方向速度 前为正
        :param vy: y方向速度 左为正
        :param w: 旋转速度  逆时针为正
        :return: 电机速度 v0, v1,
        小车坐标系;vx,vy,w
        映射到三个轮子速度：
        v0 = vx * cos(30) - vy*cos(60) + L*w
        v1 = -vx * cos(30) - vy*cos(60) + w*L
        v2 = vx * 0 + vy + w*L
        '''
        L = 0.10
        omega = w

        v0 = vx * self.cos_deg(30) - vy * self.cos_deg(60) + L * omega
        v1 = -vx * self.cos_deg(30) - vy * self.cos_deg(60) + L * omega
        v2 = -(vx * 0 + vy + L * omega)

        # 应用最小速度限制
        if abs(v0) < 1 and abs(v0) > 0:
            v0 = 1 if v0 > 0 else -1
        if abs(v1) < 1 and abs(v1) > 0:
            v1 = 1 if v1 > 0 else -1
        if abs(v2) < 1 and abs(v2) > 0:
            v2 = 1 if v2 > 0 else -1

        # 应用最大速度限制
        max_speed = SPEED_CONFIG['max_output']
        min_speed = SPEED_CONFIG['min_output']

        v0 = max(min_speed, min(max_speed, v0))
        v1 = max(min_speed, min(max_speed, v1))
        v2 = max(min_speed, min(max_speed, v2))

        return v0, v1, v2
    
    def run_motor(self, v0, v1, v2):
        self.bot.set_motor(v0, v1, v2, 0)
    
    def stop(self):
        self.bot.set_motor(0, 0, 0, 0)
    
    def close(self):
        del self.bot




if __name__ == "__main__":
    car = Controler()
    # 运动学解算示例 (vx, vy, w)
    # 最小vx=39,最小vy=38
    vx = 0
    vy = 0
    w = 0

    v0, v1, v2 = car.kinematics_solver(vx, vy, w)
    print(v0, v1, v2)
    car.run_motor(v0, v1, v2)
    time.sleep(2)
    car.stop()