from serial.tools import list_ports
import os
import sys
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
import numpy as np
from OHandSerialAPI import HAND_RESP_SUCCESS, HAND_PROTOCOL_UART, OHandSerialAPI
from interface.uart_interface import *



class ThumbTrajectory_Planner:
    def __init__(self, frequency=1.0, update_rate=50):
        """
        frequency: 画圈频率 (Hz), 1.0 表示 1秒画一圈
        update_rate: 控制频率 (Hz)
        """
        # 轨迹频率参数
        self.dt = 1.0 / update_rate
        self.omega = 2 * np.pi * frequency
        self.t = 0.0

        # 定义Ohand物理限位
        self.MIN_LIMIT = 0
        self.MAX_LIMIT = 65535

        # 收展自由度
        self.center_rot = 20000 
        self.amp_rot = 12000    # 摆动范围
        # 弯曲自由度
        self.center_flex = 32767
        self.amp_flex = 12000   # 摆动范围

        # [相位差]: 控制椭圆倾斜度
        self.phi = np.pi / 2

        #Ohand初始化
        self.Init_Ohand()
    
        # Ohand初始化
    def Init_Ohand(self):
        PORT_UART = 0
        PORT_CAN = 1
        # Modify PORT_TYPE to select the communication port
        PORT_TYPE = PORT_UART
        ADDRESS_MASTER = 0x01
        # Modify ADDRESS_HAND to select the hand ID
        self.ADDRESS_HAND = 0x02

        HAS_THUMB_ROOT_MOTOR = True
        NUM_FINGERS = 5
        self.THUMB_ROOT_ID = 5
        def find_comport(port_name):
            """
            Find available serial port automatically
            :param port_name: Characterization of the port description, such as "CH340"
            :return: Comport of device if successful, None otherwise
            """
            ports = list_ports.comports()
            for port in ports:
                if port_name in port.description:
                    return port.device
            return None
        
            interface_instance = None
        self.ohand_instance = None
        if PORT_TYPE == PORT_UART:
            interface_instance = Serial_Init(port_name=find_comport("CH340") or find_comport("Serial"), baudrate=115200)

        if interface_instance is None:
            print("Port init failed\n")
            return
        self.ohand_instance = OHandSerialAPI(interface_instance, HAND_PROTOCOL_UART, ADDRESS_MASTER,
                                           send_data_impl, recv_data_impl)

        self.ohand_instance.HAND_SetTimerFunction(get_milli_seconds_impl, delay_milli_seconds_impl)
        self.ohand_instance.HAND_SetCommandTimeOut(255)
        print(self.ohand_instance.get_private_data(), "\n")
    
    # 运动规划函数
    def get_next_step(self):
        """
        返回: (int, int) -> (rot_val, flex_val) 范围 0~65535
        """
        # 1. 计算浮点数轨迹 (使用 cos/sin 确保闭合)
        # Rot 使用 cos
        rot_float = self.center_rot + self.amp_rot * np.cos(self.omega * self.t)
        
        # Flex 使用 sin (加相位差)
        flex_float = self.center_flex + self.amp_flex * np.cos(self.omega * self.t + self.phi)
        
        # 2. 安全截断 (Clipping) - 关键步骤！
        # 必须限制在安全范围内，且必须在该数据类型的极值范围内
        rot_clamped = np.clip(rot_float, self.MIN_LIMIT, self.MAX_LIMIT)
        flex_clamped = np.clip(flex_float, self.MIN_LIMIT, self.MAX_LIMIT)
        
        # 3. 转换为整数
        output_rot = int(round(rot_clamped))
        output_flex = int(round(flex_clamped))
        
        # 4. 更新时间
        self.t += self.dt
        
        return output_rot, output_flex
    
    def run_trajectory(self, amp_rot = 12000, amp_flex = 12000, phi = np.pi / 2, duration_seconds=10):
        """
        运行轨迹规划器，控制大拇指运动
        duration_seconds: 运行时长 (秒)
        """
        self.amp_rot = amp_rot
        self.amp_flex = amp_flex
        self.phi = phi

        if self.ohand_instance is None:
            print("Ohand not initialized properly.")
            return
        
        num_steps = int(duration_seconds / self.dt)
        for step in range(num_steps):
            rot_val, flex_val = self.get_next_step()
            # 发送命令到Ohand
            result = self.ohand_instance.HAND_SetFingerPos(self.ADDRESS_HAND, 0, rot_val, 255, [])   # 大拇指弯曲
            if result != HAND_RESP_SUCCESS:
                print(f"HAND_SetFingerPos returned error: {result}")
            result = self.ohand_instance.HAND_SetFingerPos(self.ADDRESS_HAND, 5, flex_val, 255, [])  # 大拇指收展
            if result != HAND_RESP_SUCCESS:
                print(f"HAND_SetFingerPos returned error: {result}")

if __name__ == "__main__":
    planner = ThumbTrajectory_Planner(frequency=1, update_rate = 100)
    planner.run_trajectory(amp_rot = 20000, amp_flex = 20000,duration_seconds=20)