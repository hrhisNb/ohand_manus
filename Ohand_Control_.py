import time
import threading

import math
import pybullet as p

import numpy as np

from read_data_fromManus import *
# print(read_data_fromManus.IP_ADDRESS)

glove_reader = GloveReader()

def Read_data_from_glove():
    Msg = glove_reader.read_data_and_send()
    return Msg
    
class Ohand_Manus_Callibrator():
    def __init__(self):
        self.calibration_data = {
            'straight': None,
            'bent': None
        }
        self.current_quat = None
        self.is_calibrated = False

        # 数据读取器
        # self.Data_Reader = GloveReader()
        self.Hand_Data = []
    def start_calibration(self):
        """启动终端校准流程"""
        print("=" * 50)
        print("OHand and Manus Calibration Process")
        print("=" * 50)
        
        # 启动数据读取线程
        self.running = True
        # data_thread = threading.Thread(target=Read_data_from_glove)
        # data_thread.daemon = True
        # data_thread.start()
        
        # 第一步：伸直校准
        print("\nSTEP 1/2 - Keep Finger Straight")
        print("Please keep your index finger fully STRAIGHT and stable.")
        input("If prepared, press [ENTER] start recording...")
        # 采集多个样本取平均
        straight_samples = []
        print("Data Recording...", end="")
        for i in range(50):  # 采集50个样本
            # print(i)
            # self._read_glove_data()
            # self.current_quat = glove_data[2].orientation  # 假设读取的是index finger的四元数
            # self.current_quat = glove_data.read_data_and_send()  # 假设读取的是index finger的四元数
            Msg = Read_data_from_glove()
            if len(Msg) != 25:
                print('!')
            else:
                self.current_quat = Msg[2].orientation # 假设读取的是index finger的四元数
            if self.current_quat:
                # 把Orientation四元数转换为普通列表
                straight_samples_list = self.current_quat.x, self.current_quat.y, self.current_quat.z, self.current_quat.w
                straight_samples.append(straight_samples_list)
            time.sleep(0.01)
            if i % 10 == 0:
                print(".", end="", flush=True)
        
        # 计算平均值
        if straight_samples:
            self.calibration_data['straight'] = np.mean(straight_samples, axis=0).tolist()
            print(f"Straight Date Has been recorded: {self.calibration_data['straight']}")
        else:
            print("\nERROR! Cant Read Glove Data!")
            return False
        
        # 第二步：弯曲校准
        print("\STEP 2/2 - Keep Finger Bent")
        print("Please keep your index finger fully BENT and stable.")
        input("If prepared, press [ENTER] start recording...")
        
        # 采集多个样本取平均
        bent_samples = []
        print("Data Recording...", end="")
        for i in range(50):
            # print(i)
            # self._read_glove_data()
            # self.current_quat = glove_data[2].orientation  # 假设读取的是index finger的四元数
            # self.current_quat = glove_data.read_data_and_send()[2].orientation # 假设读取的是index finger的四元数
            # self.current_quat = Read_data_from_glove()[2].orientation # 假设读取的是index finger的四元数
            Msg = Read_data_from_glove()
            if len(Msg) != 25:
                print('!')
            else:
                self.current_quat = Msg[2].orientation # 假设读取的是index finger的四元数
            if self.current_quat:
                # 把Orientation四元数转换为普通列表
                bent_samples_list = self.current_quat.x, self.current_quat.y, self.current_quat.z, self.current_quat.w
                bent_samples.append(bent_samples_list)
            time.sleep(0.01)
            if i % 10 == 0:
                print(".", end="", flush=True)
        
        # 计算平均值
        if bent_samples:
            self.calibration_data['bent'] = np.mean(bent_samples, axis=0).tolist()
            print(f"Straight Date Has been recorded: {self.calibration_data['bent']}")
        else:
            print("\nERROR! Cant Read Glove Data!")
            return False
        
        # 验证校准数据
        success = self._validate_calibration()
        if success:
            self.is_calibrated = True
        
        self.running = False
        return success
    
    def _validate_calibration(self):
        """验证校准数据的有效性"""
        straight = self.calibration_data['straight']
        bent = self.calibration_data['bent']
        
        # 计算两个四元数之间的角度差异
        dot_product = abs(sum(s * b for s, b in zip(straight, bent)))
        angle = 2 * math.acos(min(1.0, dot_product))

        print("=" * 50)
        print(f"\nValidate Calibrating...:")
        print(f"The difference between Bent and Straight: {math.degrees(angle):.1f}°")
        
        if angle < 0.1:  # 约5.7度
            print("Warning: Tiny Difference between two positions, calibration failed!")
            return False
        elif angle > 3.0:  # 约172度
            print("Warning: Huge Difference between two positions, calibration failed!")
            return False
        else:
            print("Correct! Valid Calibration Data!")
            return True
        
    def _read_glove_data(self):
        """模拟或实际读取手套数据的线程函数"""
        while self.running:
            print("Reading Glove Data...")
            # 这里替换为实际从Manus手套读取四元数的代码     
            Msg = self.Data_Reader.read_data_and_send()
            print(len(Msg))
            if len(Msg) != 25:
                continue
            else:
                self.current_quat = Msg[2].orientation  # 假设读取的是index finger的四元数
                time.sleep(0.01)
                return self.current_quat

class Ohand_Controller():
    def __init__(self):
        # Pybullet初始化
        p.connect(p.GUI)
        self.glove_to_Ohand_mapping_scale = 1

        p.setGravity(0, 0, 0)
        useRealTimeSimulation = 0
        p.setRealTimeSimulation(useRealTimeSimulation)
        self.create_target_vis()
        self.creat_joint_lines()

        # 校准参数 - 需要在手套伸直和完全弯曲时记录
        self.calibrator = Ohand_Manus_Callibrator()

        # geometry_msgs.msg.Quaternion(x=-0.202, y=-0.075, z=0.014, w=0.976)
        straight_quat = Quaternion(x=-0.202, y=-0.075, z=0.014, w=0.976)
        self.straight_quat = straight_quat # 手指伸直时的四元数
        # # geometry_msgs.msg.Quaternion(x=0.653, y=-0.082, z=0.08, w=0.749)
        bent_quat = Quaternion(x=0.653, y=-0.082, z=0.08, w=0.749)
        self.bent_quat = bent_quat      # 手指完全弯曲时的四元数

        self.min_control = 0
        self.max_control = 65536

        # 数据读取器
        # self.Data_Reader = GloveReader()
        self.Hand_Data = []
    # 将当前四元数转换为控制值
    def quat_to_control(self):
        if not self.calibrator.is_calibrated:
            print("错误: 请先进行校准!")
            return 0
        # 计算当前四元数与伸直和弯曲四元数的夹角
        current_quat = self.Hand_Data[2].orientation
        # 计算相对于伸直状态的旋转角度
        relative_quat = self.quat_difference(self.straight_quat, current_quat)
        # 将四元数转换为弯曲角度（弧度）
        bend_angle = self.quaternion_to_bend_angle(relative_quat)

        # print(bend_angle)
        print(f"The  Current bend_angle: {math.degrees(bend_angle):.1f}°")
        # 计算最大弯曲角度（校准用）
        max_bend_quat = self.quat_difference(self.straight_quat, self.bent_quat)
        max_bend_angle = self.quaternion_to_bend_angle(max_bend_quat)
        # print(f"The  Max bend_angle: {math.degrees(max_bend_angle):.1f}°")

    # 计算两个四元数之前的差异
    def quat_difference(self, q1, q2):
        q1_conj = Quaternion(x = q1.x, y = -q1.y, z = -q1.z,w = -q1.w) # 四元数共轭
        return self.quaternion_multiply(q2, q1_conj)
    
    # 四元数乘法
    def quaternion_multiply(self, q1, q2):
        """四元数乘法"""
        x1, y1, z1, w1 = q1.x, q1.y, q1.z, q1.w
        x2, y2, z2, w2 = q2.x, q2.y, q2.z, q2.w
        
        w = w1*w2 - x1*x2 - y1*y2 - z1*z2
        x = w1*x2 + x1*w2 + y1*z2 - z1*y2
        y = w1*y2 - x1*z2 + y1*w2 + z1*x2
        z = w1*z2 + x1*y2 - y1*x2 + z1*w2
        
        return Quaternion(x=x, y=y, z=z, w=w)
    
    # 将四元数转换为弯曲角度
    def quaternion_to_bend_angle(self, q):
        """
        将四元数转换为弯曲角度
        假设主要弯曲发生在X轴或Y轴（取决于手套坐标系）
        """
        # 方法1：使用四元数转换为欧拉角，取主要弯曲轴
        # 这里假设弯曲主要发生在绕X轴的旋转
        x, y, z, w = q.x, q.y, q.z, q.w
        
        # 计算绕X轴的旋转角度
        # 四元数转换为轴角表示，然后提取角度
        angle = 2 * math.acos(max(-1, min(1, w)))  # 确保在[-1,1]范围内
        
        # 如果需要考虑旋转方向，可以检查旋转轴
        if angle > math.pi:
            angle = 2 * math.pi - angle
        
        return angle
    
    # 获取位姿信息
    def get_glove_data(self,Msg):
        # 如果先调用Controller，再调用Controller中的Data_Reader，就会出现数据传输不稳定的问题，主要是数据个数会跳变
        # self.Hand_Data = self.Data_Reader.read_data_and_send()
        # Msg = self.Hand_Data
        try:
            if len(Msg) != 25:
                print("Data length incorrect!")
                return
            else:
                # print('-----------------------------------')
                # print(Msg[2].orientation)
                self.Hand_Data = Msg

                hand_pos = []  
                # 关键点的个数
                # 根据左右手不同需要对具体的Pos xyz进行取反
                hand_posNum = 25
                for i in range(0,hand_posNum):
                    hand_pos.append([Msg[i].position.x * self.glove_to_Ohand_mapping_scale, 
                                    -Msg[i].position.y * self.glove_to_Ohand_mapping_scale, 
                                    Msg[i].position.z * self.glove_to_Ohand_mapping_scale])
                # 更新球体位置到手的位置
                self.update_target_vis(hand_pos)
                self.update_joint_lines(hand_pos)
        except KeyboardInterrupt as e:
            raise e
        except Exception as e:
            # print(f"Error in get_glove_data: {e}")
            return []  # 返回空列表而不是None
  
    # 创建可视化窗口
    def create_target_vis(self):
        # load balls
        ball_radius = 0.01
        ball_shape = p.createCollisionShape(p.GEOM_SPHERE, radius=ball_radius)
        
        baseMass = 0.001
        basePosition = [0.25, 0.25, 0]

        self.ballMbt = []
        for i in range(0,25):
            self.ballMbt.append(p.createMultiBody(baseMass=baseMass, 
                                                  baseCollisionShapeIndex=ball_shape, 
                                                  basePosition=basePosition)) 
                                                # for base and finger tip joints    
            no_collision_group = 0
            no_collision_mask = 0
            p.setCollisionFilterGroupMask(self.ballMbt[i], -1, no_collision_group, no_collision_mask)
            if i==2 or i==3:p.changeVisualShape(self.ballMbt[i], -1, rgbaColor=[0, 1, 0, 1])
            else:p.changeVisualShape(self.ballMbt[i], -1, rgbaColor=[1, 0, 0, 1])
        # load lines 左手坐标系XYZ
        # Origin = [0, 0, 0]
        # X_array = [1, -1, 1]
        # p.addUserDebugLine(
        #     lineFromXYZ = Origin, 
        #     lineToXYZ = X_array, 
        #     lineColorRGB=[1, 1, 1],
        #     lineWidth=2)  # X axis in red
    # 更新可视化球体位置到手指位置
    def update_target_vis(self, hand_pos):
        for i in range(0,25):
            _, current_orientation = p.getBasePositionAndOrientation( self.ballMbt[i])  
            p.resetBasePositionAndOrientation(self.ballMbt[i], hand_pos[i], current_orientation)

    def creat_joint_lines(self):
        self.joint_pairs = [
            (2,3) # 食指Proximal to InterMediate
            # (0, 1),   # 手掌到第一个指节
            # (1, 2),   # 第一个指节到第二个指节
            # (2, 3),   # 第二个指节到第三个指节
            # (3, 4)    # 第三个指节到指尖
        ]
        pass

    def update_joint_lines(self, hand_pos):
        # 先移除之前的线段
        for line_id in self.line_ids:
            p.removeUserDebugItem(line_id)
        self.line_ids = []
        
        for start_idx, end_idx in self.joint_pairs:
            start_pos, _ = hand_pos[start_idx]
            end_pos, _ = hand_pos[end_idx]
            line_id = p.addUserDebugLine(
                lineFromXYZ=start_pos,
                lineToXYZ=end_pos,
                lineColorRGB=[1, 1, 1],
                lineWidth=2
            )
            self.line_ids.append(line_id)
        pass

    # 创建



def main():
    # glove_reader = GloveReader()
    Ohand_control = Ohand_Controller()
    # print("\nStart Ohand and Manus Callibrating....:")
    # print("[1]. Start Calibrating")
    # print("[2]. Exit")
        
    # choice = input("Print(1 or 2): ").strip()
        
    # if choice == '1':
    #     # 开始校准
    #     while True:
    #         Msg = glove_reader.read_data_and_send()
    #         success = Ohand_control.calibrator.start_calibration()
    #         if success:
    #             print("\n Callibrating Success!")
    #             break
    #         else:
    #             print("\n Callibrating Failure!")
    # elif choice == '4':
    #     print("Exit Programme.")
    # else:
    #     print("Invalid Choice!")


    while True:

        # Msg = Ohand_control.Data_Reader.read_data_and_send()
        Msg = Read_data_from_glove()
        # Msg = glove_reader.read_data_and_send()
        # print(len(Msg))
        Ohand_control.get_glove_data(Msg)
        # print(Msg[2].orientation)
        # Ohand_control.quat_to_control()
            

    
if __name__ == "__main__":
    main()
