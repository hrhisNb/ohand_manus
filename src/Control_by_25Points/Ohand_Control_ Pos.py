import math
import pybullet as p

import numpy as np

from read_data_fromManus import *    
from Geo_base import *

from serial.tools import list_ports
import os
import sys
output_stream = sys.stdout
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from src.Control_by_25Points.OHandSerialAPI import HAND_RESP_SUCCESS, HAND_PROTOCOL_UART, OHandSerialAPI

from interface.uart_interface import *

class Ohand_Controller():
    def __init__(self):
        # 初始化线段列表
        self.line_ids = []

        # 初始化各个手指的屈伸平面\关节向量   
        self.finger_stretch_plane = {}
        self.finger_joint_vetor = {}
        self.min_control = 0
        self.max_control = 65536
        self.creat_joint_vectors()
        self.finger_stretch_data = {}
        # 记录Manus手套数据点位索引,便于后续调用
        self.finger_data_Manus_index = {   
            "wrist": 0,
            "thumb": {
                "Meta":21,
                "Prox":22,
                "Dist":23,
                "Tip":24
            },
            "index": {
                "Meta":1,
                "Prox":2,
                "Inter":3,
                "Dist":4,
                "Tip":5
            },
            "middle": {
                "Meta":6,
                "Prox":7,
                "Inter":8,
                "Dist":9,
                "Tip":10
            },
            "pinky": {
                "Meta":11,
                "Prox":12,
                "Inter":13,
                "Dist":14,
                "Tip":15
            },
            "ring": {
                "Meta":16,
                "Prox":17,
                "Inter":18,
                "Dist":19,
                "Tip":20
            }
        }
        self.Point_Index = self.finger_data_Manus_index

        # Pybullet初始化
        p.connect(p.GUI)
        self.glove_to_Ohand_mapping_scale = 1
        p.setGravity(0, 0, 0)
        useRealTimeSimulation = 0
        p.setRealTimeSimulation(useRealTimeSimulation)
        self.create_target_vis()

        # Ohand初始化
        self.Init_Ohand()

        # Manus数据校正
        self.calibrated = [False, False]
        self.calib_running = False
        self.calib_cnt = 0
        self.Manus_Mapping = {
            "thumb":  [0,90],
            "index":  [0,90],
            "middle": [0,90],
            "ring":   [0,90],
            "pinky":  [0,90]
        }
    # 获取位姿信息
    def get_glove_data(self,Msg):
        # 如果先调用Controller，再调用Controller中的Data_Reader，就会出现数据传输不稳定的问题，主要是数据个数会跳变
        # self.Hand_Data = self.Data_Reader.read_data_and_send()
        # Msg = self.Hand_Data
        try:
            if len(Msg) != 25:
                # print("Data length incorrect!")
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
                self.update_joint_vectors(hand_pos,True)
                self.creat_finger_planes(hand_pos)
                self.Calculate_Ohand_Angle()
                # print('-'*50)
        except KeyboardInterrupt as e:
            print(e)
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
            if i== self.Point_Index["thumb"]["Tip"] or i==3:p.changeVisualShape(self.ballMbt[i], -1, rgbaColor=[0, 1, 0, 1])
            else:p.changeVisualShape(self.ballMbt[i], -1, rgbaColor=[1, 0, 0, 1])
    # 更新可视化球体位置到手指位置
    def update_target_vis(self, hand_pos):
        for i in range(0,25):
            _, current_orientation = p.getBasePositionAndOrientation( self.ballMbt[i])  
            p.resetBasePositionAndOrientation(self.ballMbt[i], hand_pos[i], current_orientation)
    # 创建关节向量
    def creat_joint_vectors(self):
        # 定义手指配置
        finger_config = {
            "thumb": 3,  # 3个关节
            "index": 4, "middle": 4, "ring": 4, "pinky": 4  # 4个关节
        }
        # 关节名称映射
        joint_names = {
            3: ["Meta_Prox", "Prox_Dist", "Dist_Tip"],
            4: ["Meta_Prox", "Prox_Inter", "Inter_Dist", "Dist_Tip"]
        }
        self.finger_joint_vector = {
            finger: {name: np.zeros(3) for name in joint_names[count]}
            for finger, count in finger_config.items()
        }
        # 初始化线段ID列表
        self.line_ids = []
    # 可视化关节向量
    def visualize_joint_vectors(self):
        # 初始化线段ID（仅在第一次调用时）
        if not hasattr(self, 'line_ids_initialized') or not self.line_ids_initialized:
            self.line_ids = []
            self.line_ids_initialized = True
            
            # 预先创建所有线段（但不可见）
            joint_templates = {
            "thumb": [("Meta", "Prox"), ("Prox", "Dist"), ("Dist", "Tip")],
            "other": [("Meta", "Prox"), ("Prox", "Inter"), ("Inter", "Dist"), ("Dist", "Tip")]
            }      
            for finger_name in self.finger_joint_vector.keys():
                connections = joint_templates["thumb"] if finger_name == "thumb" else joint_templates["other"]
                for start_joint, end_joint in connections:
                    # 创建不可见线段
                    line_id = p.addUserDebugLine(
                        lineFromXYZ=[0, 0, 0],
                        lineToXYZ=[1, 1, 1],
                        lineColorRGB=[1, 1, 1],
                        lineWidth=2,
                        lifeTime=0  # 永久存在
                    )
                    self.line_ids.append((finger_name, start_joint, end_joint, line_id))
    # 更新关节向量
    def update_joint_vectors(self, hand_pos, visualize=True):
        if visualize:
            self.visualize_joint_vectors()
        line_index = 0
        # 定义要连接的关节对,每根手指目前只需要从Meta到Prox的向量与从Prox到Inter的向量
        joint_templates = {
        "thumb": [("Meta", "Prox"), ("Prox", "Dist"), ("Dist", "Tip")],
        "other": [("Meta", "Prox"), ("Prox", "Inter"), ("Inter", "Dist"), ("Dist", "Tip")]
        }
        for finger_name in self.finger_joint_vector.keys():
            connections = joint_templates["thumb"] if finger_name == "thumb" else joint_templates["other"]
            for start_joint, end_joint in connections:
                # 获取关节点的索引
                start_idx = self.finger_data_Manus_index[finger_name][start_joint]
                end_idx = self.finger_data_Manus_index[finger_name][end_joint]
                # 计算向量
                start_pos = hand_pos[start_idx]
                end_pos = hand_pos[end_idx]
                joint_vector = np.array(end_pos) - np.array(start_pos)
                # 更新到finger_joint_vector字典中
                vector_key = f"{start_joint}_{end_joint}"
                self.finger_joint_vector[finger_name][vector_key] = joint_vector
                # 可视化线段
                if visualize:
                    if line_index < len(self.line_ids):
                        _, _, _, line_id = self.line_ids[line_index]
                        p.addUserDebugLine(
                            lineFromXYZ=start_pos,
                            lineToXYZ=end_pos,
                            lineColorRGB=[1, 1, 1],
                            lineWidth=4,
                            replaceItemUniqueId=line_id  # 关键：替换现有线段
                        )
                    line_index += 1             
    # 获取每根手指的屈伸角度
    def Calculate_Ohand_Angle(self):
        self.finger_stretch_data = {
            finger_name:None
            for finger_name in self.finger_joint_vector.keys()
        }
        angle_Bias = {
            "thumb": 0,
            "index": 0,
            "middle": 0,
            "ring": 0,
            "pinky": 0
        }
        for finger_name in self.finger_stretch_data.keys():
            # 计算手指屈伸角度
            vec1 = self.finger_joint_vector[finger_name]["Meta_Prox"]
            vec2 = self.finger_joint_vector[finger_name]["Prox_Dist"] if finger_name == "thumb" else self.finger_joint_vector[finger_name]["Prox_Inter"]
            plane = self.finger_stretch_plane[finger_name]
            angle = math.degrees(Calculate_Vector_Angle(self, vec1, vec2, plane)) + angle_Bias[finger_name]
            self.finger_stretch_data[finger_name] = angle
            # print(f"{finger_name} finger stretch angle: {angle:.2f} degrees")
    # 创建手指屈伸平面
    def creat_finger_planes(self, hand_pos):
        # 食指手掌平面
        finger_palm_plane = {
            finger_name:None
            for finger_name in self.finger_joint_vector.keys()
        }
        for finger_name in finger_palm_plane.keys():
            # print(finger_name)
            Points_Index = [self.Point_Index["wrist"],
                            self.Point_Index[finger_name]["Meta"],
                            self.Point_Index[finger_name]["Prox"]]
            # print(Points_Index)
            finger_palm_plane[finger_name] = generate_plane_from_three_points(
                hand_pos[Points_Index[0]],
                hand_pos[Points_Index[1]],
                hand_pos[Points_Index[2]]
            )

        # 食指屈伸平面
        self.finger_stretch_plane = {
            finger_name:None
            for finger_name in self.finger_joint_vector.keys()
        }
        for finger_name in self.finger_stretch_plane.keys():
            plane = generate_perpendicular_plane(
                finger_palm_plane[finger_name],
                self.finger_joint_vector[finger_name]["Meta_Prox"]
            )
            A, B, C, D, normal_vector = plane
            self.finger_stretch_plane[finger_name] = plane

            A, B, C, D, normal_vector = plane
            # print(f"\n{finger_name}finger_stretch_plane: {A:.4f}x + {B:.4f}y + {C:.4f}z + {D:.4f} = 0")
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
        THUMB_ROOT_ID = 5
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
    # 将屈伸角度换算到Ohand
    def Manus_Ohand_Mapping(self, finger_name, angle):
        def linear_mapping(value, from_min, from_max, to_min, to_max):
            return (value - from_min) * (to_max - to_min) / (from_max - from_min) + to_min
        MIN_ANGLE = self.Manus_Mapping[finger_name][0]
        MAX_ANGLE = self.Manus_Mapping[finger_name][1]

        print(f"{finger_name} finger stretch angle: {angle:.2f} degrees")

        angle = linear_mapping(angle, MIN_ANGLE, MAX_ANGLE, 0, 65535)

        return int(angle)
        # if angle <= 0:
        #     return 0
        # elif angle >= 90:
        #     return 65535
        # else:
        #     return int((angle/90)*65535) 
    # 控制Ohand
    def Ohand_Control_Pos(self):
        Ohand_fingerID = {
            "thumb": 0,
            "index": 1,
            "middle": 2,
            "ring": 3,
            "pinky": 4
        }

        for finger_name,finger_id in Ohand_fingerID.items():
            angle = self.finger_stretch_data[finger_name]
            input = self.Manus_Ohand_Mapping(finger_name, angle)
            # print(f"finger name: {finger_name}, angle: {angle}, finger id: {finger_id}")
            err = self.ohand_instance.HAND_SetFingerPos(self.ADDRESS_HAND, finger_id, input, 255, [])
            if err != HAND_RESP_SUCCESS:
                print(f"HAND_SetFingerPos returned error: {err}")

    def Ohand_Control_finger(self, finger_name):
        Ohand_fingerID = {
            "thumb": 0,
            "index": 1,
            "middle": 2,
            "ring": 3,
            "pinky": 4
        }
        angle = self.finger_stretch_data[finger_name]
        if finger_name == "thumb": 
            if angle < -5:
                angle = abs(angle)
        input = self.Manus_Ohand_Mapping(finger_name, angle)
        err = self.ohand_instance.HAND_SetFingerPos(self.ADDRESS_HAND, Ohand_fingerID[finger_name], input, 255, [])
        if err != HAND_RESP_SUCCESS:
                print(f"HAND_SetFingerPos returned error: {err}")

    # Manus数据校正，采用迭代法
    def start_calibration(self, alpha = 0.1, Max_calib_cnt = 1000, ):
        if self.calibrated[0] == False:
            if self.calib_running == False:
                print("=" * 50)
                print("OHand and Manus Calibration Process")
                print("=" * 50)
                # 第一步：伸直校准
                print("\nSTEP 1/2 - Keep Finger Straight")
                print("Please keep your index finger fully STRAIGHT and stable.")
                input("If prepared, press [ENTER] start recording...")
                self.calib_running = True

            print(f"Iteration: {self.calib_cnt}")
            for finger_name in self.Manus_Mapping.keys():
                
                difference = (self.Manus_Mapping[finger_name][0] - self.finger_stretch_data[finger_name])
                estima = self.Manus_Mapping[finger_name][0] - alpha * difference
                self.Manus_Mapping[finger_name][0] = estima
                print(f"Finger: {finger_name} ——— Straight Date estimating: {estima}")
                self.calib_cnt += 1
                # 判断迭代是否完成
                if abs(difference) < 0.01:
                    self.calibrated[0] = True
                    self.calib_cnt = 0
                    self.calib_running = False
            if self.calib_cnt > Max_calib_cnt:
                self.calibrated[0] = True
                self.calib_cnt = 0
                self.calib_running = False
        elif self.calibrated[1] == False:
            if self.calib_running == False:
                print("\STEP 2/2 - Keep Finger Bent")
                print("Please keep your index finger fully BENT and stable.")
                input("If prepared, press [ENTER] start recording...")
                self.calib_running = True

            print(f"Iteration: {self.calib_cnt}")
            for finger_name in self.Manus_Mapping.keys():
                difference = (self.Manus_Mapping[finger_name][1] - self.finger_stretch_data[finger_name])
                estima = self.Manus_Mapping[finger_name][1] - alpha * difference
                self.Manus_Mapping[finger_name][1] = estima
                print(f"Finger: {finger_name} ——— Bent Date estimating: {estima}")
                self.calib_cnt += 1
                # 判断迭代是否完成
                if abs(difference) < 0.01:
                    self.calibrated[1] = True
                    self.calib_cnt = 0
                    self.calib_running = False
            if self.calib_cnt > Max_calib_cnt:
                self.calibrated[1] = True
                self.calib_cnt = 0
                self.calib_running = False




def main():
    glove_reader = GloveReader()
    Ohand_control = Ohand_Controller()
    try:
        print("\nStart Ohand and Manus Callibrating....:")
        print("[1]. Start Calibrating")
        print("[2]. Controlling")
        
        choice = input("Print(1 or 2): ").strip()
        while True:
            Msg = glove_reader.read_data_and_send()
            Ohand_control.get_glove_data(Msg)
            if choice == '1':
                # 开始校准
                if Ohand_control.calibrated != [True, True]:
                    Ohand_control.start_calibration()
                else:
                    print("[1]. ReStart Calibrating")
                    print("[2]. Controlling")
                    choice = input("Print(1 or 2): ").strip()
                    if choice == 1: Ohand_control.calibrated = [False, False]
                    else: input("Calibrate Finished, press [ENTER] start Controlling...")
            elif choice == '2':
                # input("Calibrate Finished, press [ENTER] start Controlling...")
                # Ohand_control.Ohand_Control_finger("thumb")
                # Ohand_control.Ohand_Control_Pos()
                pass

            else:
                print("Invalid Choice!")
                sys.exit()
        # while True:
        #     Msg = glove_reader.read_data_and_send()
        #     Ohand_control.get_glove_data(Msg)
        #     # if Ohand_control.calibrated != [True, True]:
        #     #     Ohand_control.start_calibration()
        #     # else:
        #         # print(f"Manus Mapping is{Ohand_control.Manus_Mapping}")
        #     Ohand_control.Ohand_Control_Pos()
        #         # Ohand_control.Ohand_Control_finger("thumb")
        #         # Ohand_control.Ohand_Control_finger("index")
        #         # Ohand_control.Ohand_Control_finger("middle")
    except KeyboardInterrupt:
        print("Program terminated by user.")
    
if __name__ == "__main__":
    main()
