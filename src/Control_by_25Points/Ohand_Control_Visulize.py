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

    # 获取位姿信息
    def get_glove_data(self,Msg):
        try:
            if len(Msg) != 25:
                # print("Data length incorrect!")
                return
            else:
                self.Hand_Data = Msg
                hand_pos = []  
                hand_posNum = 25
                for i in range(0,hand_posNum):
                    hand_pos.append([Msg[i].position.x * self.glove_to_Ohand_mapping_scale, 
                                    -Msg[i].position.y * self.glove_to_Ohand_mapping_scale, 
                                    Msg[i].position.z * self.glove_to_Ohand_mapping_scale])
                # 更新球体位置到手的位置
                self.update_target_vis(hand_pos)
                self.update_joint_vectors(hand_pos,True)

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
    


def main():
    glove_reader = GloveReader()
    Ohand_control = Ohand_Controller()
    while True:
        Msg = glove_reader.read_data_and_send()
        Ohand_control.get_glove_data(Msg)

    
if __name__ == "__main__":
    main()
