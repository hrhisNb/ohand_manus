import mujoco
import mujoco.viewer

import pybullet as p

import numpy as np

from read_data_fromManus import *
# print(read_data_fromManus.IP_ADDRESS)

def run_viewer(model, data):
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()

class Ohand_Controller():
    def __init__(self,isView = False):
        p.connect(p.GUI)
        self.glove_to_Ohand_mapping_scale = 1

        p.setGravity(0, 0, 0)
        useRealTimeSimulation = 0
        p.setRealTimeSimulation(useRealTimeSimulation)
        self.create_target_vis()
    
    # 获取位姿信息
    def get_glove_data(self, Msg):
        print('-----------------------------------')
        print(Msg[2].orientation)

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

    
    def Compute_IK(self,hand_pos):
        pass
    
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
            if i!=2:p.changeVisualShape(self.ballMbt[i], -1, rgbaColor=[1, 0, 0, 1])
            else:p.changeVisualShape(self.ballMbt[i], -1, rgbaColor=[0, 1, 0, 1])

    # 更新可视化球体位置到手指位置
    def update_target_vis(self, hand_pos):
        for i in range(0,25):
            _, current_orientation = p.getBasePositionAndOrientation( self.ballMbt[i])  
            p.resetBasePositionAndOrientation(self.ballMbt[i], hand_pos[i], current_orientation)

def main():
    glove_reader = GloveReader()
    Ohand_control = Ohand_Controller(isView=False)
    print('Glove Reader has Initted!')
    while True:
        message = glove_reader.socket.recv()
        #receive the message from the socket
        message = message.decode('utf-8')
        # print("Received reply %s" % (message))
        data = message.split(",") 
        if data is not None:
            try:
                #If joint level data
                if len(data) == 40:
                    stater_msg = JointState()
                    stater_msg.position = list(map(float,data[0:20]))
                    # glove_reader.pub_left.publish(stater_msg)
                    stater_msg.position = list(map(float,data[20:40]))
                    # glove_reader.pub_right.publish(stater_msg)
                #If full skeleton data two hands
                elif len(data) == 352:
                    glove_reader.parse_full_skeleton_and_send(data[0:176])
                    glove_reader.parse_full_skeleton_and_send(data[176:352])
                    # glove_reader.parse_short_skeleton_and_send(data[0:176])
                    # glove_reader.parse_short_skeleton_and_send(data[176:352])
                #If full skeleton data one hand
                elif len(data) == 176:
                    glove_reader.parse_full_skeleton_and_send(data[0:176])
                    # glove_reader.parse_short_skeleton_and_send(data[0:176])
                    Msg = glove_reader.parse_full_skeleton_and_send(data[0:176])
                
                    Ohand_control.get_glove_data(Msg)

            except KeyboardInterrupt as e:
                return
            except Exception as e:
                print(e)
                pass
        # print("Received reply %s" % (data))
        # print(len(data))
        # glove_reader.parse_full_skeleton_and_send(data)

        # print(len(Msg))
            

    
if __name__ == "__main__":
    main()
