import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, Point, Pose, Quaternion
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
import zmq

IP_ADDRESS = "tcp://localhost:8000"
LEFT_GLOVE_SN =  "cffa1e41"
RIGHT_GLOVE_SN = "20b462a8"

print('Import Successfuly!')

class GloveReader():
    def __init__(self):
        # super().__init__('glove_reader')
        #Connect to Server
        context = zmq.Context()
        print("Connecting to SDK")
        self.socket = context.socket(zmq.PULL)  
        self.socket.setsockopt(zmq.CONFLATE, True)     
        self.socket.connect(IP_ADDRESS)       
        # self.pub_left = self.create_publisher(JointState, "/glove/l_joints", 10)
        # self.pub_right = self.create_publisher(JointState, "/glove/r_joints", 10)

        # self.pub_skeleton_right_full = self.create_publisher(PoseArray, '/glove/r_full', 1)
        # self.pub_skeleton_left_full = self.create_publisher(PoseArray, '/glove/l_full', 1)

        # self.pub_skeleton_right_short = self.create_publisher(PoseArray, '/glove/r_short', 1)
        # self.pub_skeleton_left_short = self.create_publisher(PoseArray, '/glove/l_short', 1)
        #replace with your gloves (all lowercase letters)
        self.left_glove_sn = LEFT_GLOVE_SN
        self.right_glove_sn = RIGHT_GLOVE_SN

    def parse_full_skeleton_and_send(self, data):
        skeleton_list = []
        # 遍历25个点
        for i in range(0,25):
            #the first ID is right or left glove don't forget
            position = Point(x=float(data[1 + i*7]), 
                             y=float(data[2 + i*7]), 
                             z=float(data[3 + i*7])) 
            orientation = Quaternion(x=float(data[4 + i*7]), 
                                     y=float(data[5 + i*7]), 
                                     z=float(data[6 + i*7]), 
                                     w=float(data[7 + i*7]))
            pose = Pose(position=position, orientation=orientation)
            skeleton_list.append(pose)

        output_array_msg = PoseArray()
        output_array_msg.poses = skeleton_list
        if data[0] == self.left_glove_sn:
            # print("Left Glove Skeleton Data")
            # print(list(map(float,data[1:])))
            # print('-----------------------------------')
            return skeleton_list
            return output_array_msg
            return(list(map(float,data[1:])))
        elif data[0] == self.right_glove_sn:
            # print("Right Glove Skeleton Data")
            # print(list(map(float,data[1:])))
            # print('-----------------------------------')
            # print(skeleton_list)
            return skeleton_list
            return(list(map(float,data[1:])))
        else:
            print("Serial Number not found: " + str(data[0]))

class Ohand_IK():
    def __init__(self):
        pass
    def get_glove_data(self, pose):
        #gets the data converts it and then computes IK and visualizes
        poses = pose.poses
        hand_pos = []  
        for i in range(0,10):
            hand_pos.append([poses[i].position.x * self.glove_to_leap_mapping_scale * 1.15, poses[i].position.y * self.glove_to_leap_mapping_scale, -poses[i].position.z * self.glove_to_leap_mapping_scale])
        # hand_pos[2][0] = hand_pos[2][0] - 0.02  this isn't great because they won't oppose properly
        # hand_pos[3][0] = hand_pos[3][0] - 0.02    
        # hand_pos[6][0] = hand_pos[6][0] + 0.02
        # hand_pos[7][0] = hand_pos[7][0] + 0.02
        #hand_pos[2][1] = hand_pos[2][1] + 0.002
        hand_pos[4][1] = hand_pos[4][1] + 0.002
        hand_pos[6][1] = hand_pos[6][1] + 0.002
        self.compute_IK(hand_pos)
        self.update_target_vis(hand_pos)

def main(args=None):
    glove_reader = GloveReader()
    print('Glove Reader has Initted!')
    while True:
        message = glove_reader.socket.recv()
        #receive the message from the socket
        message = message.decode('utf-8')
        # print("Received reply %s" % (message))
        data = message.split(",") 
        if data is not None:
            # print(len(data))
            # print(data)
            # return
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
            except KeyboardInterrupt as e:
                return
            except Exception as e:
                print(e)
                pass
        # print("Received reply %s" % (data))
        # print(len(data))
        # glove_reader.parse_full_skeleton_and_send(data)

        print(len(Msg))

if __name__ == '__main__':
    main()
