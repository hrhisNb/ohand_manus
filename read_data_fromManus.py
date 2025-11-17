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
        context = zmq.Context()
        print("Connecting to SDK")
        self.socket = context.socket(zmq.PULL)  
        self.socket.setsockopt(zmq.CONFLATE, True)     
        self.socket.connect(IP_ADDRESS)       

        self.left_glove_sn = LEFT_GLOVE_SN
        self.right_glove_sn = RIGHT_GLOVE_SN

        self.i = 0
        self.j = 0
    
    def read_data_and_send(self):
        try:
            message = self.socket.recv()
            #receive the message from the socket
            message = message.decode('utf-8')
            # print("Received reply %s" % (message))
            data = message.split(",") 
            if data and len(data) == 176:
                # print(f"i = {self.i}")
                # self.i+=1
                Msg = self.parse_full_skeleton(data[0:176])
            else:
                # print(f"j = {self.j}")
                # self.j+=1
                # print(f"Unexpected data length: {len(data)}")
                # print(data)
                return []  # 返回空列表而不是None
            return Msg
        except KeyboardInterrupt as e:
            raise e
        except Exception as e:
            print(f"Error in read_data_and_send: {e}")
            return []  # 返回空列表而不是None
        

    def parse_full_skeleton(self, data):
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

        if data[0] == self.left_glove_sn:
            return skeleton_list

        elif data[0] == self.right_glove_sn:
            return skeleton_list
        else:
            print("Serial Number not found: " + str(data[0]))


def main(args=None):

    glove_reader = GloveReader()
    print('Glove Reader has Initted!')
    while True:
        Msg = glove_reader.read_data_and_send()
        # print(len(Msg))
        if(type(Msg) != list):
            print(type(Msg))
            print('Type error')

if __name__ == '__main__':
    main()
