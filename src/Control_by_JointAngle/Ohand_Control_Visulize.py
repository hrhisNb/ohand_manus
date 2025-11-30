
import numpy as np
from read_data_fromManus import *   
import math
from serial.tools import list_ports
import os
import sys
import json
output_stream = sys.stdout
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
from OHandSerialAPI import HAND_RESP_SUCCESS, HAND_PROTOCOL_UART, OHandSerialAPI
# from Pyqtgraph_src import *
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
from collections import deque

from interface.uart_interface import *

class TimeAxisItem(pg.AxisItem):
    """Internal timestamp for x-axis"""
    def __init__(self, *args, **kwargs):
        super(TimeAxisItem, self).__init__(*args, **kwargs)

    def tickStrings(self, values, scale, spacing):
        """Function overloading the weak default version to provide timestamp"""
        return [time.strftime("%H:%M:%S", time.localtime(value/1000)) for value in values]

class RealTimeApp(QtWidgets.QMainWindow):
    def __init__(self, glove_reader, ohand_control, parent=None):
        super(RealTimeApp, self).__init__(parent)
        
        self.glove_reader = glove_reader
        self.ohand_control = ohand_control
        self.start_timestamp = int(time.time()*1000)

        #### Create Gui Elements ###########
        self.mainbox = QtWidgets.QWidget()
        self.setCentralWidget(self.mainbox)
        self.mainbox.setLayout(QtWidgets.QVBoxLayout())

        self.canvas = pg.GraphicsLayoutWidget(show=True, size=(600,300))
        self.mainbox.layout().addWidget(self.canvas)

        self.label = QtWidgets.QLabel()
        self.mainbox.layout().addWidget(self.label)

        # line plot
        self.cpuplot = self.canvas.addPlot(title="手指控制量", axisItems={'bottom': TimeAxisItem(orientation='bottom')})
        self.p1 = self.cpuplot.plot(pen='y')

        #### Set Data  #####################
        self.TIME = deque([], 50)
        self.data1 = deque([], 50)

        self.counter = 0
        self.fps = 0.
        self.lastupdate = time.time()

        #### Start  #####################
        self._update()

    def _update(self):
        # 读取手套数据
        Msg = self.glove_reader.read_data_and_send()
        if Msg:
            Angle_data = self.ohand_control.get_glove_data(Msg)
            # 获取控制量
            control_input = self.ohand_control.Ohand_Control_finger("index")
            
            # 更新图表数据
            self.TIME.append(int(time.time()*1000))
            self.data1.append(control_input)

            # 转换为numpy数组
            self.time = np.array(self.TIME)
            self.Data1 = np.array(self.data1)

            # 更新图表
            self.p1.setData(self.time, self.Data1)

        # 计算并显示帧率
        now = time.time()
        dt = (now - self.lastupdate)
        if dt <= 0:
            dt = 0.000000000001
        fps2 = 1.0 / dt
        self.lastupdate = now
        self.fps = self.fps * 0.9 + fps2 * 0.1
        tx = 'Mean Frame Rate:  {fps:.3f} FPS'.format(fps=self.fps)
        self.label.setText(tx)
        
        # 设置下一次更新
        QtCore.QTimer.singleShot(50, self._update)  # 20Hz 更新频率
        self.counter += 1

class Ohand_Controller():
    def __init__(self):
        # 初始化各个手指个关节的角度值
        self.Finger_Angle_data = {}
        self.creat_angle_data()
        
        # Ohand初始化
        self.Init_Ohand()

        # Manus数据校正
        # 校准文件路径
        self.calibration_file = "src/Control_by_JointAngle/calibration_data.json"
        self.calib_running = False
        self.calib_cnt = 0
        self.calibrated = [False, False]
        if self.load_calibration():
            print("成功加载之前的校准结果")
        else:
            print("未找到校准文件，使用默认映射")
            self.Manus_Mapping = {
                "thumb":  [0,40],
                "index":  [0,90],
                "middle": [0,90],
                "ring":   [0,90],
                "pinky":  [0,90],
                "root":   [-40,30]
            }

        # 创建各个手指各个关节角度值
    def creat_angle_data(self):
        # 定义手指配置
        self.finger_config = {
            "thumb": "thumb",
            "index": "other", "middle": "other", "ring": "other", "pinky": "other" 
        }
        # 关节名称映射
        self.joint_names = {
            "thumb": ["cmc_spread", "cmc_stretch", "mcp_stretch","ip_stretch"],
            "other": ["mcp_spread", "mcp_stretch", "pip_stretch", "dip_stretch"]
        }

        self.Finger_Angle_data = {
            finger_name: {joint_name : 0. for joint_name in self.joint_names[kind]}
            for finger_name, kind in self.finger_config.items()
        }

        return self.Finger_Angle_data

    # 读取角度信息
    def get_glove_data(self,Msg):
        try:
            if len(Msg) != 20:
                print("Data length incorrect!")
                return
            else:
                data_index = 0
                self.finger_order = ["thumb", "index", "middle", "ring", "pinky"]
                for finger_name in self.finger_order:
                    finger_kind = self.finger_config[finger_name]
                    joint_names = self.joint_names[finger_kind]
                    for joint_name in joint_names:
                        if data_index < len(Msg):
                            self.Finger_Angle_data[finger_name][joint_name] = Msg[data_index]
                            data_index += 1
                return self.Finger_Angle_data
        except KeyboardInterrupt as e:
            print(e)
            raise e
        except Exception as e:
            return []  # 返回空列表而不是None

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
    # 根据权重计算控制角度
    def Calculate_Control_byWeight(self, finger_name):
        if finger_name == "root":
            angle = 1.5 * self.Finger_Angle_data["thumb"]["cmc_spread"] - 0.5 * self.Finger_Angle_data["thumb"]["cmc_stretch"]
        elif finger_name == "thumb":
            angle = 1.2 * self.Finger_Angle_data["thumb"]["mcp_stretch"] + 0.3 * self.Finger_Angle_data["thumb"]["ip_stretch"]
        else:
            angle = 1 * self.Finger_Angle_data[finger_name]["mcp_stretch"] + 0.1 * self.Finger_Angle_data[finger_name]["pip_stretch"] + 0.1 * self.Finger_Angle_data[finger_name]["dip_stretch"]
        
        # self.update_Linear_Mapping(finger_name, angle)
        return angle
    # 更新线性映射的端点值域
    def update_Linear_Mapping(self, finger_name, angle):
        if angle < self.Manus_Mapping[finger_name][0]:
            self.Manus_Mapping[finger_name][0] = angle
        if angle > self.Manus_Mapping[finger_name][1]:
            self.Manus_Mapping[finger_name][1] = angle
    # 将屈伸角度换算到Ohand控制量
    def Manus_Ohand_Mapping(self, finger_name, angle):
        def linear_mapping(value, from_min, from_max, to_min, to_max):
            return (value - from_min) * (to_max - to_min) / (from_max - from_min) + to_min
        MIN_ANGLE = self.Manus_Mapping[finger_name][0]
        MAX_ANGLE = self.Manus_Mapping[finger_name][1]

        print(f"{finger_name} finger stretch angle: {angle:.2f} degrees")

        control_input = int(linear_mapping(angle, MIN_ANGLE, MAX_ANGLE, 0, 65535))
        if control_input <= 0:
            return 0
        elif control_input >= 65535:
            return 65535
        else:
            return control_input 
        
    # 控制Ohand
    def Ohand_Control_Pos(self):
        Ohand_fingerID = {
            "thumb": 0,
            "index": 1,
            "middle": 2,
            "ring": 3,
            "pinky": 4,
            "root": 5
        }

        # 只考虑屈伸运动，即mcp_stretch
        for finger_name,finger_id in Ohand_fingerID.items():
            if finger_name != "root":
                angle = self.Finger_Angle_data[finger_name]["mcp_stretch"]
            else:
                angle = self.Finger_Angle_data["thumb"]["cmc_spread"]
            control_input = self.Manus_Ohand_Mapping(finger_name, angle)
            # print(f"finger name: {finger_name}, angle: {angle}, finger id: {finger_id}")
            err = self.ohand_instance.HAND_SetFingerPos(self.ADDRESS_HAND, finger_id, control_input, 255, [])
            if err != HAND_RESP_SUCCESS:
                print(f"HAND_SetFingerPos returned error: {err}")

    def Ohand_Control_finger(self, finger_name):
        Ohand_fingerID = {
            "thumb": 0,
            "index": 1,
            "middle": 2,
            "ring": 3,
            "pinky": 4,
            "root": 5
        }
        angle = self.Calculate_Control_byWeight(finger_name)
        control_input = self.Manus_Ohand_Mapping(finger_name, angle)

        err = self.ohand_instance.HAND_SetFingerPos(self.ADDRESS_HAND, Ohand_fingerID[finger_name], control_input, 255, [])
        if err != HAND_RESP_SUCCESS:
                print(f"HAND_SetFingerPos returned error: {err}")
        
        return control_input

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
                difference = self.Manus_Mapping[finger_name][0] - self.Calculate_Control_byWeight(finger_name)
                estima = self.Manus_Mapping[finger_name][0] - alpha * difference

                self.Manus_Mapping[finger_name][0] = estima

                print(f"Finger: {finger_name} ——— Straight Date estimating: {estima}")
                
                # 判断迭代是否完成
                if abs(difference) < 0.01:
                    self.calibrated[0] = True
                    self.calib_cnt = 0
                    self.calib_running = False
            self.calib_cnt += 1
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
                difference = self.Manus_Mapping[finger_name][1] - self.Calculate_Control_byWeight(finger_name)
                estima = self.Manus_Mapping[finger_name][1] - alpha * difference

                self.Manus_Mapping[finger_name][1] = estima
                print(f"Finger: {finger_name} ——— Bent Date estimating: {estima}")

                # 判断迭代是否完成
                if abs(difference) < 0.01:
                    self.calibrated[1] = True
                    self.calib_cnt = 0
                    self.calib_running = False
                    # 校准完成，保存结果
                    if self.save_calibration():
                        print("校准完成并已保存！")
                    else:
                        print("校准完成但保存失败！")
            self.calib_cnt += 1
            if self.calib_cnt > Max_calib_cnt:
                self.calibrated[1] = True
                self.calib_cnt = 0
                self.calib_running = False
                # 校准完成，保存结果
                if self.save_calibration():
                    print("校准完成并已保存！")
                else:
                    print("校准完成但保存失败！")
    # 校准数据保存
    def save_calibration(self):
        """保存校准结果到文件"""
        try:
            calibration_data = {
                "Manus_Mapping": self.Manus_Mapping,
                "timestamp": time.time()  # 添加时间戳以便识别最新校准
            }
            with open(self.calibration_file, 'w') as f:
                json.dump(calibration_data, f, indent=4)
            print(f"校准结果已保存到: {self.calibration_file}")
            return True
        except Exception as e:
            print(f"保存校准结果失败: {e}")
            return False
    
    # 校准数据读取
    def load_calibration(self):
        """从文件加载校准结果"""
        try:
            if os.path.exists(self.calibration_file):
                with open(self.calibration_file, 'r') as f:
                    calibration_data = json.load(f)
                
                self.Manus_Mapping = calibration_data["Manus_Mapping"]
                print(f"加载校准结果成功，校准时间: {time.ctime(calibration_data.get('timestamp', 0))}")
                return True
            else:
                return False
        except Exception as e:
            print(f"加载校准结果失败: {e}")
            return False
    

def main():
    glove_reader = GloveReader()
    Ohand_control = Ohand_Controller()

    try:
        while True:
            print("\nStart Ohand and Manus Callibrating....:")
            print("[1]. Start Calibrating")
            print("[2]. Controlling")
            print("[3]. Load Calibration")
            choice = input("Print(1-3): ").strip()
            if choice == '1':
                while True:
                    Msg = glove_reader.read_data_and_send()
                    Angle_data = Ohand_control.get_glove_data(Msg)
                    if Ohand_control.calibrated != [True, True]:
                        Ohand_control.start_calibration()
                    else:
                        break

            elif choice == '2':
                if Ohand_control.calibrated != [True, True]:
                    print("还没有进行校准！")
                    continue
                
                # 创建并显示实时监控应用
                app = QtWidgets.QApplication(sys.argv)
                realtime_app = RealTimeApp(glove_reader, Ohand_control)
                realtime_app.setWindowTitle('手部数据实时监控')
                realtime_app.show() 
                
                # 运行应用
                app.exec_()
            elif choice == '3':
                if Ohand_control.load_calibration():
                    Ohand_control.calibrated = [True, True]
                    print("Calibrated data loaded successfully!")
                    print(Ohand_control.Manus_Mapping)
                else:
                    print("Calibrated data loaded Fails!")
            else:
                print("Invalid Choice!")
                sys.exit()
    except KeyboardInterrupt:
        print("Program terminated by user.")
    
if __name__ == "__main__":
    main()
    # main_()