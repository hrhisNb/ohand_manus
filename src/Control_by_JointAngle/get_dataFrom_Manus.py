import zmq
import time
from collections import defaultdict

left_glove_sn = "cffa1e41"
right_glove_sn = "20b462a8"

context = zmq.Context()
print("Connecting to SDK")
socket = context.socket(zmq.PULL)
socket.setsockopt(zmq.CONFLATE, True)     
socket.connect("tcp://localhost:8000")

# 添加频率统计变量
data_states = defaultdict(list)  # 存储每种数据长度的接收时间戳
start_time = time.time()
last_print_time = start_time
print_interval = 5  # 每5秒打印一次频率统计

def parse_joint_data(data):
    """只处理关节级数据"""
    print("Left Glove Joint-level Ergonomics Data:")
    print(list(map(float,data[0:20])))
    print("Right Glove Joint-level Ergonomics Data:")
    print(list(map(float,data[20:40])))
    print("-"*50)
while True:
    #wait for message
    message = socket.recv()
    current_time = time.time()

    #receive the message from the socket
    message = message.decode('utf-8')
    data = message.split(",")   
    data_length = len(data)
    # 记录数据接收时间
    data_states[data_length].append(current_time)

    # 只处理关节数据 (40个元素)
    if len(data) == 40:
        parse_joint_data(data)
        pass
    # 忽略其他类型的数据
    else:
        # 可选：显示跳过的数据信息
        print(f"Skipped data packet with length: {len(data)}")
        pass

    # 定期打印频率统计
    # if current_time - last_print_time >= print_interval:
    #     print(f"\n=== 数据频率统计 (运行时间: {current_time - start_time:.1f}秒) ===")
        
    #     total_packets = sum(len(times) for times in data_states.values())
    #     print(f"总数据包数: {total_packets}")
        
    #     for length, times in sorted(data_states.items()):
    #         if times:
    #             # 计算频率
    #             time_span = times[-1] - times[0] if len(times) > 1 else 1.0
    #             frequency = len(times) / time_span if time_span > 0 else len(times)
                
    #             # 数据类型识别
    #             data_type = "未知"
    #             if length == 40:
    #                 data_type = "关节数据 (处理中)"
    #             elif length == 176:
    #                 data_type = "单手骨骼数据 (已跳过)"
    #             elif length == 352:
    #                 data_type = "双手骨骼数据 (已跳过)"
                
    #             print(f"长度 {length:3d}: {data_type:20} | 频率: {frequency:6.1f} Hz | 包数: {len(times):4d}")
        
    #     print("=" * 60)
    #     last_print_time = current_time