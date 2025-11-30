import sys
import time
import datetime
import numpy as np
import pyqtgraph as pg
import random
from pyqtgraph.Qt import QtCore, QtWidgets
from collections import deque
from read_data_fromManus import *
from scipy.signal import butter, filtfilt, lfilter

class TimeAxisItem(pg.AxisItem):
    """Internal timestamp for x-axis"""
    def __init__(self, *args, **kwargs):
        super(TimeAxisItem, self).__init__(*args, **kwargs)

    def tickStrings(self, values, scale, spacing):
        """Function overloading the weak default version to provide timestamp"""
        return [time.strftime("%H:%M:%S", time.localtime(value/1000)) for value in values]

class App(QtWidgets.QMainWindow):
    def __init__(self, data_source=None, parent=None):
        super(App, self).__init__(parent)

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
        self.plot = self.canvas.addPlot(title="Thumb Angle data", axisItems={'bottom': TimeAxisItem(orientation='bottom')})
        self.curve_raw = self.plot.plot(pen=pg.mkPen(color='y', width=2), name="Raw Data")
        self.curve_filtered = self.plot.plot(pen=pg.mkPen(color='r', width=2), name="Filtered (EMA)")
        # 添加图例 (Legend)，方便区分哪条线是哪个
        self.plot.addLegend()

        #### Set Data  #####################
        self.maxlen = 200 # 增加一点显示长度，观察趋势更明显
        self.TIME = deque([], self.maxlen)
        self.data1 = deque([], self.maxlen)
        self.data2 = deque([], self.maxlen)

        self.counter = 0
        self.fps = 0.
        self.lastupdate = time.time()

        #### Data Source ###################
        # 使用数据源而不是静态数据
        self.data_source = data_source
        
        # 如果数据源是列表或可迭代对象，创建一个迭代器
        if hasattr(data_source, '__iter__') and not callable(data_source):
            self.data_iterator = iter(data_source)
            self.get_next_data = self._get_next_from_iterator
        # 如果数据源是可调用对象（函数）
        elif callable(data_source):
            self.get_next_data = data_source
        # 如果是单个值，创建一个函数始终返回该值
        else:
            self.get_next_data = lambda: data_source

        #### Start  #####################
        self._update()

    def _get_next_from_iterator(self):
        """从迭代器获取下一个数据点"""
        try:
            return next(self.data_iterator)
        except StopIteration:
            # 迭代结束，返回最后一个值或0
            return 0

    def set_data_source(self, data_source):
        """设置新的数据源"""
        self.data_source = data_source
        if hasattr(data_source, '__iter__') and not callable(data_source):
            self.data_iterator = iter(data_source)
            self.get_next_data = self._get_next_from_iterator
        elif callable(data_source):
            self.get_next_data = data_source
        else:
            self.get_next_data = lambda: data_source

    def _update(self):
        # 获取新数据
        packet = self.get_next_data()
        if packet == 0: 
            return # 或者处理停止逻辑
        data1 = packet[0]
        data2 = packet[1]  # 第二个数据流，可以根据需要修改

        # 添加时间戳和数据
        self.TIME.append(int(time.time()*1000))
        self.data1.append(data1)
        self.data2.append(data2)

        # 转换为numpy数组
        self.time = np.array(self.TIME)
        self.Data1 = np.array(self.data1)
        self.Data2 = np.array(self.data2)

        # 更新图表
        self.curve_raw.setData(self.time, self.Data1)
        self.curve_filtered.setData(self.time, self.Data2)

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
        QtCore.QTimer.singleShot(1, self._update)
        self.counter += 1

# 滤波器设计
def butter_lowpass(cutoff, fs, order=5):
    """
    设计Butterworth低通滤波器
    
    参数:
    cutoff: 截止频率 (Hz)
    fs: 采样频率 (Hz)
    order: 滤波器阶数
    """
    nyquist = 0.5 * fs  # 奈奎斯特频率
    normal_cutoff = cutoff / nyquist
    b, a = butter(order, normal_cutoff, btype='low', analog=False)
    return b, a
def lowpass_filter(data, cutoff, fs, order=5, method='filtfilt'):
    """
    应用低通滤波器
    
    参数:
    data: 输入信号
    cutoff: 截止频率
    fs: 采样频率
    order: 滤波器阶数
    method: 'filtfilt'（零相位）或 'lfilter'（因果滤波）
    """
    b, a = butter_lowpass(cutoff, fs, order=order)
    
    if method == 'filtfilt':
        # 零相位滤波（非因果，但有更好的相位特性）
        y = filtfilt(b, a, data)
    else:
        # 因果滤波
        y = lfilter(b, a, data)
    
    return y

# 滤波器设计2 EMA
class ExponentialMovingAverage:
    """
    指数移动平均滤波器 (EMA)
    """
    def __init__(self, alpha=0.1):
        self.alpha = alpha
        self.last_val = 0.0
        self.initialized = False
    
    def filter(self, data):
        """
        计算指数移动平均 (EMA)
        
        参数:
        data: 输入信号
        alpha: 平滑因子 (0 < alpha <= 1)
        """
        if not self.initialized:
            # 第一次调用，直接使用当前值
            self.last_val = data
            self.initialized = True
            return data
        
        # 公式：当前输出 = α * 当前输入 + (1-α) * 上次输出
        filtered_val = self.alpha * data + (1 - self.alpha) * self.last_val
        self.last_val = filtered_val  # 更新状态
        return filtered_val

if __name__ == '__main__':
    
    # 测试用例1: 使用生成器函数作为数据源
    glove_reader = GloveReader()
    ema_filter = ExponentialMovingAverage(alpha=0.2)
    def data_generator():
        while True:
            # 只调用一次读取函数，获取一个数据点
            raw_data = glove_reader.read_data_and_send()[0]
            # 使用同一个数据点计算滤波后的值
            filtered_data = ema_filter.filter(raw_data)
            # 返回两个值：原始数据和滤波后数据
            yield raw_data, filtered_data
    
    # 测试用例2: 使用列表作为数据源
    # data_list = [random.randrange(100, 200) for _ in range(100)]
    
    app = QtWidgets.QApplication(sys.argv)
    thisapp = App(data_source=data_generator())
    thisapp.setWindowTitle(u'System Loading')
    thisapp.show()    
    sys.exit(app.exec())