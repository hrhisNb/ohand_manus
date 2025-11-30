import sys
import time
import datetime
import numpy as np
import pyqtgraph as pg
import random
from pyqtgraph.Qt import QtCore, QtWidgets
from collections import deque
from read_data_fromManus import *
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
        self.cpuplot = self.canvas.addPlot(title="CPU Loading", axisItems={'bottom': TimeAxisItem(orientation='bottom')})
        self.p1 = self.cpuplot.plot(pen='y')

        self.canvas.nextRow()

        self.memplot = self.canvas.addPlot(title="Memory Loading", axisItems={'bottom': TimeAxisItem(orientation='bottom')})
        self.p2 = self.memplot.plot(pen='r')

        #### Set Data  #####################
        self.TIME = deque([], 50)
        self.data1 = deque([], 50)
        self.data2 = deque([], 50)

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
        data1 = self.get_next_data()
        data2 = 0  # 第二个数据流，可以根据需要修改

        # 添加时间戳和数据
        self.TIME.append(int(time.time()*1000))
        self.data1.append(data1)
        self.data2.append(data2)

        # 转换为numpy数组
        self.time = np.array(self.TIME)
        self.Data1 = np.array(self.data1)
        self.Data2 = np.array(self.data2)

        # 更新图表
        self.p1.setData(self.time, self.Data1)
        self.p2.setData(self.time, self.Data2)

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


if __name__ == '__main__':
    # 测试用例1: 使用生成器函数作为数据源
    glove_reader = GloveReader()
    def data_generator():
        while True:
            yield glove_reader.read_data_and_send()[0]
    
    # 测试用例2: 使用列表作为数据源
    # data_list = [random.randrange(100, 200) for _ in range(100)]
    
    app = QtWidgets.QApplication(sys.argv)
    thisapp = App(data_source=data_generator())
    thisapp.setWindowTitle(u'System Loading')
    thisapp.show()    
    sys.exit(app.exec())