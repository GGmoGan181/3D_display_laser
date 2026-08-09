import sys
import socket
import struct
import numpy as np
import matplotlib.pyplot as plt
from PyQt6.QtWidgets import (QApplication, QMainWindow, QVBoxLayout, 
                             QWidget, QPushButton, QLabel, QMessageBox)
from PyQt6.QtCore import QThread, pyqtSignal

# ==========================================
# 配置参数
# ==========================================
UDP_IP = "0.0.0.0"
UDP_PORT = 8080
PACKET_FORMAT = "<iih"  # θ(int32), Z(int32), ADC(int16)
PACKET_SIZE = 10

class ReceiverThread(QThread):
    """后台 UDP 接收线程"""
    count_signal = pyqtSignal(int)

    def __init__(self):
        super().__init__()
        self.running = False
        self.data_store = [] # 存储 (angle, pos, intensity)

    def run(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_IP, UDP_PORT))
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 10 * 1024 * 1024)
        self.sock.settimeout(1.0)
        
        self.data_store = []
        self.running = True
        
        while self.running:
            try:
                data, _ = self.sock.recvfrom(4096)
                for i in range(0, len(data) - PACKET_SIZE + 1, PACKET_SIZE):
                    chunk = data[i:i+PACKET_SIZE]
                    val = struct.unpack(PACKET_FORMAT, chunk)
                    self.data_store.append(val)
                
                if len(self.data_store) % 500 == 0:
                    self.count_signal.emit(len(self.data_store))
            except socket.timeout:
                continue
            except Exception as e:
                print(f"接收错误: {e}")
                break
        
        self.sock.close()

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Zynq 2D 点云映射采集系统")
        self.setFixedSize(400, 300)

        self.setup_ui()
        self.receiver = ReceiverThread()
        self.receiver.count_signal.connect(self.update_count_label)

    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)

        self.status_label = QLabel("当前状态: 停止")
        self.status_label.setStyleSheet("font-size: 14px; color: gray; margin-bottom: 10px;")
        layout.addWidget(self.status_label)

        self.count_label = QLabel("已接收数据点: 0")
        self.count_label.setStyleSheet("font-size: 18px; font-weight: bold; margin-bottom: 20px;")
        layout.addWidget(self.count_label)

        self.start_btn = QPushButton("开始接收数据")
        self.start_btn.setFixedHeight(45)
        self.start_btn.setStyleSheet("background-color: #e1f5fe;")
        self.start_btn.clicked.connect(self.start_receiving)
        layout.addWidget(self.start_btn)

        self.stop_btn = QPushButton("结束接收")
        self.stop_btn.setFixedHeight(45)
        self.stop_btn.setEnabled(False)
        self.stop_btn.setStyleSheet("background-color: #ffebee;")
        self.stop_btn.clicked.connect(self.stop_receiving)
        layout.addWidget(self.stop_btn)

        self.plot_btn = QPushButton("开始绘制 2D 点云图")
        self.plot_btn.setFixedHeight(45)
        self.plot_btn.setEnabled(False)
        self.plot_btn.setStyleSheet("background-color: #f1f8e9;")
        self.plot_btn.clicked.connect(self.plot_data)
        layout.addWidget(self.plot_btn)

    def start_receiving(self):
        self.receiver.start()
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.plot_btn.setEnabled(False)
        self.status_label.setText("当前状态: 正在采集...")
        self.status_label.setStyleSheet("color: green; font-weight: bold;")

    def stop_receiving(self):
        self.receiver.running = False
        self.receiver.wait()
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.plot_btn.setEnabled(True)
        self.status_label.setText("当前状态: 采集结束")
        self.status_label.setStyleSheet("color: blue; font-weight: bold;")

    def update_count_label(self, count):
        self.count_label.setText(f"已接收数据点: {count}")

    def plot_data(self):
        if not self.receiver.data_store:
            QMessageBox.warning(self, "警告", "没有采集到任何数据！")
            return

        # 转换为 Numpy 数组
        data_np = np.array(self.receiver.data_store)
        
        # 提取通道
        angles = data_np[:, 0]      # X轴: 旋转角度
        positions = data_np[:, 1]   # Y轴: 磁栅高度
        intensities = data_np[:, 2] # 颜色: 激光强度

        # 使用 Matplotlib 绘图
        plt.rcParams['font.sans-serif'] = ['SimHei']
        plt.rcParams['axes.unicode_minus'] = False

        plt.figure(figsize=(12, 8))
        plt.title("2D 点云映射图 (横轴:角度, 纵轴:高度, 灰度:强度)", fontsize=14)

        # 核心绘图逻辑: 散点图
        # c=intensities: 颜色由强度决定
        # cmap='gray': 使用灰度色表
        # s=2: 点的大小，如果数据很密可以设为 1
        # alpha=0.8: 透明度，防止重叠区域过亮
        scatter = plt.scatter(angles, positions, c=intensities, cmap='gray', s=2, edgecolors='none', alpha=0.8)
        
        # 添加颜色条
        cbar = plt.colorbar(scatter)
        cbar.set_label('激光强度 (灰度值)')

        plt.xlabel("旋转角度 θ")
        plt.ylabel("磁栅高度 Z")
        plt.grid(True, linestyle='--', alpha=0.3)
        
        plt.tight_layout()
        plt.show()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())
