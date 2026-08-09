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
ZYNQ_IP = "192.168.0.10"  # Zynq 的 IP 地址
TCP_PORT = 8080           # Zynq 监听的端口
PACKET_FORMAT = "<iih"    # θ(int32), Z(int32), ADC(int16)
PACKET_SIZE = 10          # 每个包 10 字节

class ReceiverThread(QThread):
    """后台 TCP 接收线程"""
    count_signal = pyqtSignal(int)
    error_signal = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.running = False
        self.data_store = [] # 存储 (angle, pos, intensity)

    def run(self):
        self.data_store = []
        self.running = True
        
        # 创建 TCP Socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(2.0) # 连接超时设置
        
        try:
            print(f"正在连接到 {ZYNQ_IP}:{TCP_PORT}...")
            self.sock.connect((ZYNQ_IP, TCP_PORT))
            print("连接成功！")
        except Exception as e:
            self.error_signal.emit(f"无法连接到 Zynq: {e}")
            self.running = False
            return

        buffer = b"" # TCP 流缓冲区
        
        while self.running:
            try:
                # 接收原始字节流
                chunk = self.sock.recv(4096)
                if not chunk: # TCP 断开连接
                    self.error_signal.emit("Zynq 已断开连接")
                    break
                
                buffer += chunk # 将新收到的数据放入缓冲区
                
                # 处理缓冲区中所有完整的包
                while len(buffer) >= PACKET_SIZE:
                    packet_data = buffer[:PACKET_SIZE] # 取出一个包的长度
                    buffer = buffer[PACKET_SIZE:]      # 剩余数据留在缓冲区
                    
                    # 解析数据
                    val = struct.unpack(PACKET_FORMAT, packet_data)
                    self.data_store.append(val)
                
                # 每收到 500 个点更新一次 UI
                if len(self.data_store) % 500 == 0:
                    self.count_signal.emit(len(self.data_store))
                    
            except socket.timeout:
                continue
            except Exception as e:
                print(f"接收错误: {e}")
                break
        
        self.sock.close()
        print("TCP 连接已关闭")

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Zynq 2D 点云映射采集系统 (TCP 版)")
        self.setFixedSize(400, 320)

        self.setup_ui()
        self.receiver = ReceiverThread()
        self.receiver.count_signal.connect(self.update_count_label)
        self.receiver.error_signal.connect(self.handle_error)

    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)

        self.status_label = QLabel(f"目标地址: {ZYNQ_IP}:{TCP_PORT}")
        self.status_label.setStyleSheet("font-size: 12px; color: #666;")
        layout.addWidget(self.status_label)

        self.state_label = QLabel("当前状态: 停止")
        self.state_label.setStyleSheet("font-size: 14px; color: gray; margin-bottom: 10px;")
        layout.addWidget(self.state_label)

        self.count_label = QLabel("已接收数据点: 0")
        self.count_label.setStyleSheet("font-size: 18px; font-weight: bold; margin-bottom: 20px;")
        layout.addWidget(self.count_label)

        self.start_btn = QPushButton("连接并开始采集")
        self.start_btn.setFixedHeight(45)
        self.start_btn.setStyleSheet("background-color: #e1f5fe;")
        self.start_btn.clicked.connect(self.start_receiving)
        layout.addWidget(self.start_btn)

        self.stop_btn = QPushButton("断开连接")
        self.stop_btn.setFixedHeight(45)
        self.stop_btn.setEnabled(False)
        self.stop_btn.setStyleSheet("background-color: #ffebee;")
        self.stop_btn.clicked.connect(self.stop_receiving)
        layout.addWidget(self.stop_btn)

        self.plot_btn = QPushButton("生成 2D 映射图")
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
        self.state_label.setText("当前状态: 正在连接/采集...")
        self.state_label.setStyleSheet("color: green; font-weight: bold;")

    def stop_receiving(self):
        self.receiver.running = False
        self.receiver.wait()
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.plot_btn.setEnabled(True)
        self.state_label.setText("当前状态: 采集结束")
        self.state_label.setStyleSheet("color: blue; font-weight: bold;")

    def update_count_label(self, count):
        self.count_label.setText(f"已接收数据点: {count}")

    def handle_error(self, msg):
        QMessageBox.critical(self, "网络错误", msg)
        self.stop_receiving()

    def plot_data(self):
        if not self.receiver.data_store:
            QMessageBox.warning(self, "警告", "没有采集到任何数据！")
            return

        data_np = np.array(self.receiver.data_store)
        angles = data_np[:, 0]      
        positions = data_np[:, 1]   
        intensities = data_np[:, 2] 

        plt.rcParams['font.sans-serif'] = ['SimHei']
        plt.rcParams['axes.unicode_minus'] = False

        plt.figure(figsize=(12, 8))
        plt.title(f"Zynq 2D 映射图 (共 {len(angles)} 个点)", fontsize=14)

        # 绘图逻辑
        scatter = plt.scatter(angles, positions, c=intensities, cmap='gray', s=1, edgecolors='none', alpha=0.7)
        
        cbar = plt.colorbar(scatter)
        cbar.set_label('激光强度 (ADC Value)')

        plt.xlabel("旋转角度 (Encoder)")
        plt.ylabel("磁栅高度 (Position)")
        plt.grid(True, linestyle=':', alpha=0.5)
        
        plt.tight_layout()
        plt.show()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())