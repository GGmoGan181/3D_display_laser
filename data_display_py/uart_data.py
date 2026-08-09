import sys
import struct
import numpy as np
import matplotlib.pyplot as plt
import serial
import serial.tools.list_ports
from PyQt6.QtWidgets import (QApplication, QMainWindow, QVBoxLayout, QHBoxLayout,
                             QWidget, QPushButton, QLabel, QMessageBox, QComboBox)
from PyQt6.QtCore import QThread, pyqtSignal

# ==========================================
# 配置参数
# ==========================================
PACKET_FORMAT = "<iih"  # θ(int32), Z(int32), ADC(int16)
PACKET_SIZE = 10

class SerialReceiverThread(QThread):
    """后台 UART 接收线程"""
    count_signal = pyqtSignal(int)

    def __init__(self, port, baudrate):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.running = False
        self.data_store = []

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self.ser.flushInput()
            self.data_store = []
            self.running = True
            
            while self.running:
                # 检查是否有足够的数据包长度
                if self.ser.in_waiting >= PACKET_SIZE:
                    raw_data = self.ser.read(PACKET_SIZE)
                    if len(raw_data) == PACKET_SIZE:
                        val = struct.unpack(PACKET_FORMAT, raw_data)
                        self.data_store.append(val)
                        
                        if len(self.data_store) % 100 == 0:
                            self.count_signal.emit(len(self.data_store))
                else:
                    # 避免空转占用过多 CPU
                    self.msleep(1)
            
            self.ser.close()
        except Exception as e:
            print(f"串口错误: {e}")

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Zynq 2D 点云采集 (UART 模式)")
        self.setFixedSize(450, 350)

        self.setup_ui()
        self.receiver = None

    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)

        # 串口选择
        port_layout = QHBoxLayout()
        port_layout.addWidget(QLabel("选择串口:"))
        self.port_combo = QComboBox()
        self.refresh_ports()
        port_layout.addWidget(self.port_combo)
        
        self.refresh_btn = QPushButton("刷新")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        port_layout.addWidget(self.refresh_btn)
        layout.addLayout(port_layout)

        # 波特率选择
        baud_layout = QHBoxLayout()
        baud_layout.addWidget(QLabel("波特率:"))
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "460800", "921600", "1000000"])
        self.baud_combo.setCurrentText("921600")
        baud_layout.addWidget(self.baud_combo)
        layout.addLayout(baud_layout)

        # 状态显示
        self.status_label = QLabel("当前状态: 停止")
        self.status_label.setStyleSheet("color: gray; margin-top: 10px;")
        layout.addWidget(self.status_label)

        self.count_label = QLabel("已接收数据点: 0")
        self.count_label.setStyleSheet("font-size: 18px; font-weight: bold; margin-bottom: 10px;")
        layout.addWidget(self.count_label)

        # 按钮
        self.start_btn = QPushButton("开始接收 (UART)")
        self.start_btn.setFixedHeight(40)
        self.start_btn.clicked.connect(self.start_receiving)
        layout.addWidget(self.start_btn)

        self.stop_btn = QPushButton("结束接收")
        self.stop_btn.setFixedHeight(40)
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop_receiving)
        layout.addWidget(self.stop_btn)

        self.plot_btn = QPushButton("开始绘制 2D 点云图")
        self.plot_btn.setFixedHeight(40)
        self.plot_btn.setEnabled(False)
        self.plot_btn.clicked.connect(self.plot_data)
        layout.addWidget(self.plot_btn)

    def refresh_ports(self):
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for p in ports:
            self.port_combo.addItem(p.device)

    def start_receiving(self):
        port = self.port_combo.currentText()
        if not port:
            QMessageBox.critical(self, "错误", "未检测到串口！")
            return
            
        baud = int(self.baud_combo.currentText())
        self.receiver = SerialReceiverThread(port, baud)
        self.receiver.count_signal.connect(self.update_count_label)
        self.receiver.start()

        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.plot_btn.setEnabled(False)
        self.status_label.setText(f"正在从 {port} 接收...")
        self.status_label.setStyleSheet("color: green;")

    def stop_receiving(self):
        if self.receiver:
            self.receiver.running = False
            self.receiver.wait()
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.plot_btn.setEnabled(True)
        self.status_label.setText("接收已停止")
        self.status_label.setStyleSheet("color: blue;")

    def update_count_label(self, count):
        self.count_label.setText(f"已接收数据点: {count}")

    def plot_data(self):
        if not self.receiver or not self.receiver.data_store:
            QMessageBox.warning(self, "警告", "没有采集到数据！")
            return

        data_np = np.array(self.receiver.data_store)
        angles = data_np[:, 0]
        positions = data_np[:, 1]
        intensities = data_np[:, 2]

        plt.rcParams['font.sans-serif'] = ['SimHei']
        plt.rcParams['axes.unicode_minus'] = False

        plt.figure(figsize=(12, 8))
        plt.title(f"UART 采集 2D 点云映射 (共 {len(data_np)} 点)", fontsize=14)
        scatter = plt.scatter(angles, positions, c=intensities, cmap='gray', s=2, edgecolors='none', alpha=0.8)
        plt.colorbar(scatter).set_label('激光强度')
        plt.xlabel("旋转角度 θ")
        plt.ylabel("磁栅高度 Z")
        plt.grid(True, linestyle='--', alpha=0.3)
        plt.show()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())
