import socket
import struct
import time
import math
import random

# ==========================================
# 模拟器配置
# ==========================================
TARGET_IP = "127.0.0.1"  # 本地测试使用回环地址
TARGET_PORT = 8080
PACKET_FORMAT = "<iih"   # θ(int32), Z(int32), ADC(int16)

def start_simulator():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print(f"数据模拟器已启动，目标: {TARGET_IP}:{TARGET_PORT}")
    print("正在模拟 FPGA 发送同步数据包... (按 Ctrl+C 停止)")

    count = 0
    start_time = time.time()

    try:
        while True:
            # 1. 生成模拟数据
            t = time.time() - start_time
            
            # θ 角度: 模拟持续旋转 (0 - 360000 对应 0-360度)
            angle = int((t * 10000) % 360000)
            
            # Z 位置: 模拟直线电机往复运动 (正弦波)
            # 范围在 0 到 50000 之间
            z_pos = int(25000 + 25000 * math.sin(t * 2))
            
            # 激光强度: 模拟带噪声的信号 (1000 - 3000)
            adc_val = int(2000 + 500 * math.sin(t * 10) + random.randint(-50, 50))

            # 2. 打包数据 (10 字节)
            packet = struct.pack(PACKET_FORMAT, angle, z_pos, adc_val)

            # 3. 发送数据
            sock.sendto(packet, (TARGET_IP, TARGET_PORT))

            count += 1
            # 控制发送频率，大约每秒 1000 个包 (1ms 间隔)
            # 如果要测试 1MB/s，可以减小这个间隔
            time.sleep(0.001) 

            if count % 1000 == 0:
                print(f"已发送 {count} 个包... 当前 Z:{z_pos}, ADC:{adc_val}")

    except KeyboardInterrupt:
        print("\n模拟器已停止。")
    finally:
        sock.close()

if __name__ == "__main__":
    start_simulator()
