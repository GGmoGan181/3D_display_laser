# Zynq 3D Laser Acquisition System (Zynq 三维激光扫描与高精度数据采集系统)

![License](https://img.shields.io/badge/license-MIT-blue.svg)
![Platform](https://img.shields.io/badge/platform-Zynq--7020%20%7C%20ARM%20Cortex--A9%20%2B%20FPGA-orange)
![LwIP](https://img.shields.io/badge/network-LwIP%20(TCP%2FUDP)-green)
![Sampling](https://img.shields.io/badge/sampling-1kHz%20Sync-brightgreen)

## 完整工程庞大，该项目只展示了部分设计，可以直接使用我设计好的硬件平台在开发板运行软件程序；如有需要可自行在vivado创建工程
## 该软件程序部分是很早以前设计时的低俗运行版本，仅可实现功能但速度达不到MHz，仅供参考
## 高速运行的软件代码版本不方便展示大家可以使用我的硬件平台开发自己的软件系统


## 📖 项目简介 (Project Overview)

**Zynq 3D Laser Acquisition System** 是一款基于 Xilinx Zynq 全可编程片上系统 (AP SoC) 设计的高精度三维激光测量与扫描采集系统。

系统充分利用 Zynq 的异构双核架构优势：
- **PL 端 (FPGA 逻辑)**：负责极低时延的高速 ADC 激光信号采集、磁栅编码器位移读取与 AXI Stream 数据总线组帧，通过 **AXI DMA** 实现零 CPU 负载的高速 DDR3 内存数据传输。
- **PS 端 (ARM Cortex-A9 )**：运行 **LwIP 网络协议栈** 与 **CAN 总线驱动**，实现 1kHz 频率下的多源数据融合（旋转角度$\theta$ + 直线位置 $Z$ + 激光强度 $Intensity$）、UDP 点云数据高速推流以及 TCP 直线电机控制指令下发。
- **上位机 (Host PC)**：提供实时 3D 点云渲染、极坐标/柱坐标转换、直线电机 Modbus/TCP 运动控制及测量数据导出功能。

---

## 🏗️ 系统整体架构 (System Architecture)

```
+-----------------------------------------------------------------------------------+
|                                  Zynq-7020 SoC                                    |
|                                                                                   |
|   +------------------------------------+   +----------------------------------+   |
|   |    PL (Programmable Logic) FPGA    |   |    PS (Processing System) ARM    |   |
|   |                                    |   |                                  |   |
|   |  +------------------------------+  |   |  +----------------------------+  |   |
|   |  |  ADC Config (AXI-Lite)       |  |   |  |  CAN0 Controller (1Mbps)   |  |   |
|   |  |  Base: 0x43C00000            |  |   |  +--------------+-------------+  |   |
|   |  +--------------+---------------+  |   |                 |                |   |
|   |                 |                  |   |                 v                |   |
|   |  +--------------v---------------+  |   |       旋转电机       |   |
|   |  |  Magnetic Encoder (AXI-Lite) |  |   |        一发一答式角度轮询         |   |
|   |  |  Base: 0x43C10000            |  |   +-----------------+----------------+   |
|   |  +--------------+---------------+  |                     |                    |
|   |                 |                  |                     | Data Fusion        |
|   |  +--------------v---------------+  |                     v (1kHz Sync)        |
|   |  |  AXI DMA S2MM (64-bit)       |  |   +-----------------+----------------+   |
|   |  |  Base: 0x40400000            |=====>|  LwIP Stack (TCP Port 8080)    |   |
|   |  +------------------------------+  |   |  LwIP Stack (UDP Port 9090)    |   |
|   +------------------------------------+   +-----------------+----------------+   |
+--------------------------------------------------------------|--------------------+
                                                               | Ethernet (RTL8211F)
                                                               v
                                                 +----------------------------+
                                                 |   PC 上位机 3D 点云可视化  |
                                                 |   192.168.0.100:8000 (UDP) |
                                                 +----------------------------+
```

---

## 🔌 1. 硬件设计 (Hardware Design)

### 1.1 核心主控与外设电路
- **主控芯片**：Xilinx 
- **内存支持**：DDR3 512MB (用于 LwIP 协议栈内存池与 DMA 环形缓冲区)
- **以太网 PHY**：通过 RGMII 接口接入 PS 端 GEM0，支持 10/100/1000 Mbps 自适应协商。
- **CAN 收发器**：将 PS 端 CAN0 控制器信号电平转换为差分 CAN 信号，波特率配置为 **1Mbps**。
- **激光传感器与 ADC 采集**：模拟量激光传感器通过高精度 ADC 转换，经 PL 端 AXI-Lite 接口进行采样率与滤波控制。
- **磁栅编码器**：RS485 / AXI-Lite 接口接入，实时读取直线电机 Z 轴机械行程。

### 1.2 PL 端逻辑与 Address Editor 地址映射

| 外设模块 | 总线接口 | 基地址 (Base Address) | 映射地址范围 | 功能说明 |
| :--- | :--- | :--- | :--- | :--- |
| **AXI DMA (`axi_dma_0`)** | S_AXI_LITE | `0x40400000` | 64KB | S2MM 通道 (Stream-to-MM)，64-bit 数据位宽，DMA SR 轮询/中断 |
| **ADC Config (`adc_config`)**| AXI-Lite | `0x43C00000` | 64KB | 配置 ADC 输入量程 (±5V) 与 15kHz LPF 滤波使能 |
| **Encoder (`encoder_base`)** | AXI-Lite | `0x43C10000` | 64KB | 读取 Z 轴直线磁栅编码器脉冲计数器 |
| **CAN0 (`ps7_can_0`)** | PS Peripheral | `0xE0008000` | 4KB | PS 内部 CAN 控制器，配置 1Mbps 波特率 |
| **GEM0 (`ps7_ethernet_0`)** | PS Peripheral | `0xE000B000` | 4KB | 千兆以太网 MAC 层控制器 |

### 1.3 DMA 数据流拼装格式 (64-bit Stream)
PL 硬件逻辑将磁栅编码器与 ADC 数据组合为 64-bit AXI Stream 数据流，DMA 以 64 字节对齐方式搬运至 DDR3 (`0x01000000`):

```c
#pragma pack(1)
typedef struct {
    int32_t  enc_pos;      // [31:0]  来自磁栅编码器位置
    int16_t  adc_val;      // [47:32] 来自 ADC 激光传感器采样值
    int16_t  reserved;     // [63:48] 保留对齐位
} PL_Data_t;
#pragma pack()
```

---

## 💻 2. 软件设计 (Software & Firmware Design)

### 2.1 嵌入式架构 (Embedded Software Architecture)
底层软件构建于 Vitis / SDK 环境， + LwIP 2.1.2 异步网络库。主要子模块划分：

- `config.h`：统一管理硬件基地址、网络 IP/端口配置与数据结构定义。
- `hardware_io.c/h`：ADC AXI-Lite 寄存器配置与编码器复位控制。
- `dma_manager.c/h`：AXI DMA 控制器初始化、S2MM 零拷贝传输管理与 Cache 刷新 (`Xil_DCacheInvalidateRange`)。
- `can_manager.c/h`：CAN0 控制器 1Mbps 初始化、标准帧 (11-bit ID) 与扩展帧 (29-bit ID) 打包发送与应答接收。
- `network_manager.c/h`：LwIP 协议栈初始化、TCP 控制服务端 (Port 8080) 与 UDP 点云推流客户端 (Port 9090 -> 8000)。
- `data_fusion.c/h`：多源数据打包与融合逻辑。
- `main.c`：1kHz 主采集状态机与中断调度。

### 2.2 1kHz 同步采集与数据融合逻辑
系统以 1ms (1kHz) 硬件定时器为基准，执行以下原子采集循环：

1. **CAN 轮询**：PS 端 CAN0 主动向旋转电机发送位置查询命令（支持标准/扩展帧），并等待电机返回角度 $\theta$ (`rot_angle`)。
2. **DMA 检查**：检查 AXI DMA S2MM 通道是否完成 64-bit 传感器数据搬运，从 DDR 缓存读取 Z 轴位置 (`enc_pos`) 与激光强度 (`adc_val`)。
3. **点云融合**：拼装 10 字节对齐的点云数据包 `ScanPacket_t`：

```c
#pragma pack(1)
typedef struct {
    int32_t  rot_angle;    // θ 旋转角度 (来自 CAN 反馈)
    int32_t  z_pos;        // Z 直线位置 (来自 DMA 磁栅)
    int16_t  laser_val;    // 激光强度 (来自 DMA ADC)
} ScanPacket_t; // 字节总数: 10 Bytes
#pragma pack()
```

4. **UDP 推流**：将 `ScanPacket_t` 封装为 UDP 数据报，推送到上位机 `192.168.0.100:8000`。
5. **DMA 循环重启**：立即刷新 Cache (`Xil_DCacheFlushRange`) 并再次启动下一次 DMA 捕获。

### 2.3 网络通信协议定义

| 协议类型 | 本地端口 | 目标 IP / 端口 | 数据说明 | 优化策略 |
| :--- | :--- | :--- | :--- | :--- |
| **TCP Control** | `8080` | `192.168.0.100` (Any) | 直线机控制与 Modbus 控制指令下发 | 开启 `TCP_NODELAY` 禁用 Nagle 算法，确保零延迟控制 |
| **UDP Data** | `9090` | `192.168.0.100:8000` | 1kHz 点云推流 (`ScanPacket_t`, 10 Bytes) | 无连接开销，支持点云高频极速传输 |

---

## 🖥️ 3. 上位机设计 (Host PC Application Design)

### 3.1 核心功能架构
上位机（可基于 C++/Qt、Python/PyQtGraph 或 WebGL/Three.js 实现）包含以下核心模块：

1. **UDP 1kHz 高频数据接收引擎**：
   - 监听 `0.0.0.0:8000` UDP 端口，解包 10 字节 `ScanPacket_t` 结构体。
   - 具备高效环形缓冲区 (Ring Buffer)，防止网卡丢包。

2. **极坐标到笛卡尔坐标系的 3D 转换**：
   三维测量系统的物理几何拓扑为旋转底座 + Z 轴升降 + 激光测距。坐标转换公式如下：

   $$\begin{cases} \theta = rot\_angle \cdot \text{scale}_\theta \\ R = f_{laser}(laser\_val) \\ Z = z\_pos \cdot \text{scale}_z \end{cases}$$

   三维笛卡尔直角坐标 $(X, Y, Z)$ 换算：

   $$\begin{cases} X = R \cdot \cos(\theta) \\ Y = R \cdot \sin(\theta) \\ Z = Z \end{cases}$$

3. **实时 3D 点云渲染与伪彩映射**：
   - 基于 GPU 加速（OpenGL / VTK / Three.js）渲染千万级点云。
   - 支持按照 **Z 轴高度** 或 **激光反射强度 (Intensity)** 进行 Pseudo-color (伪彩/热力图) 染色。
   - 提供 3D 视角旋转、平移、缩放、剖面分析与点云测量（距离、角度、曲率）。

4. **TCP 直线机控制与参数配置**：
   - 通过 TCP 端口 `8080` 下发 Modbus 控制帧，控制直线电机归零、定速移动与急停。

5. **数据导出与持久化**：
   - 支持将扫描结果导出为通用三维点云格式。

## 工程实际的数据处理算法涉及广泛，感兴趣的可以自行查阅我的论文和专利

## 📁 4. 项目目录结构 (Directory Structure)

```
Zynq-3D-Laser-System/

---

## 🚀 5. 快速上手指南 (Quick Start)

### 5.1 硬件部署与环境准备
1. 准备 **Zynq开发板**，通过千兆网线连接至 PC。
2. 配置 PC 网卡静态 IP：`192.168.0.100`，子网掩码：`255.255.255.0`。
3. 连接 CAN 总线至旋转电机驱动器，确保终端匹配电阻 (120Ω) 已使能。

### 5.2 固件编译与下载 (Vitis / SDK)
1. 打开 Xilinx Vitis / SDK，导入 `firmware/src` 源码。
2. 确保已选择 `lwip212` 库并开启 `lwip_tcp` 与 `lwip_udp`。
3. 编译工程，生成 `.elf` 可执行文件。
4. 使用 JTAG 或 SD 卡加载 Bitstream 与 `.elf`，启动 Zynq 开发板。

### 5.3 上位机运行与测试
1. 启动上位机或网络调试助手 (NetAssist)。
2. UDP 监听本地端口 `8000`，观察是否每秒接收 1000 个 `ScanPacket_t` (10 Bytes) 数据包。
3. 打开 TCP 客户端连接 `192.168.0.10:8080`，发送控制指令验证直线机响应。

---

## 📄 许可协议 (License)

本项目采用 [MIT License](LICENSE) 开源许可协议。欢迎 Issue 与 Pull Request！
