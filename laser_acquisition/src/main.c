/* ------------------------------------------------------------ */
/*				Include File Definitions						*/
/* ------------------------------------------------------------ */

#include "display_demo.h"
#include <stdio.h>
#include "math.h"
#include <ctype.h>
#include <stdlib.h>
#include "xil_types.h"
#include "xil_cache.h"
#include "xparameters.h"

#include "sleep.h"
#include "adc_dma_ctrl.h"
#include "xuartps.h"

#include "xcanps.h"

#include "xil_printf.h"
#include "sleep.h"
#include "string.h"



#define INT_DEVICE_ID       XPAR_SCUGIC_SINGLE_DEVICE_ID
#define UART_DEVICE_ID      XPAR_XUARTPS_0_DEVICE_ID


#define CAN0_DEVICE_ID	XPAR_XCANPS_0_DEVICE_ID

#define XCANPS_MAX_FRAME_SIZE_IN_WORDS (XCANPS_MAX_FRAME_SIZE / sizeof(u32))
#define FRAME_DATA_LENGTH 		8  /* Frame Data field length */





/*
 * 1 Mbps @ 100MHz Clock
 */
#define TEST_BTR_SYNCJUMPWIDTH		1
#define TEST_BTR_SECOND_TIMESEGMENT	2
#define TEST_BTR_FIRST_TIMESEGMENT	5
#define TEST_BRPR_BAUD_PRESCALAR	9

/* Motor control related */
#define MOTOR_CONTROL_ID            0x001  // Standard frame ID
#define MOTOR_CONTROL_EXTENDED_ID   0x00000001

/* ------------------------------------------------------------ */
/*				Global Variables								*/
/* ------------------------------------------------------------ */

/* 磁栅编码器 AXI IP 地址定义 (来自 xparameters.h) */
#define ENCODER_BASEADDR   XPAR_ENCODER_IP_0_S01_AXI_BASEADDR
#define ENCODER_REG_POS    0x00  // 32位 偏移0：位置数据寄存器
#define ENCODER_REG_CTRL   0x04  // 32位 偏移4：控制寄存器

/* 全局变量：存储磁栅编码器原始数值 */
int32_t magnetic_encoder_raw;

/* 编码器复位函数 */
void Encoder_Reset(void) {
    // 向控制寄存器第0位写1进行复位
    Xil_Out32(ENCODER_BASEADDR + ENCODER_REG_CTRL, 0x01);
    usleep(10);
    Xil_Out32(ENCODER_BASEADDR + ENCODER_REG_CTRL, 0x00);
}

/* 编码器读取函数 */
int32_t Encoder_ReadPosition(void) {
    // 从 AXI 总线读取 32 位位置数值
    return (int32_t)Xil_In32(ENCODER_BASEADDR + ENCODER_REG_POS);
}

/* Motor control commands */
static const u8 MOTOR_STOP_CMD[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
static const u8 MOTOR_TORQUE_CTRL_CMD[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF9};
static const u8 MOTOR_VELOCITY_CTRL_CMD[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFA};
static const u8 MOTOR_POSITION_CTRL_CMD[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
static const u8 MOTOR_SET_ZERO_CMD[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
static const u8 MOTOR_START_CMD[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};

/* Mode switching extended frame commands */
static const u8 INCREMENTAL_MODE_CMD[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const u8 NORMAL_MODE_CMD[8] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};


XUartPs UartInstance;
XScuGic INST;

XAxiDma AxiDma;


/*
 * DMA s2mm receiver buffer
 */
u8 DmaRxBuffer[MAX_DMA_LEN] __attribute__ ((aligned(64)));

/*
 * DMA struct
 */
XAxiDma AxiDma;

/*
 * s2mm interrupt flag
 */
volatile int s2mm_flag;


/*
 * Interrupt function
 */



int SetInterruptInit(XScuGic *InstancePtr, u16 IntrID);

int CanInitial(u16 DeviceId, XCanPs *CanPtr);
static int SendStandardFrame(XCanPs *InstancePtr, u32 motor_id, u8* data);
static int SendExtendedFrame(XCanPs *InstancePtr, u32 motor_id, u8* data);
static int RecvFrame(XCanPs *InstancePtr);
int MotorControl(XCanPs *CanInstPtr);
void CanSendProcess(void);
void CanReceiveData_6(void);
void CanReceiveData_8(void);

/************************** Variable Definitions *****************************/

// Motor control data buffer (integrated)
uint8_t g_transmit_message[8];  // Transmit data (8 bytes)
uint8_t g_receive_message[8];   // Receive data (8 bytes)

// Motor status variables
int32_t motor_position;
int16_t motor_velocity;
int16_t motor_current;

// Motor control parameters (global)
uint16_t s_p_int = 0x8000;   // Position (0x8000 = zero point)
uint16_t s_v_int = 0xFFF;    // Speed (0x900-0x800)/0x800*full scale
uint16_t s_Kp_int = 0x019;   // Kp (0x800 = 50%)
uint16_t s_Kd_int = 0x014;   // Kd (0x800 = 50%)
uint16_t s_c_int = 0xFFF;    // Torque (0x900-0x800)/0x800*full scale

static u32 TxFrame[4];
static u32 RxFrame[4];
static XCanPs Can0;

/* ------------------------------------------------------------ */
/*				Procedure Definitions							*/
/* ------------------------------------------------------------ */

int main(void)
{
    int Status;

    /*
     * Initialize ScuGic interrupt
     */
    Status = SetInterruptInit(&INST, INT_DEVICE_ID);
    if (Status != XST_SUCCESS)
        return XST_FAILURE;

    /*
     * Initialize UART
     */
    XUartPs_Config *UartConfig;
    UartConfig = XUartPs_LookupConfig(UART_DEVICE_ID);
    if (!UartConfig) {
        xil_printf("No UART found for ID %d\r\n", UART_DEVICE_ID);
        return XST_FAILURE;
    }

    Status = XUartPs_CfgInitialize(&UartInstance, UartConfig, UartConfig->BaseAddress);
    if (Status != XST_SUCCESS) {
        xil_printf("UART Initialization Failed %d\r\n", Status);
        return XST_FAILURE;
    }

    /*
     * Configure UART: 1000000 baud rate, 8 data bits, no parity, 1 stop bit
     */
    XUartPs_SetBaudRate(&UartInstance, 115200);
    XUartPs_SetDataFormat(&UartInstance, XUARTPS_FORMAT_8_BITS |
                         XUARTPS_FORMAT_NO_PARITY | XUARTPS_FORMAT_1_STOP_BIT);

    xil_printf("UART ADC Data Logger Started - Low Rate Version\r\n");

    xil_printf("--- Zynq CAN Motor Control  (Baud Rate: 1 Mbps) ---\r\n");
    xil_printf("--- Please ensure CAN0 and motor controller are externally connected ---\r\n\r\n");

    /*
     * Initialize CAN0.
     */
    Status = CanInitial(CAN0_DEVICE_ID, &Can0);
    if (Status != XST_SUCCESS) {
        xil_printf("CAN0 Initialization Failed\r\n");
        return XST_FAILURE;
    }
    xil_printf("CAN0 Initialization Successful (Baud Rate: 1 Mbps)\r\n");

    /////////////////
    xil_printf("\r\n--- Starting Motor Control Configuration... ---\r\n");

    SendStandardFrame(&Can0,MOTOR_CONTROL_ID,MOTOR_SET_ZERO_CMD);
    Status = MotorControl(&Can0);
    if (Status != XST_SUCCESS) {
        xil_printf("Motor Control Configuration Failed\r\n");
        return XST_FAILURE;
    }


    ////////////////

    // Send startup message via UART
    const char *start_msg = "=== ADC Data Logger (Low Rate Mode) ===\r\n";
    XUartPs_Send(&UartInstance, (u8*)start_msg, strlen(start_msg));
    const char *info_msg = "Sampling Rate: 2Hz, 100 samples per capture\r\n";
    XUartPs_Send(&UartInstance, (u8*)info_msg, strlen(info_msg));

    /*
     * Start ADC data acquisition and UART output
     */
    Status = XAxiDma_Adc_Uart(&UartInstance, &INST);
    if (Status != XST_SUCCESS) {
        xil_printf("ADC UART Running Failed\r\n");
        return XST_FAILURE;
    }

    xil_printf("正在初始化磁栅编码器 IP, 地址: 0x%08X...\r\n", ENCODER_BASEADDR);
       Encoder_Reset();

    while(1)
    {
        Status = SendStandardFrame(&Can0,MOTOR_CONTROL_ID,MOTOR_START_CMD);
        if (Status != XST_SUCCESS) {
            xil_printf("Receive Failed\r\n");
            return Status;
        }

        Status = RecvFrame(&Can0);
        if (Status == XST_SUCCESS) {
            // Parse motor data
            CanReceiveData_8();
            xil_printf("Received Motor Position: 0x%08X\r\n", motor_position);
        }


        /* 3. 新增：读取磁栅编码器位置 (AXI) */
               magnetic_encoder_raw = Encoder_ReadPosition();

               /* 4. 打印集成数据到串口 */
               // motor_position 为电机内部霍尔/增量编码器
               // magnetic_encoder_raw 为外部高精度磁栅位移
               xil_printf("电机POS: %d | 磁栅POS: %d um ",
                          motor_position, magnetic_encoder_raw);

        if (s2mm_flag) {
            /* clear s2mm_flag */
            s2mm_flag = 0;

            /* Invalidate cache to ensure we have fresh data */
            Xil_DCacheInvalidateRange((INTPTR)DmaRxBuffer, ADC_CAPTURELEN);

            /* Send ADC data via UART  */
            send_adc_data_simple(&UartInstance, DmaRxBuffer, ADC_CAPTURELEN);

            /* Increase sampling interval - from 100ms to 500ms */
//            usleep(BETWEEN_SAMPLE_DELAY);

            /* Start next sample */
            ad9280_sample(AD9280_BASE, ADC_CAPTURELEN);
            Status = XAxiDma_SimpleTransfer(&AxiDma, (UINTPTR)DmaRxBuffer,
                    ADC_CAPTURELEN, XAXIDMA_DEVICE_TO_DMA);

            if (Status != XST_SUCCESS) {
                return XST_FAILURE;
            }
        }
    }

    return 0;
}

/*
 * Initialize interrupt controller
 */
int SetInterruptInit(XScuGic *InstancePtr, u16 IntrID)
{
    XScuGic_Config *Config;
    int Status;

    Config = XScuGic_LookupConfig(IntrID);
    if (!Config) {
        xil_printf("No interrupt config found for ID %d\r\n", IntrID);
        return XST_FAILURE;
    }

    Status = XScuGic_CfgInitialize(InstancePtr, Config, Config->CpuBaseAddress);
    if (Status != XST_SUCCESS) {
        xil_printf("Interrupt initialization failed %d\r\n", Status);
        return XST_FAILURE;
    }

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
            (Xil_ExceptionHandler) XScuGic_InterruptHandler,
            InstancePtr);

    Xil_ExceptionEnable();

    return XST_SUCCESS;
}

/*****************************************************************************/
/**
*
* CanInitial: Initialize CAN Controller
*
******************************************************************************/
int CanInitial(u16 DeviceId, XCanPs *CanPtr)
{
    int Status;
    XCanPs *CanInstPtr = CanPtr ;
    XCanPs_Config *ConfigPtr;


    ConfigPtr = XCanPs_LookupConfig(DeviceId);
    if (CanInstPtr == NULL) {
        return XST_FAILURE;
    }
    Status = XCanPs_CfgInitialize(CanInstPtr,
            ConfigPtr,
            ConfigPtr->BaseAddr);
    if (Status != XST_SUCCESS) {
        return XST_FAILURE;
    }

    Status = XCanPs_SelfTest(CanInstPtr);
    if (Status != XST_SUCCESS) {
        return XST_FAILURE;
    }


    XCanPs_EnterMode(CanInstPtr, XCANPS_MODE_CONFIG);
    while(XCanPs_GetMode(CanInstPtr) != XCANPS_MODE_CONFIG);

    /*
     * Set baud rate (BRPR and BTR)
     */
    XCanPs_SetBaudRatePrescaler(CanInstPtr, TEST_BRPR_BAUD_PRESCALAR);
    XCanPs_SetBitTiming(CanInstPtr, TEST_BTR_SYNCJUMPWIDTH,
            TEST_BTR_SECOND_TIMESEGMENT,
            TEST_BTR_FIRST_TIMESEGMENT);

    /*
     * Enter normal mode
     */
    XCanPs_EnterMode(CanInstPtr, XCANPS_MODE_NORMAL);
    while(XCanPs_GetMode(CanInstPtr) != XCANPS_MODE_NORMAL);

    return Status;
}

/*****************************************************************************/
/**
*
* MotorControl: Execute motor control test sequence
*
******************************************************************************/
int MotorControl(XCanPs *CanInstPtr)
{
    int Status;
    u64 motor_cmd;
    u64 speed_cmd;


    motor_cmd = MOTOR_TORQUE_CTRL_CMD;
    Status = SendStandardFrame(CanInstPtr,MOTOR_CONTROL_ID,motor_cmd);

    sleep(1);

    /* Wait and display response */
    RecvFrame(CanInstPtr);

    Status = SendExtendedFrame(CanInstPtr,MOTOR_CONTROL_EXTENDED_ID, INCREMENTAL_MODE_CMD);

    sleep(1);

    /* Wait and display response */
    RecvFrame(CanInstPtr);

    CanSendProcess();
    speed_cmd =g_transmit_message;
    Status = SendStandardFrame(CanInstPtr,MOTOR_CONTROL_ID,speed_cmd);
    if (Status != XST_SUCCESS) {
        xil_printf("Failed to set speed command\r\n");
        return Status;
    }
    sleep(1);

    /* Wait and display response */
    RecvFrame(CanInstPtr);

    /* 4. Start motor */
    xil_printf("4. Starting motor...\r\n");

    Status = SendStandardFrame(CanInstPtr,MOTOR_CONTROL_ID,MOTOR_START_CMD);
    if (Status != XST_SUCCESS) {
        xil_printf("Failed to start motor\r\n");
        return Status;
    }
    sleep(1);

    /* Wait and display response */
    RecvFrame(CanInstPtr);

    return XST_SUCCESS;
}

/*****************************************************************************/
/**
*
* SendStandardFrame: Send standard CAN frame
*
******************************************************************************/
void CanSendProcess(void)
{
    // Pack motor control parameters (16-bit values compressed to 8 bytes)
    g_transmit_message[0] = s_p_int >> 8;      // Position high 8 bits
    g_transmit_message[1] = s_p_int & 0xFF;     // Position low 8 bits
    g_transmit_message[2] = s_v_int >> 4;       // Speed high 4 bits
    g_transmit_message[3] = ((s_v_int & 0xF) << 4) + (s_Kp_int >> 8); // Speed low 4 bits + Kp high 4 bits
    g_transmit_message[4] = s_Kp_int & 0xFF;    // Kp low 8 bits
    g_transmit_message[5] = s_Kd_int >> 4;      // Kd high 4 bits
    g_transmit_message[6] = ((s_Kd_int & 0xF) << 4) + (s_c_int >> 8); // Kd low 4 bits + torque high 4 bits
    g_transmit_message[7] = s_c_int & 0xFF;     // Torque low 8 bits

    // Send standard frame (ID: 0x18)
    // SendStandardFrame(&Can0,MOTOR_CONTROL_ID,g_transmit_message);
}

/*************************************************************************
* CanReceiveData: Receive and parse motor status (integrated data parsing)
******************************************************************************/
void CanReceiveData_6(void)
{
    // Position = high 8 bits of byte 1 + low 8 bits of byte 2 (16-bit unsigned)
    motor_position = (g_receive_message[1] << 8) + g_receive_message[2];

    // Velocity = (all of byte 3 + high 4 bits of byte 4) - 2048 (12-bit signed)
    motor_velocity = (int16_t)(((g_receive_message[3] & 0xFF) << 4)
                          + ((g_receive_message[4] & 0xF0) >> 4)) - 2048;

    // Current = (low 4 bits of byte 4 + byte 5) - 2048 (12-bit signed)
    motor_current = (int16_t)(((g_receive_message[4] & 0x0F) << 8)
                          + g_receive_message[5]) - 2048;
}

void CanReceiveData_8(void)
{
    // Position = (16-bit unsigned)
    int16_t position_low;
    int16_t position_high;

    position_low = (g_receive_message[1] << 8) | g_receive_message[2];
    position_high= (g_receive_message[6] << 8) | g_receive_message[7];
    motor_position = (position_high << 16) | position_low;

    // Velocity = (all of byte 3 + high 4 bits of byte 4) - 2048 (12-bit signed)
    motor_velocity = (int16_t)(((g_receive_message[3] & 0xFF) << 4)
                          + ((g_receive_message[4] & 0xF0) >> 4)) - 2048;

    // Current = (low 4 bits of byte 4 + byte 5) - 2048 (12-bit signed)
    motor_current = (int16_t)(((g_receive_message[4] & 0x0F) << 8)
                          + g_receive_message[5]) - 2048;
}

/*****************************************************************************/
/**
*
* SendStandardFrame: Send standard CAN frame (new rules)
* Frame format: t00180000800000000800
* Where: t0018 -> t(frame type)001(motor ID)8(data length)
*        0000800000000800 -> 8 bytes data
*
******************************************************************************/
static int SendStandardFrame(XCanPs *InstancePtr, u32 motor_id, u8* data)
{
    u8 *FramePtr;
    int Index;
    int Status;

    /*
     * Create ID and DLC register values
     * Standard frame ID calculation: motor_id (3 hex digits) + data length(1 hex digit)
     * Example: motor_id=0x001, data length=0x8 -> complete ID=0x0018
     */
    u32 can_id = motor_id ;

    TxFrame[0] = (u32)XCanPs_CreateIdValue(can_id, 0, 0, 0, 0);
    TxFrame[1] = (u32)XCanPs_CreateDlcValue((u32)FRAME_DATA_LENGTH);

    /*
     * Fill data field (8 bytes)
     */

    FramePtr = (u8 *)(&TxFrame[2]);
    for (Index = 0; Index < FRAME_DATA_LENGTH; Index++) {
        *FramePtr++ = (u8)data[Index];
    }

    /*
     * Wait until TX FIFO is empty
     */
    while (XCanPs_IsTxFifoFull(InstancePtr) == TRUE);

    /*
     * Send frame
     */
    Status = XCanPs_Send(InstancePtr, TxFrame);

    /* Print transmitted data */
    xil_printf("Send Standard Frame - Motor ID: 0x%03X, Data: ", motor_id);
    for (Index = 0; Index < 8; Index++) {
        xil_printf("%02X ", data[Index]);
    }
    xil_printf("\r\n");
    return Status;
}

/*****************************************************************************/
/**
*
* SendExtendedFrame: Send extended CAN frame (new rules)
* Frame format: T0000000180000000000000000
* Where: T000000018 -> T(frame type)00000001(motor ID)8(data length)
*        0000000000000000 -> 8 bytes data
*
******************************************************************************/
static int SendExtendedFrame(XCanPs *InstancePtr, u32 motor_id, u8* data)
{
    u8 *FramePtr;
    int Index;
    int Status;

    /*
     * Create extended ID and DLC register values
     * Extended frame ID calculation: motor_id (8 hex digits) + data length(1 hex digit)
     * Example: motor_id=0x00000001, data length=0x8 -> complete ID=0x000000018
     * IDE bit set to 1 indicates extended frame
     */
    u32 extended_can_id = motor_id; // Shift motor ID left by 4 bits, OR with data length 8

    TxFrame[0] = (u32)XCanPs_CreateIdValue((extended_can_id >> 18) & 0x7FF, 1, 1, extended_can_id & 0x3FFFF , 0);
    TxFrame[1] = (u32)XCanPs_CreateDlcValue((u32)FRAME_DATA_LENGTH);

    /*
     * Fill data field (8 bytes data)
     */

    FramePtr = (u8 *)(&TxFrame[2]);
    for (Index = 0; Index < FRAME_DATA_LENGTH; Index++) {
        *FramePtr++ = (u8)data[Index];
    }

    /*
     * Wait until TX FIFO is empty
     */
    while (XCanPs_IsTxFifoFull(InstancePtr) == TRUE);

    /*
     * Send frame
     */
    Status = XCanPs_Send(InstancePtr, TxFrame);

    /* Print transmitted data */
    xil_printf("Send Extended Frame - Motor ID: 0x%08X, Data: ", motor_id);
    for (Index = 0; Index < 8; Index++) {
        xil_printf("%02X ", data[Index]);
    }
    xil_printf("\r\n");

    return Status;
}

static int RecvFrame(XCanPs *InstancePtr)
{
    u8 *FramePtr;
    int Status;
    int Index;
    u32 timeout = 1000000; // Timeout counter

    /*
     * Wait until RX FIFO is not empty (with timeout)
     */
    while (XCanPs_IsRxEmpty(InstancePtr) == TRUE) {
        timeout--;
        if (timeout == 0) {
            xil_printf("Receive Timeout\r\n");
            return XST_FAILURE;
        }
    }

    /*
     * Receive frame
     */
    Status = XCanPs_Recv(InstancePtr, RxFrame);
    if (Status == XST_SUCCESS) {

        /*
         * Parse and print received frame
         */
        u32 id_reg = RxFrame[0];
        u32 dlc_reg = RxFrame[1];

        // Check if it's extended frame
        int is_extended = (id_reg & XCANPS_IDR_IDE_MASK) >> XCANPS_IDR_IDE_SHIFT;

        if (is_extended) {
            // Extended frame ID
            u32 extended_id = (id_reg & XCANPS_IDR_ID2_MASK) >> XCANPS_IDR_ID2_SHIFT;
            xil_printf("Received Extended Frame - ID: 0x%08X\r\n", extended_id);
        } else {
            // Standard frame ID
            u32 standard_id = (id_reg & XCANPS_IDR_ID1_MASK) >> XCANPS_IDR_ID1_SHIFT;
            xil_printf("Received Standard Frame - ID: 0x%03X\r\n", standard_id);
        }

        // Parse and print DLC
        u8 dlc = (dlc_reg & XCANPS_DLCR_DLC_MASK) >> XCANPS_DLCR_DLC_SHIFT;
        xil_printf("  DLC: %d\r\n", dlc);

        // Parse and print data
        xil_printf("  Data: ");
        FramePtr = (u8 *)(&RxFrame[2]);
        for (Index = 0; Index < dlc; Index++) {
            xil_printf("%02X ", FramePtr[Index]);
        }
        xil_printf("\r\n\r\n");

        // Store received data in global buffer
        memcpy(g_receive_message, FramePtr, 8);
    }

    return Status;
}
