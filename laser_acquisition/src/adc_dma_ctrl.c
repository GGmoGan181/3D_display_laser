/* ------------------------------------------------------------ */
/*				Include File Definitions						*/
/* ------------------------------------------------------------ */

#include "adc_dma_ctrl.h"
#include "xil_printf.h"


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
 * Function declaration
 */
void wait_for_uart_ready(XUartPs *UartInstance);

/*
 * Initialize DMA, collect ADC data and send via UART
 * 降低采样率版本：减少采样点数，增加延时
 *
 * @param UartInstance is UART pointer
 * @param InstancePtr is GIC pointer
 */
int XAxiDma_Adc_Uart(XUartPs *UartInstance, XScuGic *InstancePtr)
{
    int Status;
    char info_msg[64];

    s2mm_flag = 1;

    // Initialize DMA
    Status = XAxiDma_Initial(DMA_DEV_ID, S2MM_INTR_ID, &AxiDma, InstancePtr);
    if (Status != XST_SUCCESS) {
        return Status;
    }

    // Send configuration info
    snprintf(info_msg, sizeof(info_msg),
             "Low Rate Mode: %d samples, %d ms interval\r\n",
             ADC_CAPTURELEN, BETWEEN_SAMPLE_DELAY/1000);
    XUartPs_Send(UartInstance, (u8*)info_msg, strlen(info_msg));
    wait_for_uart_ready(UartInstance);



    return XST_SUCCESS;
}

/*
 * 等待UART发送完成
 */
void wait_for_uart_ready(XUartPs *UartInstance)
{
    // 简单延时等待UART发送完成
    usleep(10000);
}

/*
 * 简化可靠的发送函数 - 修复数据格式问题
 */
void send_adc_data_simple(XUartPs *UartInstance, u8 *data, int length)
{
    char line_buffer[80];  // 行缓冲区
    int i, pos;

    // 发送样本头
    static int sample_count = 0;
    char header[50];
    int header_len = snprintf(header, sizeof(header),
                            "\r\n--- Sample #%d ---\r\n", sample_count++);
    XUartPs_Send(UartInstance, (u8*)header, header_len);
    wait_for_uart_ready(UartInstance);

    // 分批发送数据，每行10个点（减少每行数据量）
    for(i = 0; i < length; i += 10) {
        pos = 0;
        int items_this_line = (length - i) > 10 ? 10 : (length - i);

        // 构建一行数据
        for(int j = 0; j < items_this_line; j++) {
            pos += snprintf(line_buffer + pos, sizeof(line_buffer) - pos,
                          "%3d", data[i + j]);
            if (j < items_this_line - 1) {
                line_buffer[pos++] = ' ';
            }
        }
        line_buffer[pos++] = '\r';
        line_buffer[pos++] = '\n';
        line_buffer[pos] = '\0';

        // 发送整行
        XUartPs_Send(UartInstance, (u8*)line_buffer, pos);

        // 等待行发送完成 - 增加行间延时
        usleep(UART_LINE_DELAY);  // 20ms延时
    }

    // 发送结束标记
    const char *end_msg = "--- End ---\r\n";
    XUartPs_Send(UartInstance, (u8*)end_msg, strlen(end_msg));
    wait_for_uart_ready(UartInstance);
}

/*
 * 可选：二进制格式发送（更高效）
 */
void send_adc_data_binary(XUartPs *UartInstance, u8 *data, int length)
{
    // 发送开始前等待
    wait_for_uart_ready(UartInstance);

    // 二进制协议：
    // [Start Marker: 0xAA 0x55] [Length High] [Length Low] [Data...] [End Marker: 0x55 0xAA]

    // Start marker
    u8 start_marker[2] = {0xAA, 0x55};
    XUartPs_Send(UartInstance, start_marker, 2);

    // Data length (2 bytes, big-endian)
    u8 len_bytes[2] = {(length >> 8) & 0xFF, length & 0xFF};
    XUartPs_Send(UartInstance, len_bytes, 2);

    // 分批发送原始ADC数据，避免UART缓冲区溢出
    int chunk_size = 16; // 每次发送16字节
    for(int i = 0; i < length; i += chunk_size) {
        int send_size = (length - i) > chunk_size ? chunk_size : (length - i);
        XUartPs_Send(UartInstance, data + i, send_size);
        usleep(5000); // 5ms延时
    }

    // End marker
    u8 end_marker[2] = {0x55, 0xAA};
    XUartPs_Send(UartInstance, end_marker, 2);

    wait_for_uart_ready(UartInstance);
}

/*
 * This is ADC sample function, use it and start sample ADC data
 *
 * @param adc_addr ADC base address
 * @param adc_len is sample length in ADC data width
 */
void ad9280_sample(u32 adc_addr, u32 adc_len)
{
    /* provide length to AD9280 module */
    AD9280_SAMPLE_mWriteReg(adc_addr, AD9280_LENGTH, adc_len);
    /* start sample AD9280 */
    AD9280_SAMPLE_mWriteReg(adc_addr, AD9280_START, 1);
}

/*
 * Initialize DMA and connect interrupt to handler, open s2mm interrupt
 *
 * @param DeviceId    DMA device id
 * @param IntrID      DMA interrupt id
 * @param XAxiDma     DMA pointer
 * @param InstancePtr GIC pointer
 */
int XAxiDma_Initial(u16 DeviceId, u16 IntrID, XAxiDma *XAxiDma, XScuGic *InstancePtr)
{
    XAxiDma_Config *CfgPtr;
    int Status;

    /* Initialize the XAxiDma device. */
    CfgPtr = XAxiDma_LookupConfig(DeviceId);
    if (!CfgPtr) {
        xil_printf("No config found for %d\r\n", DeviceId);
        return XST_FAILURE;
    }

    Status = XAxiDma_CfgInitialize(XAxiDma, CfgPtr);
    if (Status != XST_SUCCESS) {
        xil_printf("Initialization failed %d\r\n", Status);
        return XST_FAILURE;
    }

    Status = XScuGic_Connect(InstancePtr, IntrID,
            (Xil_ExceptionHandler)Dma_Interrupt_Handler,
            (void *)XAxiDma);

    if (Status != XST_SUCCESS) {
        return Status;
    }

    XScuGic_Enable(InstancePtr, IntrID);

    /* Disable MM2S interrupt, Enable S2MM interrupt */
    XAxiDma_IntrEnable(XAxiDma, XAXIDMA_IRQ_IOC_MASK,
            XAXIDMA_DEVICE_TO_DMA);
    XAxiDma_IntrDisable(XAxiDma, XAXIDMA_IRQ_ALL_MASK,
            XAXIDMA_DMA_TO_DEVICE);

    return XST_SUCCESS;
}

/*
 * DMA interrupt handler
 * Check interrupt status and assert s2mm flag
 */
void Dma_Interrupt_Handler(void *CallBackRef)
{
    XAxiDma *XAxiDmaPtr;
    XAxiDmaPtr = (XAxiDma *) CallBackRef;

    int s2mm_sr;

    s2mm_sr = XAxiDma_IntrGetIrq(XAxiDmaPtr, XAXIDMA_DEVICE_TO_DMA);

    if (s2mm_sr & XAXIDMA_IRQ_IOC_MASK)
    {
        /* Clear interrupt */
        XAxiDma_IntrAckIrq(XAxiDmaPtr, XAXIDMA_IRQ_IOC_MASK,
                XAXIDMA_DEVICE_TO_DMA);
        /* Invalidate the Data cache for the given address range */
        Xil_DCacheInvalidateRange((INTPTR)DmaRxBuffer, ADC_CAPTURELEN);

        s2mm_flag = 1;
    }
}
