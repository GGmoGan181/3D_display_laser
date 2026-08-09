#ifndef ADC_DMA_CTRL_H_
#define ADC_DMA_CTRL_H_

/* ------------------------------------------------------------ */
/*				Include File Definitions						*/
/* ------------------------------------------------------------ */

#include "math.h"
#include "xscugic.h"
#include "ad9280_sample.h"
#include "xaxidma.h"
#include "sleep.h"
#include "xuartps.h"
#include "string.h"

/*
 * DMA redefines
 */
#define MAX_DMA_LEN         0x800000      /* DMA max length in byte */
#define DMA_DEV_ID          XPAR_AXIDMA_0_DEVICE_ID
#define S2MM_INTR_ID        XPAR_FABRIC_AXI_DMA_0_S2MM_INTROUT_INTR

/*
 * ADC defines - 降低采样点数
 */
#define AD9280_BASE         XPAR_AD9280_SAMPLE_0_S00_AXI_BASEADDR
#define AD9280_START        AD9280_SAMPLE_S00_AXI_SLV_REG0_OFFSET
#define AD9280_LENGTH       AD9280_SAMPLE_S00_AXI_SLV_REG1_OFFSET
#define ADC_CAPTURELEN      100             /* 降低采样点数*/
#define ADC_COE             1             /* ADC coefficient */
#define ADC_BYTE            1             /* ADC data byte number */
#define ADC_BITS            8

/*
 * 延时参数定义
 */
#define UART_LINE_DELAY     200         /* 每行数据发送后延时 */
#define BETWEEN_SAMPLE_DELAY   0       /* 采样间隔 */

/*
 * Function defines
 */
int XAxiDma_Adc_Uart(XUartPs *UartInstance, XScuGic *InstancePtr);
int XAxiDma_Initial(u16 DeviceId, u16 IntrID, XAxiDma *XAxiDma, XScuGic *InstancePtr);
void Dma_Interrupt_Handler(void *CallBackRef);
void ad9280_sample(u32 adc_addr, u32 adc_len);
void send_adc_data_simple(XUartPs *UartInstance, u8 *data, int length);

#endif /* ADC_DMA_CTRL_H_ */
