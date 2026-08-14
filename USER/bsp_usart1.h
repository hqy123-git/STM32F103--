/**
 ******************************************************************************
 * @file    bsp_usart1.h
 * @brief   USART1 (ASRPro 语音模块) 板级支持包头文件
 * @note    PA9=TX, PA10=RX, 9600 波特, 8N1, 中断接收
 ******************************************************************************
 */

#ifndef __BSP_USART1_H
#define __BSP_USART1_H

#include "stm32f10x.h"

/* 调试: 串口1 累计收到的字节数（在 ISR 中自增） */
extern volatile uint32_t usart1_rx_total;

/* 导出函数 */
void BSP_USART1_Init(uint32_t baudrate);     /* GPIO/USART 配置 (不开中断) */
void BSP_USART1_EnableRX(void);              /* 使能 RXNE 中断 + NVIC */
void BSP_USART1_SendByte(uint8_t ch);
void BSP_USART1_SendString(const char *str);
void BSP_USART1_RX_ISR(void);

#endif /* __BSP_USART1_H */