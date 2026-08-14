/**
 ******************************************************************************
 * @file    main.h
 * @brief   主程序头文件: 系统初始化函数声明
 ******************************************************************************
 */

#ifndef __MAIN_H
#define __MAIN_H

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "bsp_usart1.h"
#include "bsp_can.h"
#include "bsp_emm42.h"
#include "bsp_limit.h"
#include "motion.h"
#include "voice_task.h"

/* 系统时钟配置 */
void SystemClock_Config(void);

/* 板级外设初始化 */
void Board_Init(void);

#endif /* __MAIN_H */