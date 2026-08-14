/**
 ******************************************************************************
 * @file    voice_task.h
 * @brief   语音命令处理任务头文件
 *          通过 xVoiceQueue 接收 ASRPro 字符串, 分发动作
 ******************************************************************************
 */

#ifndef __VOICE_TASK_H
#define __VOICE_TASK_H

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "bsp_usart1.h"
#include "motion.h"

/* 语音队列定义（单字节模式: ASRPro 直接发 16 进制单字节命令 */
#define VOICE_QUEUE_LENGTH   32
#define VOICE_ITEM_SIZE      sizeof(uint8_t)

/* 语音命令字节定义 */
#define VOICE_CMD_GRIP     0x01  /* 抓取 */
#define VOICE_CMD_RELEASE  0x02  /* 释放 */
#define VOICE_CMD_RESET    0x03  /* 复位 */

/* 导出 FreeRTOS 句柄 */
extern QueueHandle_t xVoiceQueue;
extern SemaphoreHandle_t xLimitSemaphore;

/* 导出函数 */

/**
 * @brief  初始化语音任务资源 (队列、任务创建)
 * @retval None
 */
void Voice_Init(void);

/**
 * @brief  语音命令任务入口
 * @param  pvParameters: 未使用
 * @retval None
 */
void VoiceTask(void *pvParameters);

/**
 * @brief  限位监视任务入口
 *         在 xLimitSemaphore 上等待, 然后调用 EmergencyStop()
 * @param  pvParameters: 未使用
 * @retval None
 */
void LimitMonitorTask(void *pvParameters);

#endif /* __VOICE_TASK_H */