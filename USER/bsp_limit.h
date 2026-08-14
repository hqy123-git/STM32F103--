/**
 ******************************************************************************
 * @file    bsp_limit.h
 * @brief   限位开关板级支持包头文件 (KW-113Z)
 *          PA0=J1, PA1=J2, PA2=J3, PA3=J4, PA4=J5 (J6 无限位)
 *          配置: GPIO_Mode_IPU, EXTI_Trigger_Falling (低电平 = 触发)
 ******************************************************************************
 */

#ifndef __BSP_LIMIT_H
#define __BSP_LIMIT_H

#include "stm32f10x.h"

/* 关节到引脚的映射 */
#define LIMIT_J1_PIN    GPIO_Pin_0   /* PA0 */
#define LIMIT_J2_PIN    GPIO_Pin_1   /* PA1 */
#define LIMIT_J3_PIN    GPIO_Pin_2   /* PA2 */
#define LIMIT_J4_PIN    GPIO_Pin_3   /* PA3 */
#define LIMIT_J5_PIN    GPIO_Pin_4   /* PA4 */

#define LIMIT_PORT      GPIOA
#define LIMIT_EXTI_LINE_ALL  (EXTI_Line0 | EXTI_Line1 | EXTI_Line2 | EXTI_Line3 | EXTI_Line4)

/* 导出函数 */
void BSP_Limit_Init(void);                /* GPIO + EXTI 线配置 (不开中断) */
void BSP_Limit_EnableEXTI(void);          /* 使能 EXTI 线 + NVIC */

/**
 * @brief  检查指定关节的限位开关是否被触发
 * @param  joint_id: 关节编号 (1-5, 对应 J1-J5)
 * @retval 1 = 已触发 (低电平), 0 = 未触发 (高电平)
 */
uint8_t Limit_IsTriggered(uint8_t joint_id);

#endif /* __BSP_LIMIT_H */