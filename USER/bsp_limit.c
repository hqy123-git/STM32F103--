﻿/**
 ******************************************************************************
 * @file    bsp_limit.c
 * @brief   限位开关板级支持包: GPIO 上拉输入, EXTI 下降沿触发
 *          J1=PA0, J2=PA1, J3=PA2, J4=PA3, J5=PA4
 *          触发: 低电平 (下降沿) = 到达限位
 ******************************************************************************
 */

#include "bsp_limit.h"

/* 关节 1-5 的静态引脚查找表 */
static const uint16_t limit_pins[5] = {
    LIMIT_J1_PIN,   /* J1 */
    LIMIT_J2_PIN,   /* J2 */
    LIMIT_J3_PIN,   /* J3 */
    LIMIT_J4_PIN,   /* J4 */
    LIMIT_J5_PIN    /* J5 */
};

/**
 * @brief  初始化限位开关 GPIO 与 EXTI
 *         PA0~PA4: 上拉输入 (IPU), 下降沿外部中断
 * @retval None
 */
void BSP_Limit_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    EXTI_InitTypeDef  EXTI_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 使能 GPIOA 与 AFIO 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);

    /* PA0~PA4: 上拉输入 */
    GPIO_InitStructure.GPIO_Pin   = LIMIT_J1_PIN | LIMIT_J2_PIN | LIMIT_J3_PIN |
                                    LIMIT_J4_PIN | LIMIT_J5_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;   /* 上拉: 空闲=高, 触发=低 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LIMIT_PORT, &GPIO_InitStructure);

    /* 将 PA0~PA4 EXTI 线连接到 GPIOA (连接操作不打开中断) */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource1);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource2);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource3);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource4);

    /* ⚠️ EXTI 中断线使能和 NVIC 使能移到 BSP_Limit_EnableEXTI()
       保证 FreeRTOS 信号量创建好后再开中断 */
}

/**
 * @brief  使能 EXTI 限位中断线 + NVIC 通道 (FreeRTOS 信号量创建好后调用)
 * @retval None
 */
void BSP_Limit_EnableEXTI(void)
{
    EXTI_InitTypeDef  EXTI_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* EXTI: 下降沿触发, 线 0-4 */
    EXTI_InitStructure.EXTI_Line    = EXTI_Line0;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = EXTI_Line1;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = EXTI_Line2;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = EXTI_Line3;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = EXTI_Line4;
    EXTI_Init(&EXTI_InitStructure);

    /* NVIC: EXTI0 ~ EXTI4 中断通道 (抢占 3, 子 0)
     *  优先级必须 >= configMAX_SYSCALL_INTERRUPT_PRIORITY (0xBF)
     *  即原始值 >= 191, 对应 NVIC_PriorityGroup_2 下抢占=3, 子=0 → 0xC0 */
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;

    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI1_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI2_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI4_IRQn;
    NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief  读取指定关节的限位开关状态
 * @param  joint_id: 关节编号 1-5 (J1-J5)
 * @retval 1 = 已触发 (低电平), 0 = 未触发 (高电平)
 */
uint8_t Limit_IsTriggered(uint8_t joint_id)
{
    uint16_t pin;

    if (joint_id < 1 || joint_id > 5) return 0;

    pin = limit_pins[joint_id - 1];

    /* IPU 模式: 低 = 开关闭合 (触发), 高 = 断开 */
    if (GPIO_ReadInputDataBit(LIMIT_PORT, pin) == Bit_RESET) {
        return 1;
    }
    return 0;
}