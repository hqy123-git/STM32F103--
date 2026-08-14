﻿/**
 ******************************************************************************
 * @file    stm32f10x_it.c
 * @brief   Main Interrupt Service Routines
 *          6-DOF robotic arm: USART1 (voice), EXTI0-4 (limit switches), CAN
 ******************************************************************************
 */

#include "stm32f10x_it.h"
#include "bsp_usart1.h"
#include "voice_task.h"
#include "FreeRTOS.h"
#include "task.h"

/******************************************************************************/
/*            Cortex-M3 Processor Exceptions Handlers                         */
/******************************************************************************/

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    while (1)
    {
    }
}

void DebugMon_Handler(void)
{
}

/******************************************************************************/
/*                 STM32F10x Peripherals Interrupt Handlers                   */
/******************************************************************************/

/**
 * @brief  USART1 RXNE interrupt handler
 *         Assembles characters into line buffer.
 *         When '\n' received, sends the line to xVoiceQueue.
 */
void USART1_IRQHandler(void)
{
    /* ASRPro 单字节模式: 收到字节就直接入队交给 VoiceTask */
    BSP_USART1_RX_ISR();
}

/**
 * @brief  EXTI0 IRQ handler (PA0 = J1 limit switch)
 *         Gives xLimitSemaphore to trigger emergency stop in monitor task.
 */
void EXTI0_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (EXTI_GetITStatus(EXTI_Line0) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line0);

        if (xLimitSemaphore != NULL) {
            xSemaphoreGiveFromISR(xLimitSemaphore, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * @brief  EXTI1 IRQ handler (PA1 = J2 limit switch)
 */
void EXTI1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (EXTI_GetITStatus(EXTI_Line1) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line1);

        if (xLimitSemaphore != NULL) {
            xSemaphoreGiveFromISR(xLimitSemaphore, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * @brief  EXTI2 IRQ handler (PA2 = J3 limit switch)
 */
void EXTI2_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (EXTI_GetITStatus(EXTI_Line2) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line2);

        if (xLimitSemaphore != NULL) {
            xSemaphoreGiveFromISR(xLimitSemaphore, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * @brief  EXTI3 IRQ handler (PA3 = J4 limit switch)
 */
void EXTI3_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (EXTI_GetITStatus(EXTI_Line3) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line3);

        if (xLimitSemaphore != NULL) {
            xSemaphoreGiveFromISR(xLimitSemaphore, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * @brief  EXTI4 IRQ handler (PA4 = J5 limit switch)
 */
void EXTI4_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (EXTI_GetITStatus(EXTI_Line4) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line4);

        if (xLimitSemaphore != NULL) {
            xSemaphoreGiveFromISR(xLimitSemaphore, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * @brief  CAN1 RX0 interrupt handler: drains RX FIFO to prevent overflow
 * @note   Received data is discarded for now; add protocol handling when needed
 * @note   STM32F103 HD devices share CAN1 RX0 with USB LP, thus the name
 *         USB_LP_CAN1_RX0_IRQHandler must match startup_stm32f10x_hd.s
 */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    CanRxMsg RxMessage;

    while (CAN_GetITStatus(CAN1, CAN_IT_FMP0) != RESET) {
        CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);
        CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);
    }
}

/******************************************************************************/
/*            FreeRTOS Hook Functions                                         */
/******************************************************************************/

/**
 * @brief  FreeRTOS malloc failed hook
 *         Called when pvPortMalloc() returns NULL
 */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;);
}

/**
 * @brief  FreeRTOS stack overflow hook
 *         Called when a task's stack overflows
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;);
}