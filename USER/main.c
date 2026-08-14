/**
 ******************************************************************************
 * @file    main.c
 * @brief   六自由度机械臂主程序入口
 *          STM32F103RCT6 + 标准外设库 + FreeRTOS V9
 *
 *          时钟: 72 MHz (HSE=8 MHz, PLL x9)
 *          中断: 优先级分组 2 (2 位抢占优先级, 2 位子优先级)
 ******************************************************************************
 */

#include "main.h"

/**
 * @brief  配置系统时钟为 72 MHz
 *         HSE = 8 MHz 外部晶振
 *         PLL = HSE x 9 = 72 MHz
 *         AHB = 72 MHz, APB1 = 36 MHz, APB2 = 72 MHz
 * @retval None
 */
void SystemClock_Config(void)
{
    ErrorStatus HSEStartUpStatus;

    /* 复位 RCC 配置 */
    RCC_DeInit();

    /* 使能 HSE (外部 8 MHz 晶振) */
    RCC_HSEConfig(RCC_HSE_ON);

    /* 等待 HSE 就绪 */
    HSEStartUpStatus = RCC_WaitForHSEStartUp();
    if (HSEStartUpStatus == SUCCESS) {

        /* 使能预取指缓存 */
        FLASH_PrefetchBufferCmd(FLASH_PrefetchBuffer_Enable);

        /* Flash 延迟: 72 MHz 下需要 2 个等待周期 */
        FLASH_SetLatency(FLASH_Latency_2);

        /* AHB 时钟 = 系统时钟 = 72 MHz */
        RCC_HCLKConfig(RCC_SYSCLK_Div1);

        /* APB2 时钟 = HCLK = 72 MHz */
        RCC_PCLK2Config(RCC_HCLK_Div1);

        /* APB1 时钟 = HCLK / 2 = 36 MHz (最大 36 MHz) */
        RCC_PCLK1Config(RCC_HCLK_Div2);

        /* PLL 配置: HSE x 9 = 72 MHz */
        RCC_PLLConfig(RCC_PLLSource_HSE_Div1, RCC_PLLMul_9);

        /* 使能 PLL */
        RCC_PLLCmd(ENABLE);

        /* 等待 PLL 锁定 */
        while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET);

        /* 选择 PLL 作为系统时钟 */
        RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);

        /* 等待 PLL 成为系统时钟 */
        while (RCC_GetSYSCLKSource() != 0x08);
    }
}

/**
 * @brief  板级外设初始化 (GPIO + 外设寄存器配置, 不开中断)
 *         NVIC 优先级分组、LED2 (PA8)、USART1、CAN1、限位开关 GPIO/EXTI 线
 *         ⚠️ USART1 RXNE 和 EXTI 限位中断在此处不使能,
 *         待 FreeRTOS 对象创建好后在 main() 中调用 EnableRX/EnableEXTI
 * @retval None
 */
void Board_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* NVIC: 2 位抢占优先级, 2 位子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /* 系统滴答: SysTick 供 FreeRTOS 滴答使用 (由移植层处理) */

    /* ================ LED2: PA8, 推挽输出, 默认高电平(熄灭) ================ */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);  /* PA 口时钟 (如已打开也可重复调用) */

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;       /* 推挽输出 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_SetBits(GPIOA, GPIO_Pin_8);                          /* 默认熄灭: 进入VoiceTask后点亮 */

    /* 初始化外设 (GPIO + 寄存器配置, 不开中断) */
    BSP_USART1_Init(9600);          /* USART1: ASRPro 语音模块 */
    BSP_CAN_Init(CAN_BAUDRATE_500K);/* CAN1: TJA1050, 500 kbps */
    BSP_Limit_Init();               /* 限位开关: PA0~PA4 EXTI 线连接 */
}

/**
 * @brief  主函数入口
 *
 *          执行顺序:
 *            1. 配置系统时钟为 72 MHz
 *            2. 板级外设寄存器初始化 (不开中断)
 *            3. 创建 FreeRTOS 对象 (队列、信号量、任务)
 *            4. 打开外设中断 (保证 FromISR API 的句柄有效)
 *            5. 启动 FreeRTOS 调度器
 *
 * @retval int (永不返回)
 */
int main(void)
{
    /* 1. 系统时钟: 72 MHz */
    SystemClock_Config();

    /* 2. 板级外设: GPIO + USART1 + CAN1 + EXTI (未开中断) */
    Board_Init();

    /* 3. 创建 FreeRTOS 对象 (队列、信号量、任务) */
    Voice_Init();

    /* 4. 创建好队列/信号量后才打开外设中断,
          保证 ISR 中调用 FromISR API 时句柄有效 */
    BSP_USART1_EnableRX();
    BSP_Limit_EnableEXTI();

    /* 5. 启动 FreeRTOS 调度器 (永不返回) */
    vTaskStartScheduler();

    /* 理论上永远不会执行到此处 */
    while (1);
}