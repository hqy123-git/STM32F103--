/**
 ******************************************************************************
 * @file    bsp_usart1.c
 * @brief   USART1 板级支持包: ASRPro 语音模块接口
 *          PA9  = USART1_TX (连接 ASRPro RX)
 *          PA10 = USART1_RX (连接 ASRPro TX)
 *          波特率: 9600, 8 数据位, 无校验, 1 停止位
 *          中断驱动接收
 ******************************************************************************
 */

#include "bsp_usart1.h"
#include "FreeRTOS.h"      /* BaseType_t, pdFALSE */
#include "queue.h"         /* QueueHandle_t, xQueueSendFromISR */

/* xVoiceQueue 定义于 voice_task.c, 声明于 voice_task.h。
 * 此处为避免循环依赖 (voice_task.h → bsp_usart1.h), 单独 extern 声明 */
extern QueueHandle_t xVoiceQueue;

/* 调试用: 串口1 累计收到的字节数 */
volatile uint32_t usart1_rx_total = 0;

/* --- 全局变量 --- */
/* 注意：原来的行缓冲 usart1_rx_buf / usart1_rx_idx / usart1_line_ready
 * 已不再使用；收到一个字节就直接送入 FreeRTOS 队列 (见 voice_task.c 的 xVoiceQueue) */

/**
 * @brief  为 ASRPro 语音模块初始化 USART1
 *         协议变更：ASRPro 直接发 16 进制单字节命令，不再拼行
 * @param  baudrate: 通信速度 (9600)
 * @retval None
 */
void BSP_USART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 使能 GPIOA 与 USART1 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX (复用推挽输出) */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 = USART1_RX (上拉输入, 避免浮空时噪声干扰) */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* USART1 配置 */
    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    /* ⚠️ 中断使能移到 BSP_USART1_EnableRX(), 保证 FreeRTOS 队列创建好后再开中断 */

    /* 使能 USART1 (发送功能立即可用, 接收中断待 EnableRX 开启) */
    USART_Cmd(USART1, ENABLE);
}

/**
 * @brief  使能 USART1 RXNE 接收中断 (FreeRTOS 队列创建好后调用)
 * @retval None
 */
void BSP_USART1_EnableRX(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 使能 RXNE 中断 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    /* NVIC: USART1 中断通道 (抢占 3, 子 1)
     *  优先级必须 >= configMAX_SYSCALL_INTERRUPT_PRIORITY (0xBF)
     *  即原始值 >= 191, 对应 NVIC_PriorityGroup_2 下抢占=3, 子=1 → 0xD0 */
    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief  通过 USART1 发送单个字节
 * @param  ch: 要发送的字符
 * @retval None
 */
void BSP_USART1_SendByte(uint8_t ch)
{
    USART_SendData(USART1, ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

/**
 * @brief  通过 USART1 发送以空字符结尾的字符串
 * @param  str: 要发送的字符串
 * @retval None
 */
void BSP_USART1_SendString(const char *str)
{
    while (*str) {
        BSP_USART1_SendByte((uint8_t)(*str++));
    }
}

/**
 * @brief  USART1 RXNE 中断处理函数。
 *         每收到一个字节，就直接从中断发送到 xVoiceQueue，
 *         VoiceTask 按字节值判断动作 (1=抓取, 2=释放, 3=复位)。
 * @note   xVoiceQueue 已在 voice_task.c 的 Voice_Init() 中创建。
 */
void BSP_USART1_RX_ISR(void)
{
    uint8_t ch;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    BaseType_t xResult;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        ch = (uint8_t)USART_ReceiveData(USART1);

        /* 调试: 累计收到的字节数 +1 */
        usart1_rx_total++;

        /* 收到一个字节就直接入队, 交给 VoiceTask 判断 */
        if (xVoiceQueue != NULL) {
            xResult = xQueueSendFromISR(xVoiceQueue, &ch, &xHigherPriorityTaskWoken);
            (void)xResult;  /* 队列满时丢弃 (errQUEUE_FULL), 累计值仍可用于调试 */
        }

        /* 若有更高优先级任务被唤醒, 请求上下文切换 */
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}