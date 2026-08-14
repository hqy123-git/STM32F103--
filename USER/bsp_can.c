﻿/**
 ******************************************************************************
 * @file    bsp_can.c
 * @brief   CAN1 板级支持包: TJA1050 收发器, 500 kbps 扩展帧
 *          PA11 = CAN1_RX, PA12 = CAN1_TX
 *          实现数据包拆分与 Emm42 命令的校验和
 ******************************************************************************
 */

#include "bsp_can.h"
#include "FreeRTOS.h"
#include "task.h"    /* vTaskDelay */


/**
 * @brief  计算 8 位校验和 (简单求和, 保留低字节)
 * @param  data: 字节数组
 * @param  len: 字节数
 * @retval 8 位校验和
 */
uint8_t calc_checksum(uint8_t *data, uint8_t len)
{
    uint8_t sum = 0;
    uint8_t i;
    for (i = 0; i < len; i++) {
        sum += data[i];
    }
    return sum;
}

/**
 * @brief  以指定波特率初始化 CAN1 (500 kbps)
 * @param  baudrate: 目标波特率 (bps)
 * @retval None
 */
/**
 * @brief  将 tq 数转换为 STM32 标准库宏值
 *         BS1: 1→0, 2→1, ..., 16→15
 *         BS2: 1→0, 2→1, ...,  8→7
 *         SJW: 1→0, 2→1, 3→2, 4→3
 */
#define BS1_TO_CAN(x)  ((uint8_t)((x) - 1))
#define BS2_TO_CAN(x)  ((uint8_t)((x) - 1))
#define SJW_TO_CAN(x)  ((uint8_t)((x) - 1))

void BSP_CAN_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    CAN_InitTypeDef   CAN_InitStructure;
    CAN_FilterInitTypeDef CAN_FilterInitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    /* 使能 GPIOA 和 CAN1 时钟, AFIO 用于引脚重映射 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    /* PA11 = CAN1_RX (上拉输入) */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA12 = CAN1_TX (复用推挽输出) */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 默认 500 kbps: BS1=15, BS2=2, SJW=1, 预分频=4
     * 公式: 36M / (4 × (1+15+2)) = 36M/72 = 500 kbps */
    (void)baudrate;
    CAN_SwitchBaudrate(4, 15, 2);

    /* 配置 CAN1 滤波器: 接收所有扩展帧 (过滤器旁路) */
    CAN_FilterInitStructure.CAN_FilterIdHigh         = 0x0000;
    CAN_FilterInitStructure.CAN_FilterIdLow          = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdHigh     = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdLow      = 0x0000;
    CAN_FilterInitStructure.CAN_FilterFIFOAssignment  = CAN_FIFO0;
    CAN_FilterInitStructure.CAN_FilterNumber          = 0;
    CAN_FilterInitStructure.CAN_FilterMode            = CAN_FilterMode_IdMask;
    CAN_FilterInitStructure.CAN_FilterScale           = CAN_FilterScale_32bit;
    CAN_FilterInitStructure.CAN_FilterActivation      = ENABLE;
    CAN_FilterInit(&CAN_FilterInitStructure);

    /* NVIC: CAN1 RX0 中断 (可选, 供将来使用) */
    NVIC_InitStructure.NVIC_IRQChannel                   = USB_LP_CAN1_RX0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    }

/**
 * @brief  重新初始化 CAN1 滤波器为旁路模式 (接收所有帧)
 *         CAN_DeInit() 会复位滤波器, 切换波特率后须调用此函数恢复
 * @retval None
 */
static void CAN_ReinitFilter(void)
{
    CAN_FilterInitTypeDef CAN_FilterInitStructure;

    CAN_FilterInitStructure.CAN_FilterIdHigh         = 0x0000;
    CAN_FilterInitStructure.CAN_FilterIdLow          = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdHigh     = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdLow      = 0x0000;
    CAN_FilterInitStructure.CAN_FilterFIFOAssignment  = CAN_FIFO0;
    CAN_FilterInitStructure.CAN_FilterNumber          = 0;
    CAN_FilterInitStructure.CAN_FilterMode            = CAN_FilterMode_IdMask;
    CAN_FilterInitStructure.CAN_FilterScale           = CAN_FilterScale_32bit;
    CAN_FilterInitStructure.CAN_FilterActivation      = ENABLE;
    CAN_FilterInit(&CAN_FilterInitStructure);
}

/**
 * @brief  动态切换 CAN 波特率 (保持其他配置不变, 仅修改时序)
 * @param  prescaler: 预分频值 (1-1024)
 * @param  bs1_tq: BS1 段时间 (1-16 tq)
 * @param  bs2_tq: BS2 段时间 (1-8 tq)
 * @retval None
 */
void CAN_SwitchBaudrate(uint16_t prescaler, uint8_t bs1_tq, uint8_t bs2_tq)
{
    CAN_InitTypeDef CAN_InitStructure;

    CAN_DeInit(CAN1);
    CAN_StructInit(&CAN_InitStructure);
    CAN_InitStructure.CAN_TTCM       = DISABLE;
    CAN_InitStructure.CAN_ABOM       = ENABLE;    /* 自动离线恢复 */
    CAN_InitStructure.CAN_AWUM       = DISABLE;
    CAN_InitStructure.CAN_NART       = DISABLE;
    CAN_InitStructure.CAN_RFLM       = DISABLE;
    CAN_InitStructure.CAN_TXFP       = DISABLE;
    CAN_InitStructure.CAN_Mode       = CAN_Mode_Normal;

    CAN_InitStructure.CAN_SJW        = SJW_TO_CAN(1);
    CAN_InitStructure.CAN_BS1        = BS1_TO_CAN(bs1_tq);
    CAN_InitStructure.CAN_BS2        = BS2_TO_CAN(bs2_tq);
    CAN_InitStructure.CAN_Prescaler  = prescaler;
    CAN_Init(CAN1, &CAN_InitStructure);

    /* DeInit 会清除滤波器, 重新配置为旁路模式 */
    CAN_ReinitFilter();

    /* 恢复 CAN RX0 中断使能 (DeInit/Init 会清除中断配置) */
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
}

/* =====================================================
 * 调试用: CAN 回环自检
 * 上电后发送 10 条测试帧，每条发送后尝试从 FIFO0 读回
 * 结果: 全部读到 = STM32 CAN 控制器正常
 *       有任何一条读不到 = 波特率/时序配置或硬件有问题
 * 返回值: 0 = 自检通过, 非0 = 失败(返回失败次数)
 * ===================================================== */
uint8_t CAN_SelfTest(void)
{
    uint8_t  i, fail = 0;
    uint32_t ext_id;
    uint8_t  data[8];

    /* 临时切到回环模式 */
    CAN_InitTypeDef CAN_InitStructure;
    CAN_StructInit(&CAN_InitStructure);
    CAN_InitStructure.CAN_TTCM       = DISABLE;
    CAN_InitStructure.CAN_ABOM       = ENABLE;   /* 自动离线恢复 */
    CAN_InitStructure.CAN_AWUM       = DISABLE;
    CAN_InitStructure.CAN_NART       = DISABLE;
    CAN_InitStructure.CAN_RFLM       = DISABLE;
    CAN_InitStructure.CAN_TXFP       = DISABLE;
    CAN_InitStructure.CAN_Mode       = CAN_Mode_LoopBack;  /* 回环: 自发自收 */
    CAN_InitStructure.CAN_SJW        = CAN_SJW_1tq;
    CAN_InitStructure.CAN_BS1        = CAN_BS1_15tq;
    CAN_InitStructure.CAN_BS2        = CAN_BS2_2tq;
    CAN_InitStructure.CAN_Prescaler  = 4;        /* 500 kbps */
    CAN_Init(CAN1, &CAN_InitStructure);

    /* 禁用 RX0 中断, 避免 ISR 抢先清空 FIFO 导致回环误判失败 */
    CAN_ITConfig(CAN1, CAN_IT_FMP0, DISABLE);

    /* 发送 10 帧测试 */
    for (i = 0; i < 10; i++) {
        uint32_t wt;
        CanRxMsg rx;

        ext_id = CAN_EXT_ID(1, 0);               /* 节点1, 包0 */
        data[0] = 0xF6;                           /* 速度命令码 */
        data[1] = 0x01;                           /* 方向 */
        data[2] = 0x00; data[3] = 0x64;           /* 速度=100 */
        data[4] = 0x14;                           /* acc=20 */
        data[5] = 0x00;                           /* sync */
        data[6] = i;                              /* 序号, 便于观察 */
        data[7] = 0x00;

        if (can_send_ext_data(ext_id, data, 8) != 0) {
            fail++;                /* 发送邮箱一直忙 => 硬件异常 */
            continue;
        }

        /* 等回环收到 (超时保护) */
        wt = 0xFFFF;
        while (CAN_MessagePending(CAN1, CAN_FIFO0) == 0 && wt > 0) wt--;
        if (wt == 0) fail++;       /* 收不到 => 波特率/时序不对 */

        /* 把 FIFO 里的消息读掉, 避免溢出 */
        if (CAN_MessagePending(CAN1, CAN_FIFO0) > 0) {
            CAN_Receive(CAN1, CAN_FIFO0, &rx);
        }
    }

    /* 恢复正常模式 (显式设置全部位定时, 避免隐含依赖), 并恢复 RX0 中断使能 */
    CAN_InitStructure.CAN_Mode       = CAN_Mode_Normal;
    CAN_InitStructure.CAN_SJW        = CAN_SJW_1tq;
    CAN_InitStructure.CAN_BS1        = CAN_BS1_15tq;
    CAN_InitStructure.CAN_BS2        = CAN_BS2_2tq;
    CAN_InitStructure.CAN_Prescaler  = 4;        /* 500 kbps */
    CAN_Init(CAN1, &CAN_InitStructure);
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);

    return fail;
}

/**
 * @brief  发送单帧 CAN 扩展帧 (原始数据) - 带邮箱管理
 *         如果总线上无其他节点 (无 ACK), 3 个邮箱会被占满,
 *         此时调用 CAN_CancelTransmit 强制清空, 保证后续发送仍能进行。
 * @param  ext_id: 29 位扩展 ID
 * @param  data: 要发送的 8 字节数据
 * @param  len: 数据长度 (1-8)
 * @retval 0 = 成功(收到 ACK), 1 = 失败(无邮箱/超时/总线错误), 2 = 无ACK(强制取消)
 */
uint8_t can_send_ext_data(uint32_t ext_id, uint8_t *data, uint8_t len)
{
    CanTxMsg TxMessage;
    uint8_t  i;
    uint8_t  mbox;
    uint32_t timeout;
    uint8_t  status;

    if (len > 8) len = 8;

    TxMessage.ExtId  = ext_id;
    TxMessage.IDE    = CAN_Id_Extended;
    TxMessage.RTR    = CAN_RTR_Data;
    TxMessage.DLC    = len;

    for (i = 0; i < len; i++) {
        TxMessage.Data[i] = data[i];
    }

    /* 1) 尝试申请邮箱 */
    mbox = CAN_Transmit(CAN1, &TxMessage);

    /* 无可用邮箱 = 之前的消息一直发不出去。先强制清空所有邮箱, 再重发一次 */
    if (mbox == CAN_TxStatus_NoMailBox) {
        /* 清空全部 3 个发送邮箱, 释放被占用的硬件资源 */
        CAN_CancelTransmit(CAN1, (uint8_t)0);
        CAN_CancelTransmit(CAN1, (uint8_t)1);
        CAN_CancelTransmit(CAN1, (uint8_t)2);
        mbox = CAN_Transmit(CAN1, &TxMessage);
        if (mbox == CAN_TxStatus_NoMailBox) {
            return 1;
        }
    }

    /* 2) 等待发送完成 (收到 ACK / 发送失败 / 超时) */
    timeout = 0x00FFFFFF;
    while (timeout > 0) {
        status = CAN_TransmitStatus(CAN1, mbox);
        if (status == CAN_TxStatus_Ok)      return 0;  /* OK, 收到 ACK */
        if (status == CAN_TxStatus_Failed) {
            CAN_CancelTransmit(CAN1, mbox);
            return 1;  /* 总线错误 */
        }
        /* CAN_TxStatus_Pending = 仍在等待 ACK, 继续等 */
        timeout--;
    }

    /* 3) 超时 = 极可能总线上无其他节点, 强制取消邮箱占用 */
    CAN_CancelTransmit(CAN1, mbox);
    return 2;
}

/**
 * @brief  发送原始 CAN 标准帧数据
 * @param  std_id: 11 位标准 ID
 * @param  data: 指向数据缓冲区
 * @param  len: 发送字节数 (1-8)
 * @retval 0=成功(收到ACK), 1=失败(无邮箱/超时/总线错误), 2=无ACK(强制取消)
 */
uint8_t can_send_std_data(uint16_t std_id, uint8_t *data, uint8_t len)
{
    CanTxMsg TxMessage;
    uint8_t  i;
    uint8_t  mbox;
    uint32_t timeout;
    uint8_t  status;

    if (len > 8) len = 8;

    TxMessage.StdId = std_id;
    TxMessage.ExtId = 0;
    TxMessage.IDE   = CAN_Id_Standard;
    TxMessage.RTR   = CAN_RTR_Data;
    TxMessage.DLC   = len;

    for (i = 0; i < len; i++) {
        TxMessage.Data[i] = data[i];
    }

    mbox = CAN_Transmit(CAN1, &TxMessage);

    if (mbox == CAN_TxStatus_NoMailBox) {
        CAN_CancelTransmit(CAN1, (uint8_t)0);
        CAN_CancelTransmit(CAN1, (uint8_t)1);
        CAN_CancelTransmit(CAN1, (uint8_t)2);
        mbox = CAN_Transmit(CAN1, &TxMessage);
        if (mbox == CAN_TxStatus_NoMailBox) {
            return 1;
        }
    }

    timeout = 0x00FFFFFF;
    while (timeout > 0) {
        status = CAN_TransmitStatus(CAN1, mbox);
        if (status == CAN_TxStatus_Ok)      return 0;
        if (status == CAN_TxStatus_Failed) {
            CAN_CancelTransmit(CAN1, mbox);
            return 1;
        }
        timeout--;
    }

    CAN_CancelTransmit(CAN1, mbox);
    return 2;
}

/**
 * @brief  发送完整命令, 自动拆分为多帧 CAN 消息
 *
 *         分包规则:
 *           cmd[0] = 节点 ID  →  只用于构造扩展帧 ID, 不进入数据场
 *           cmd[1] = 命令码  →  每帧数据域 [0] 固定为该值 (每帧都带)
 *           cmd[2..len-1]   →  有效载荷, 每帧最多携带 7 字节, 不足补 0
 *
 *         各命令拆分结果:
 *           位置控制 (13 字节): len-2 = 11 字节有效载荷 →  2 帧 (7 + 4)
 *           停止命令  (5 字节): len-2 =  3 字节有效载荷 →  1 帧
 *           清零命令  (4 字节): len-2 =  2 字节有效载荷 →  1 帧
 *
 *         示例: 13 字节位置控制
 *           帧 0: ext_id = (node_id<<8)|0, data = [cmd[1], cmd[2], cmd[3], cmd[4], cmd[5], cmd[6], cmd[7], cmd[8]]
 *           帧 1: ext_id = (node_id<<8)|1, data = [cmd[1], cmd[9], cmd[10], cmd[11], cmd[12], 0, 0, 0]
 *
 * @param  cmd: 完整命令数组 (cmd[0..len-1])
 * @param  len: 命令总字节数
 * @retval 0 = 全部帧发送成功, 非0 = 有帧发送失败(失败帧数)
 */
uint8_t can_send_cmd(uint8_t *cmd, uint8_t len)
{
    uint8_t  node_id;
    uint8_t  cmd_code;
    uint8_t  payload_len;       /* 从 cmd[2] 开始的有效载荷字节数 */
    uint8_t  packet;            /* 当前帧序号 (0, 1, ...) */
    uint8_t  i;
    uint8_t  frame_data[8];     /* CAN 单帧数据域 最多 8 字节 */
    uint32_t ext_id;
    uint8_t  payload_consumed;  /* 已消费的有效载荷字节数 (从 cmd[2] 起算) */
    uint8_t  failed_frames = 0; /* 失败帧计数 */

    if (len < 2) return 0;

    node_id     = cmd[0];
    cmd_code    = cmd[1];
    payload_len = len - 2;      /* cmd[2] ~ cmd[len-1] 共 len-2 字节 */

    /* 逐帧发送, 直到所有有效载荷都发完 */
    for (packet = 0, payload_consumed = 0;
         payload_consumed < payload_len;
         packet++, payload_consumed += 7)
    {
        uint8_t retry;

        /* 每帧第 1 字节固定为命令码 */
        frame_data[0] = cmd_code;

        /* 剩余 7 字节填充有效载荷, 不足补 0 */
        for (i = 0; i < 7; i++) {
            if ((payload_consumed + i) < payload_len) {
                frame_data[1 + i] = cmd[2 + payload_consumed + i];
            } else {
                frame_data[1 + i] = 0;
            }
        }

        /* 构造扩展帧 ID 并发送 (8 字节数据固定发满), 失败重试 3 次 */
        ext_id = CAN_EXT_ID(node_id, packet);
        for (retry = 0; retry < 3; retry++) {
            if (can_send_ext_data(ext_id, frame_data, 8) == 0) break;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (retry == 3) failed_frames++;
    }
    return failed_frames;
}