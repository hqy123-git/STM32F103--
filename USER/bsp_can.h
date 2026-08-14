/**
 ******************************************************************************
 * @file    bsp_can.h
 * @brief   CAN 总线板级支持包头文件 (TJA1050 收发器)
 *          PA11=CAN_RX, PA12=CAN_TX, 500kbps, 扩展帧 (29 位 ID)
 *          数据包拆分: cmd[0]=节点 ID (用于 ext_id),
 *          cmd[1]=命令码 (每一帧数据域的第一个字节)
 ******************************************************************************
 */

#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "stm32f10x.h"

/* CAN 总线速率: 500 kbps */
#define CAN_BAUDRATE_500K  500000

/* 扩展 ID 构造宏: (node_id << 8) | pack_num */
#define CAN_EXT_ID(node_id, pack_num)  (((uint32_t)(node_id) << 8) | (uint32_t)(pack_num))

/* 命令最大长度 (位置控制 = 13 字节) */
#define CAN_CMD_MAX_LEN  32

/* 导出函数 */
void BSP_CAN_Init(uint32_t baudrate);

/**
 * @brief  动态切换 CAN 波特率 (保持其他配置不变, 仅修改时序)
 * @param  prescaler: 预分频值 (1-1024), tq = 36M/prescaler
 * @param  bs1_tq: BS1 段时间 (1-16 tq)
 * @param  bs2_tq: BS2 段时间 (1-8 tq)
 * @retval None
 */
void CAN_SwitchBaudrate(uint16_t prescaler, uint8_t bs1_tq, uint8_t bs2_tq);

/**
 * @brief  CAN 回环自检: 自发自收测试, 返回 0=OK, 非0=失败次数
 */
uint8_t CAN_SelfTest(void);

/**
 * @brief  发送原始 CAN 扩展帧数据
 * @param  ext_id: 29 位扩展 ID
 * @param  data: 指向数据缓冲区
 * @param  len: 发送字节数 (1-8)
 * @retval 0=成功(收到ACK), 1=失败(无邮箱/总线错误), 2=超时无ACK
 */
uint8_t can_send_ext_data(uint32_t ext_id, uint8_t *data, uint8_t len);

/**
 * @brief  发送原始 CAN 标准帧数据
 * @param  std_id: 11 位标准 ID
 * @param  data: 指向数据缓冲区
 * @param  len: 发送字节数 (1-8)
 * @retval 0=成功(收到ACK), 1=失败, 2=无ACK
 */
uint8_t can_send_std_data(uint16_t std_id, uint8_t *data, uint8_t len);

/**
 * @brief  发送完整命令, 自动拆分为多包
 * @retval 0 = 全部帧发送成功, 非0 = 有帧发送失败(失败帧数)
 */
uint8_t can_send_cmd(uint8_t *cmd, uint8_t len);

/**
 * @brief  计算校验和: data[0..len-1] 的 8 位求和
 */
uint8_t calc_checksum(uint8_t *data, uint8_t len);

#endif /* __BSP_CAN_H */