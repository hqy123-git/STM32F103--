/**
 ******************************************************************************
 * @file    bsp_emm42.h
 * @brief   Emm42 V5.0 步进电机驱动命令接口 (通过 CAN 总线)
 *          节点 ID: 1=J1, 2=J2, 3=J3, 4=J4, 5=J5, 6=J6
 ******************************************************************************
 */

#ifndef __BSP_EMM42_H
#define __BSP_EMM42_H

#include "bsp_can.h"

/* 命令码 */
#define EMM42_CMD_POS_CONTROL   0xF0U  /* 位置控制 (13 字节) */
#define EMM42_CMD_VEL_CONTROL   0xF6U  /* 速度控制 (8 字节) */
#define EMM42_CMD_STOP          0x0FU  /* 停止命令子码 */
#define EMM42_SUB_STOP          0x98U  /* 实际停止子命令字节 */
#define EMM42_CMD_RESET_POS     0x0AU  /* 复位位置命令 */
#define EMM42_SUB_RESET_POS     0x6DU  /* 实际复位子命令字节 */

/**
 * @brief  向指定关节发送位置控制命令
 * @param  node_id: 驱动节点 ID (1-6)
 * @param  direction: 0=正向 (顺时针), 1=反向 (逆时针)
 * @param  vel: 速度值 (0-65535, 单位: 驱动器相关)
 * @param  acc: 加速度 (0-255)
 * @param  pulse: 绝对脉冲数 (32 位无符号)
 * @param  absolute: 0=相对运动, 1=绝对运动
 * @param  sync: 0=立即执行, 1=等待同步启动
 * @retval 0 = 发送成功, 非0 = 发送失败(失败帧数)
 */
uint8_t Emm42_PosControl(uint8_t node_id, uint8_t direction,
                         uint16_t vel, uint8_t acc,
                         uint32_t pulse, uint8_t absolute, uint8_t sync);

/**
 * @brief  向指定关节发送停止命令
 * @param  node_id: 驱动节点 ID (1-6)
 * @param  sync: 0=立即, 1=同步
 * @retval 0 = 发送成功, 非0 = 发送失败
 */
uint8_t Emm42_Stop(uint8_t node_id, uint8_t sync);

/**
 * @brief  复位/清除指定关节的当前位置到零
 * @param  node_id: 驱动节点 ID (1-6)
 * @retval 0 = 发送成功, 非0 = 发送失败
 */
uint8_t Emm42_ResetPos(uint8_t node_id);

/**
 * @brief  向指定关节发送速度控制命令 (连续运动)
 * @param  node_id:   驱动节点 ID (1-6)
 * @param  direction: 0=顺时针, 1=逆时针
 * @param  vel:       16 位速度值
 * @param  acc:       加速度 (0-255)
 * @param  sync:      0=立即, 1=同步
 * @retval 0 = 发送成功, 非0 = 发送失败
 */
uint8_t Emm42_VelControl(uint8_t node_id, uint8_t direction,
                         uint16_t vel, uint8_t acc, uint8_t sync);

#endif /* __BSP_EMM42_H */