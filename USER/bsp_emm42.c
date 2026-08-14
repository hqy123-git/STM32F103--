/**
 ******************************************************************************
 * @file    bsp_emm42.c
 * @brief   Emm42 V5.0 步进电机驱动: 向步进驱动器发送 CAN 命令
 ******************************************************************************
 */

#include "bsp_emm42.h"

/**
 * @brief  位置控制命令 (共 13 字节)
 *
 *         字节布局:
 *           [0] 节点 ID (1-6)
 *           [1] 0xF0 (位置控制命令码)
 *           [2] 方向 (0=正向, 1=反向)
 *           [3] 速度高字节
 *           [4] 速度低字节  -> 16 位速度
 *           [5] 加速度 (0-255)
 *           [6] 脉冲 bit31~24
 *           [7] 脉冲 bit23~16
 *           [8] 脉冲 bit15~8
 *           [9] 脉冲 bit7~0          -> 32 位脉冲数
 *          [10] 绝对/相对 (0=相对, 1=绝对)
 *          [11] 同步标志 (0=立即, 1=等待同步)
 *          [12] 校验和 (字节 1..11 求和, 低 8 位)
 *
 * @param  node_id:  驱动节点 (1-6)
 * @param  direction: 0=顺时针, 1=逆时针
 * @param  vel:       16 位速度
 * @param  acc:       加速度 (0-255)
 * @param  pulse:     32 位脉冲数
 * @param  absolute:  0=相对, 1=绝对
 * @param  sync:      0=立即, 1=等待同步
 * @retval 0 = 发送成功, 非0 = 有帧发送失败(失败帧数)
 */
uint8_t Emm42_PosControl(uint8_t node_id, uint8_t direction,
                      uint16_t vel, uint8_t acc,
                      uint32_t pulse, uint8_t absolute, uint8_t sync)
{
    uint8_t cmd[13];

    cmd[0]  = node_id;
    cmd[1]  = EMM42_CMD_POS_CONTROL;     /* 0xF0 */
    cmd[2]  = direction;
    cmd[3]  = (uint8_t)(vel >> 8);       /* 速度高字节 */
    cmd[4]  = (uint8_t)(vel & 0xFF);     /* 速度低字节 */
    cmd[5]  = acc;
    cmd[6]  = (uint8_t)(pulse >> 24);    /* 脉冲 bit31~24 */
    cmd[7]  = (uint8_t)(pulse >> 16);    /* 脉冲 bit23~16 */
    cmd[8]  = (uint8_t)(pulse >> 8);     /* 脉冲 bit15~8 */
    cmd[9]  = (uint8_t)(pulse & 0xFF);   /* 脉冲 bit7~0 */
    cmd[10] = absolute;
    cmd[11] = sync;
    cmd[12] = calc_checksum(&cmd[1], 11); /* 字节 1..11 的校验和 (不含 node_id) */

    return can_send_cmd(cmd, 13);
}

/**
 * @brief  停止命令 (共 5 字节)
 *
 *         字节布局:
 *           [0] 节点 ID
 *           [1] 0x0F  (停止命令前缀)
 *           [2] 0x98  (停止子命令)
 *           [3] 同步  (0=立即, 1=同步)
 *           [4] 校验和 (字节 1..3 求和)
 *
 * @param  node_id: 驱动节点 (1-6)
 * @param  sync:    0=立即, 1=同步
 * @retval None
 */
uint8_t Emm42_Stop(uint8_t node_id, uint8_t sync)
{
    uint8_t cmd[5];

    cmd[0] = node_id;
    cmd[1] = EMM42_CMD_STOP;     /* 0x0F */
    cmd[2] = EMM42_SUB_STOP;     /* 0x98 */
    cmd[3] = sync;
    cmd[4] = calc_checksum(&cmd[1], 3);

    return can_send_cmd(cmd, 5);
}

/**
 * @brief  复位/清除当前位置 (共 4 字节)
 *
 *         字节布局:
 *           [0] 节点 ID
 *           [1] 0x0A  (复位位置前缀)
 *           [2] 0x6D  (复位子命令)
 *           [3] 校验和 (字节 1..2 求和)
 *
 * @param  node_id: 驱动节点 (1-6)
 * @retval None
 */
uint8_t Emm42_ResetPos(uint8_t node_id)
{
    uint8_t cmd[4];

    cmd[0] = node_id;
    cmd[1] = EMM42_CMD_RESET_POS;   /* 0x0A */
    cmd[2] = EMM42_SUB_RESET_POS;   /* 0x6D */
    cmd[3] = calc_checksum(&cmd[1], 2);

    return can_send_cmd(cmd, 4);
}

/**
 * @brief  速度控制命令 (共 8 字节, 连续运动)
 *
 *         字节布局:
 *           [0] 节点 ID (1-6)
 *           [1] 0xF6 (速度控制命令码)
 *           [2] 方向 (0=顺时针, 1=逆时针)
 *           [3] 速度高字节
 *           [4] 速度低字节  -> 16 位速度
 *           [5] 加速度 (0-255)
 *           [6] 同步标志 (0=立即, 1=同步)
 *           [7] 校验和 (字节 1..6 求和, 低 8 位)
 *
 * @param  node_id:   驱动节点 (1-6)
 * @param  direction: 0=顺时针, 1=逆时针
 * @param  vel:       16 位速度
 * @param  acc:       加速度 (0-255)
 * @param  sync:      0=立即, 1=同步
 * @retval None
 */
uint8_t Emm42_VelControl(uint8_t node_id, uint8_t direction,
                      uint16_t vel, uint8_t acc, uint8_t sync)
{
    uint8_t cmd[8];

    cmd[0] = node_id;
    cmd[1] = EMM42_CMD_VEL_CONTROL;    /* 0xF6 */
    cmd[2] = direction;
    cmd[3] = (uint8_t)(vel >> 8);      /* 速度高字节 */
    cmd[4] = (uint8_t)(vel & 0xFF);    /* 速度低字节 */
    cmd[5] = acc;
    cmd[6] = sync;
    cmd[7] = calc_checksum(&cmd[1], 6); /* 字节 1..6 的校验和 (不含 node_id) */

    return can_send_cmd(cmd, 8);
}