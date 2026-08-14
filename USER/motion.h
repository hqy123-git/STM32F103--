/**
 ******************************************************************************
 * @file    motion.h
 * @brief   运动控制: 关节运动、预设动作、回零
 *
 *          用户可配置参数在顶部 (每度脉冲数、速度转换系数、
 *          回零速度、脉冲余量)。
 ******************************************************************************
 */

#ifndef __MOTION_H
#define __MOTION_H

#include "bsp_emm42.h"
#include "bsp_limit.h"

/* ===== 用户可配置参数 ===== */

/** 每度关节旋转的脉冲数 */
#define PULSE_PER_DEGREE        10.0f

/** 速度转换因子: motor_vel = vel_deg_s * VEL_SCALE */
#define VEL_SCALE               10.0f

/** 默认移动速度 (度/秒) */
#define DEFAULT_VEL_DEG_S       30.0f

/** 默认加速度 */
#define DEFAULT_ACC             20U

/** 回零速度 (度/秒) - 安全接近限位时较慢 */
#define HOME_VEL_DEG_S          10.0f

/** 回零超时 (ms) - 调试期间 5 秒超时 */
#define HOME_TIMEOUT_MS         5000U

/** 关节间延时, 避免 CAN 总线拥塞 (ms) */
#define JOINT_DELAY_MS          30U

/** 停止后复位前的关节间延时 (ms) */
#define HOME_STOP_DELAY_MS      50U

/* ===== 全局状态 ===== */

/** 是否正在执行回零 (1=回零中, 限位中断不触发紧急停止; 0=正常运行) */
extern volatile uint8_t is_homing;

/* ===== 导出函数 ===== */

/**
 * @brief  将单个关节移动到绝对目标角度
 * @param  joint_id: 关节编号 (1-6)
 * @param  target_angle: 目标角度 (度)
 * @param  vel_deg_s: 速度 (度/秒)
 * @param  acc: 加速度 (0-255)
 * @retval None
 */
void joint_move_absolute(uint8_t joint_id, float target_angle,
                         float vel_deg_s, uint8_t acc);

/**
 * @brief  单个关节的硬回零 (向限位方向移动、停止、复位)
 * @param  joint_id: 关节编号 (1-5, J6 无限位)
 * @retval None
 */
void hard_home(uint8_t joint_id);

/**
 * @brief  预设动作: 移动到抓取角度
 * @retval None
 */
void Action_Grip(void);

/**
 * @brief  预设动作: 移动到释放角度
 * @retval None
 */
void Action_Release(void);

/**
 * @brief  预设动作: 按顺序硬回零后复位位置
 *         顺序: J1 -> J2 -> J4 -> J5 -> J3 -> J6(无限位)
 * @retval None
 */
void Action_Reset(void);

/**
 * @brief  紧急停止: 立即停止全部 6 个关节
 * @retval None
 */
void EmergencyStop(void);

#endif /* __MOTION_H */