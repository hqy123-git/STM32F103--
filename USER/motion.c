﻿/**
 ******************************************************************************
 * @file    motion.c
 * @brief   运动控制实现: 关节运动、回零、动作预设
 ******************************************************************************
 */

#include "motion.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

/* 调试用: PA8 LED 快捷宏 */
#define LED_ON()   GPIO_ResetBits(GPIOA, GPIO_Pin_8)
#define LED_OFF()  GPIO_SetBits(GPIOA, GPIO_Pin_8)

/* 预设关节角度 (度) */
static const float grip_angles[6]    = {0.0f, 30.0f, -45.0f, 0.0f, -90.0f, 0.0f};
static const float release_angles[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

/* 6 个关节的当前角度记录 (单位: 度).
 * 值为负数表示位置未知 (回零超时后会被标记, 后续运动必须先回零). */
static float current_angles[6] = { -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f};

/* 每个关节的回零方向 (按实际限位开关安装方向设置).
 * joint_home_dir[joint-1] = 0  →  顺时针寻找限位
 * joint_home_dir[joint-1] = 1  →  逆时针寻找限位
 * 说明: 若回零时电机向某方向运动但永远撞不到限位, 超时后 current_angles
 *       会被标记为 -1, 此时应把对应位置改成另一个方向重试. */
static const uint8_t joint_home_dir[6] = { 1, 1, 1, 1, 0, 0 };

/* 回零模式标志: 1=正在回零, 限位中断不触发紧急停止 */
volatile uint8_t is_homing = 0;

/* 内部工具: 速度/加速度默认值保护 */
static float clamp_default_vel(float v) {
    if (v <= 0.0f) return DEFAULT_VEL_DEG_S;
    return v;
}
static uint8_t clamp_default_acc(uint8_t a) {
    if (a == 0) return DEFAULT_ACC;
    return a;
}


/**
 * @brief  使用相对运动将单个关节移动到目标绝对角度
 * @param  joint_id:    关节编号 (1-6)
 * @param  target_angle: 目标角度 (度)
 * @param  vel_deg_s:   速度 (度/秒)
 * @param  acc:         加速度 (0-255)
 * @retval None
 */
void joint_move_absolute(uint8_t joint_id, float target_angle,
                         float vel_deg_s, uint8_t acc)
{
    float    delta_angle;
    uint8_t  direction;
    uint32_t pulse;
    uint16_t motor_vel;
    uint32_t duration_ms;

    if (joint_id < 1 || joint_id > 6) return;

    /* 位置未知 → 拒绝运动, 必须先执行 Action_Reset 回零 */
    if (current_angles[joint_id - 1] < 0.0f) return;

    /* 计算角度差 */
    delta_angle = target_angle - current_angles[joint_id - 1];

    if (fabs(delta_angle) < 0.001f) return; /* 无需移动 */

    /* 方向: 正向 delta = 前进 (顺时针), 负向 = 反向 (逆时针) */
    if (delta_angle < 0.0f) {
        direction = 1;     /* 逆时针 */
        delta_angle = -delta_angle;
    } else {
        direction = 0;     /* 顺时针 */
    }

    /* 速度/加速度默认值保护 */
    vel_deg_s = clamp_default_vel(vel_deg_s);
    acc       = clamp_default_acc(acc);

    /* 将度转换为脉冲数 */
    pulse = (uint32_t)(delta_angle * PULSE_PER_DEGREE);
    if (pulse == 0) return;

    /* 将速度 (度/秒) 转换为电机速度单位 */
    motor_vel = (uint16_t)(vel_deg_s * VEL_SCALE);

    /* 发送相对位置控制命令 */
    if (Emm42_PosControl(joint_id, direction, motor_vel, acc, pulse, 0, 0) != 0) {
        return;  /* 发送失败, 不更新 current_angles, 避免位置漂移 */
    }

    /* 估计电机完成时间并等待 (让出调度器).
       公式: 匀速运动时间 = pulse / (vel * PULSE_PER_DEGREE) 秒
       加 20% 余量补偿加减速时间, 确保 current_angles 在电机停止后更新 */
    duration_ms = (uint32_t)(pulse / (vel_deg_s * PULSE_PER_DEGREE) * 1000.0f);
    duration_ms = (duration_ms * 12) / 10;   /* +20% 安全余量 */
    if (duration_ms < 1) duration_ms = 1;
    vTaskDelay(pdMS_TO_TICKS(duration_ms));

    /* 更新当前角度 (延迟后电机应已完成).
       若 EmergencyStop 已将角度标记为 -1 (限位触发), 则不覆盖 */
    if (current_angles[joint_id - 1] >= 0.0f) {
        current_angles[joint_id - 1] = target_angle;
    }
}

/**
 * @brief  单个关节的硬回零: 向限位方向移动, 停止, 复位位置
 *         流程:
 *           1. 若已在限位处, 复位位置后返回.
 *           2. 否则, 以足够脉冲数向前移动.
 *           3. 轮询 Limit_IsTriggered, 超时则标记角度无效.
 *           4. 触发时: 停止电机, 延时, 复位位置至零.
 * @param  joint_id: 关节编号 1-5 (J6 无限位开关)
 * @retval None
 */
void hard_home(uint8_t joint_id)
{
    uint8_t  direction;
    uint16_t home_vel;
    uint8_t  triggered;
    TickType_t start_tick;

    if (joint_id < 1 || joint_id > 6) return;

    /* J6 无限位开关, 直接复位位置即可 */
    if (joint_id == 6) {
        if (Emm42_ResetPos(joint_id) == 0) {
            current_angles[joint_id - 1] = 0.0f;
        }
        return;
    }

    /* 1. 如果已经在限位位置, 直接清零并返回 */
    if (Limit_IsTriggered(joint_id)) {
        if (Emm42_ResetPos(joint_id) == 0) {
            current_angles[joint_id - 1] = 0.0f;
        }
        return;
    }

    /* 2. 根据 joint_home_dir 确定运动方向 (0=顺时针,1=逆时针) */
    direction = joint_home_dir[joint_id - 1];
    home_vel  = (uint16_t)(HOME_VEL_DEG_S * VEL_SCALE);

    /* 3. 启动速度模式 (连续运动, 直到限位触发或超时).
       若首次发送失败, 立即重试一次 (CAN 邮箱可能被占用) */
    if (Emm42_VelControl(joint_id, direction, home_vel, DEFAULT_ACC, 0) != 0) {
        vTaskDelay(pdMS_TO_TICKS(5));
        Emm42_VelControl(joint_id, direction, home_vel, DEFAULT_ACC, 0);
    }

    /* 4. 轮询限位, 每 500ms 重发一次速度命令 + LED 闪一下
     *    (重发确保命令不丢失, 闪灯便于调试) */
    triggered  = 0;
    start_tick = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(HOME_TIMEOUT_MS)) {
        /* 先查限位 */
        if (Limit_IsTriggered(joint_id)) {
            triggered = 1;
            break;
        }
        /* 调试: LED 闪一下, 表示仍在运动中 */
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);
        vTaskDelay(pdMS_TO_TICKS(80));
        GPIO_SetBits(GPIOA, GPIO_Pin_8);
        /* 重发速度命令 (防止丢帧), 然后等待 */
        Emm42_VelControl(joint_id, direction, home_vel, DEFAULT_ACC, 0);
        vTaskDelay(pdMS_TO_TICKS(420));
    }

    /* 5. 无论是否触发, 都停止电机 (超时保护) */
    Emm42_Stop(joint_id, 0);

    /* 给电机一点时间减速, 再清位置 */
    vTaskDelay(pdMS_TO_TICKS(HOME_STOP_DELAY_MS));

    if (triggered) {
        if (Emm42_ResetPos(joint_id) == 0) {
            current_angles[joint_id - 1] = 0.0f;
        }
    } else {
        /* 回零超时 → 标记位置未知, 拒绝后续运动 */
        current_angles[joint_id - 1] = -1.0f;
    }
}

/**
 * @brief  抓取动作: 将所有 6 个关节移动到抓取预设角度
 * @retval None
 */
void Action_Grip(void)
{
    uint8_t i;
    for (i = 0; i < 6; i++) {
        joint_move_absolute(i + 1, grip_angles[i], DEFAULT_VEL_DEG_S, DEFAULT_ACC);
        vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));
    }
}

/**
 * @brief  释放动作: 将所有 6 个关节移动到释放 (零位) 预设角度
 * @retval None
 */
void Action_Release(void)
{
    uint8_t i;
    for (i = 0; i < 6; i++) {
        joint_move_absolute(i + 1, release_angles[i], DEFAULT_VEL_DEG_S, DEFAULT_ACC);
        vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));
    }
}

/**
 * @brief  复位动作: 按顺序硬回零
 *         顺序: J1 -> J2 -> J4 -> J5 -> J3, 然后复位 J6
 *         回零期间 is_homing=1, 限位中断不会触发紧急停止
 * @retval None
 */
void Action_Reset(void)
{
    /* 进入回零模式: 限位中断不触发 EmergencyStop */
    is_homing = 1;

    /* 按指定顺序进行回零 */
    hard_home(1);  /* J1 */
    vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));

    hard_home(2);  /* J2 */
    vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));

    hard_home(4);  /* J4 */
    vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));

    hard_home(5);  /* J5 */
    vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));

    hard_home(3);  /* J3 (最后) */
    vTaskDelay(pdMS_TO_TICKS(JOINT_DELAY_MS));

    /* J6 无限位开关; 仅清除位置.
       若 CAN 发送失败则不更新位置, 避免虚假的有效位置 */
    if (Emm42_ResetPos(6) == 0) {
        current_angles[5] = 0.0f;
    }

    /* 退出回零模式: 限位恢复正常保护 */
    is_homing = 0;
}

/**
 * @brief  紧急停止: 立即停止全部 6 个关节, 并标记位置为未知
 *         限位触发说明实际位置与 current_angles 已不一致, 必须重新回零
 * @retval None
 */
void EmergencyStop(void)
{
    uint8_t i;

    /* 回零期间不执行急停, 防止破坏回零流程 */
    if (is_homing) return;

    for (i = 1; i <= 6; i++) {
        Emm42_Stop(i, 0);
        /* 触发限位后 current_angles 不再可信, 标记为 -1 (位置未知),
         * 后续 joint_move_absolute 会拒绝动作, 必须先执行 Action_Reset 重新回零 */
        current_angles[i - 1] = -1.0f;
    }
}