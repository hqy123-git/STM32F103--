/**
 ******************************************************************************
 * @file    voice_task.c
 * @brief   语音命令处理与限位监视任务 - 波特率自动扫描版
 ******************************************************************************
 */

#include "voice_task.h"
#include "motion.h"
#include "bsp_can.h"

/* FreeRTOS 句柄 */
QueueHandle_t     xVoiceQueue      = NULL;
SemaphoreHandle_t xLimitSemaphore  = NULL;

#define VOICE_TASK_STACK_SIZE   256
#define LIMIT_TASK_STACK_SIZE   128

/* 测试的波特率列表 (Prescaler, BS1, BS2, 名称索引)
 *  APB1=36MHz, 公式: 波特率 = 36M / (prescaler * (1+BS1+BS2))
 *  名称索引: 0=1M, 1=500k, 2=250k, 3=125k, 4=100k */
static const uint16_t test_prescalers[5] = { 2, 4, 8, 16, 20 };

void Voice_Init(void)
{
    xVoiceQueue = xQueueCreate(VOICE_QUEUE_LENGTH, VOICE_ITEM_SIZE);
    xLimitSemaphore = xSemaphoreCreateBinary();
    xTaskCreate(VoiceTask, "VoiceTask", VOICE_TASK_STACK_SIZE, NULL, 3, NULL);
    xTaskCreate(LimitMonitorTask, "LimitMon", LIMIT_TASK_STACK_SIZE, NULL, 4, NULL);
}

static void flash_led_n_times(uint8_t n)
{
    uint8_t i;
    if (n == 0) return;
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    vTaskDelay(pdMS_TO_TICKS(300));
    for (i = 0; i < n; i++) {
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);
        vTaskDelay(pdMS_TO_TICKS(250));
        GPIO_SetBits(GPIOA, GPIO_Pin_8);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

/**
 * @brief  测试某个波特率能否收到 ACK
 *         切换波特率后发 5 帧, 看是否有任何一帧收到 ACK
 * @retval 1=收到 ACK(OK), 0=未收到
 */
static uint8_t test_baudrate(uint16_t prescaler, uint8_t bs1, uint8_t bs2,
                             uint8_t *frame_data, uint8_t len)
{
    uint8_t i;
    uint8_t result;

    /* 切换波特率 */
    CAN_SwitchBaudrate(prescaler, bs1, bs2);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 发 5 帧, 看是否收到 ACK (返回 0=OK).
       1=硬件故障(无邮箱/总线错误) → 立即中止扫描, 返回 0xFE 表示异常 */
    for (i = 0; i < 5; i++) {
        result = can_send_ext_data(0x100, frame_data, len);
        if (result == 0) return 1;
        if (result == 1) return 0xFE;  /* 硬件故障, 中止扫描 */
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return 0;
}

/**
 * @brief  语音命令处理任务 - 波特率自动扫描
 *
 * 上电流程 (请观察 LED 和 J1):
 *
 *   1. 闪 1 下  → 任务启动
 *
 *   2. 【回环自检】 LED 常亮约 1 秒:
 *        闪 2 下 = ✅ STM32 CAN 控制器正常 (回环 OK)
 *        闪 3 下 = ❌ STM32 端回环失败 (控制器/时钟/引脚问题)
 *
 *   3. 【波特率扫描】 测试 1M / 500k / 250k / 125k / 100k 共 5 种:
 *        每个波特率: LED 亮 → 发 5 帧 → LED 灭一下, 最后闪 N 下 (1~5) 报告匹配的波特率
 *        N=1=1M, N=2=500k, N=3=250k, N=4=125k, N=5=100k, N=6=都不行
 *
 *   4. 【用匹配波特率持续发速度命令】 J1 应该转动
 *        (所有波特率都不匹配时用 500k 继续测试)
 *
 *   5. 常亮 = 测试结束
 ******************************************************************************
 */
void VoiceTask(void *pvParameters)
{
    uint8_t  cmd_byte;
    uint8_t  i, sum;
    int8_t   matched_baud;   /* 匹配到的波特率索引 0-4, -1=没找到 */

    /* 速度控制命令 (8 字节):
     *   raw[0]=1, raw[1]=0xF6, raw[2]=dir, raw[3]=vel_hi, raw[4]=vel_lo,
     *   raw[5]=acc, raw[6]=sync, raw[7]=checksum */
    uint8_t raw_cmd[8];

    /* can_send_cmd 拆分后的单帧: data[0]=命令码, data[1..7]=其余 */
    uint8_t frame_data[8];

    (void)pvParameters;

    /* ---------- 1. 任务启动指示 ---------- */
    flash_led_n_times(1);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* ---------- 2. 构造速度命令 ---------- */

    /* node_id=1, 命令码 0xF6, dir=0, vel=1000 (=0x03E8), acc=50, sync=0 */
    raw_cmd[0] = 1;
    raw_cmd[1] = 0xF6;
    raw_cmd[2] = 0;
    raw_cmd[3] = 0x03;
    raw_cmd[4] = 0xE8;
    raw_cmd[5] = 50;
    raw_cmd[6] = 0;
    sum = 0;
    for (i = 1; i < 7; i++) sum += raw_cmd[i]; /* 校验和: cmd[1..6] (不含 node_id) */
    raw_cmd[7] = sum;

    /* 单帧数据: data[0]=命令码, data[1..7]=其余, 不足补 0 */
    frame_data[0] = 0xF6;
    for (i = 1; i < 8; i++) {
        if ((1 + i) < 8) frame_data[i] = raw_cmd[1 + i];
        else             frame_data[i] = 0;
    }

    /* 初始化期间屏蔽限位保护 (CAN 测试时会切换模式/波特率, 停止命令无法到达电机) */
    is_homing = 1;

    /* ---------- 3. 回环自检 (验证 STM32 CAN 控制器本身) ---------- */
    {
        uint8_t lb_fail;
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);
        vTaskDelay(pdMS_TO_TICKS(1000));
        GPIO_SetBits(GPIOA, GPIO_Pin_8);
        vTaskDelay(pdMS_TO_TICKS(300));

        lb_fail = CAN_SelfTest();

        /* 结果: 闪 2 下 = 回环 OK, 闪 3 下 = 回环失败 */
        if (lb_fail == 0) {
            flash_led_n_times(2);
        } else {
            flash_led_n_times(3);
        }
        vTaskDelay(pdMS_TO_TICKS(1500));
    }

    /* ---------- 4. 波特率扫描 (测试 5 种常见波特率) ---------- */
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
    vTaskDelay(pdMS_TO_TICKS(1000));
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    vTaskDelay(pdMS_TO_TICKS(300));

    matched_baud = -1;
    for (i = 0; i < 5; i++) {
        uint8_t baud_result;
        /* 每种波特率: LED 亮 → 发 5 帧 → LED 灭 → 看结果 */
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);
        baud_result = test_baudrate(test_prescalers[i], 15, 2, frame_data, 8);
        if (baud_result == 0xFE) {
            /* 硬件故障, 中止扫描, 标记为 -1 */
            matched_baud = -1;
            GPIO_SetBits(GPIOA, GPIO_Pin_8);
            break;
        }
        if (baud_result == 1) {
            if (matched_baud == -1) matched_baud = (int8_t)i;
        }
        GPIO_SetBits(GPIOA, GPIO_Pin_8);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    /* 用闪灯报告匹配到的波特率:
     * 闪 1 下=1M, 2 下=500k, 3 下=250k, 4 下=125k, 5 下=100k, 6 下=都不行 */
    if (matched_baud >= 0) {
        flash_led_n_times((uint8_t)(matched_baud + 1));
    } else {
        flash_led_n_times(6);
    }
    vTaskDelay(pdMS_TO_TICKS(2000));

    /* ---------- 5. 用匹配的波特率持续发速度命令 (观察 J1 是否转动) ---------- */

    /* 如果没匹配到, 默认用 500k */
    if (matched_baud >= 0) {
        CAN_SwitchBaudrate(test_prescalers[matched_baud], 15, 2);
    } else {
        CAN_SwitchBaudrate(4, 15, 2);
    }

    /* 尝试扩展帧 ID=0x100 + 速度控制 0xF6 */
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
    for (i = 0; i < 30; i++) {
        can_send_ext_data(0x100, frame_data, 8);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    vTaskDelay(pdMS_TO_TICKS(1500));

    /* 尝试标准帧 ID=1 + 完整命令 */
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
    for (i = 0; i < 30; i++) {
        can_send_std_data(1, raw_cmd, 8);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    vTaskDelay(pdMS_TO_TICKS(1500));

    /* 尝试标准帧 ID=0x201 + 速度控制 */
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
    for (i = 0; i < 30; i++) {
        can_send_std_data(0x201, frame_data, 8);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    vTaskDelay(pdMS_TO_TICKS(1500));

    /* ---------- 6. 测试结束: LED 常亮 ---------- */
    GPIO_ResetBits(GPIOA, GPIO_Pin_8);

    /* 恢复限位保护 (初始化期间屏蔽, 见上方 is_homing=1) */
    is_homing = 0;

    /* ---------- 7. 语音循环 ---------- */
    for (;;) {
        if (xQueueReceive(xVoiceQueue, &cmd_byte, portMAX_DELAY) == pdTRUE) {
            flash_led_n_times(cmd_byte);
            switch (cmd_byte) {
                case VOICE_CMD_GRIP:    Action_Grip();    break;
                case VOICE_CMD_RELEASE: Action_Release(); break;
                case VOICE_CMD_RESET:   Action_Reset();   break;
                default:                                    break;
            }
        }
    }
}

/**
 * @brief  限位监视任务
 */
void LimitMonitorTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        if (xSemaphoreTake(xLimitSemaphore, portMAX_DELAY) == pdTRUE) {
            if (is_homing == 0) {
                EmergencyStop();
            }
        }
    }
}