//
// Created by Juniar on 2026/12/3.
//

#ifndef RM_TIME_BASE_H
#define RM_TIME_BASE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief 时基周期，单位 ms
 *
 * 必须与 tim.c 中 TIM1 的配置保持一致，当前推导：
 *   定时器时钟 168 MHz ÷ Prescaler 1000 = 168 kHz
 *   168 kHz ÷ Period 1680 = 100 Hz → 10 ms
 *
 * 若把 ARR 改成 168-1，时基变成 1 kHz，此处应同步改为 1。
 */
#define TIME_BASE_PERIOD_MS   10u

/**
 * @brief 启动时基
 *
 * 开启 TIM1 更新中断。之后每进一次中断，由本模块驱动一次周期任务
 * （遥控器映射 → 速度环 PID 计算 → CAN 报文发送），
 * 主循环不再承担控制逻辑。必须在 MX_TIM1_Init() 之后调用。
 */
void Time_Base_Init(void);

/**
 * @brief 获取上电以来的毫秒计数，由时基中断累加
 *
 * @return 毫秒数
 */
uint32_t Time_Base_Get_Tick(void);

#ifdef __cplusplus
}
#endif

#endif //RM_TIME_BASE_H
