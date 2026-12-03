//
// Created by Juniar on 2026/12/3.
//

/**
  ******************************************************************************
  * @file    time_base.c
  * @brief   基于 TIM1 更新中断的时基，负责驱动周期任务
  *
  * 设计要点：
  *   1. TIM1 以 100 Hz 触发更新中断，本文件就是整个控制逻辑的心跳；
  *   2. 每进一次中断，先累加毫秒计数，再执行一次 Motor_Control_Task()，
  *      后者依次完成：遥控器映射 → 速度环 PID 计算 → 0x200 报文发送；
  *   3. 只做绝对计数，不用差值比较，天然不存在 32 位溢出问题。
  *
  * 主循环因此完全空转，后续若要加低频逻辑（状态机、按键扫描等）再放到 main 里。
  ******************************************************************************
  */

#include "../Inc/time_base.h"

#include "tim.h"
#include "../Inc/drv_motor.h"
#include "../../Device/Inc/dvc_vofa.h"

static uint32_t Time_Base_Tick = 0;        //ms

/* VOFA 波形发送的周期分频计数 */
static uint8_t Vofa_Counter = 0;

void Time_Base_Init(void)
{
    Time_Base_Tick = 0;
    Vofa_Counter = 0;

    HAL_TIM_Base_Start_IT(&htim1);
}

uint32_t Time_Base_Get_Tick(void)
{
    return Time_Base_Tick;
}

/**
 * @brief 定时器更新中断回调
 *
 * 由 HAL_TIM_IRQHandler 分发而来，所有基于 TIM 的更新中断都会进这里，
 * 因此必须先判断是哪个定时器。
 *
 * @param htim 触发中断的定时器句柄
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1)
    {
        return;
    }

    Time_Base_Tick += TIME_BASE_PERIOD_MS;

    /* 100 Hz 控制任务：遥控器映射 + PID 计算 + CAN 发送 */
    Motor_Control_Task();

    /* VOFA 波形：每 2 个控制周期推一帧，即 50 Hz */
    if (++Vofa_Counter >= 2)
    {
        Vofa_Counter = 0;
        VOFA_Send(Motor1.Speed_RPM, (int16_t)Target_RPM, Motor1.Current, Motor1_Pid_Out);
    }
}
