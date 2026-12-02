//
// Created by Juniar on 2026/12/2.
//

#include "motor_pid.h"

/**
 * @brief 初始化 PID 参数，并清空内部状态
 *
 * @param pid          PID 结构体
 * @param kp           比例系数
 * @param ki           积分系数
 * @param kd           微分系数
 * @param integral_max 积分累加值的上限
 * @param output_max   输出绝对值上限
 */
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float integral_max, float output_max)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->Integral_Max = integral_max;
    pid->Output_Max = output_max;

    PID_Reset(pid);
}

/**
 * @brief 清空误差与积分，切换目标或故障恢复时调用
 *
 * @param pid PID 结构体
 */
void PID_Reset(PID_TypeDef *pid)
{
    pid->Error = 0.0f;
    pid->Last_Error = 0.0f;
    pid->Integral = 0.0f;
    pid->Output = 0.0f;
}

/**
 * @brief 位置式 PID 计算
 *
 * 一次调用对应一个固定周期，调用间隔必须稳定，否则积分项和微分项的
 * 实际作用强度会随周期变化。
 *
 * @param pid    PID 结构体
 * @param target 目标值
 * @param actual 实际值
 * @return 限幅后的输出
 */
float PID_Location_Calc(PID_TypeDef *pid, float target, float actual)
{
    pid->Error = target - actual;

    /* 积分累加并限幅，防止长时间存在偏差时积分越滚越大 */
    pid->Integral += pid->Error;
    if (pid->Integral > pid->Integral_Max)
    {
        pid->Integral = pid->Integral_Max;
    }
    if (pid->Integral < -pid->Integral_Max)
    {
        pid->Integral = -pid->Integral_Max;
    }

    pid->Output = pid->Kp * pid->Error
                + pid->Ki * pid->Integral
                + pid->Kd * (pid->Error - pid->Last_Error);

    if (pid->Output > pid->Output_Max)
    {
        pid->Output = pid->Output_Max;
    }
    if (pid->Output < -pid->Output_Max)
    {
        pid->Output = -pid->Output_Max;
    }

    pid->Last_Error = pid->Error;
    return pid->Output;
}
