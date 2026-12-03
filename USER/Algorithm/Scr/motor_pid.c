//
// Created by Juniar on 2026/12/2.
//

/**
  ******************************************************************************
  * @file    motor_pid.c
  * @brief   PID 控制器实现
  *
  * 算法移植自 USTC-RoboWalker
  * 改写为 C 结构体 + 函数的形式，运算顺序与原实现保持一致。
  ******************************************************************************
  */

#include "../Inc/motor_pid.h"

/**
 * @brief 取绝对值
 *
 *
 */
static float PID_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
 * @brief 把 value 限制在 [min, max] 区间内
 */
static float PID_Constrain(float value, float min, float max)
{
    if (value > max)
    {
        return max;
    }
    if (value < min)
    {
        return min;
    }
    return value;
}

void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float i_out_max, float out_max, float d_t)
{
    pid->K_P = kp;
    pid->K_I = ki;
    pid->K_D = kd;
    pid->I_Out_Max = i_out_max;
    pid->Out_Max = out_max;
    pid->D_T = d_t;

    /* 高级功能默认关闭，退化为普通位置式 PID */
    pid->K_F = 0.0f;
    pid->Dead_Zone = 0.0f;
    pid->I_Variable_Speed_A = 0.0f;
    pid->I_Variable_Speed_B = 0.0f;
    pid->I_Separate_Threshold = 0.0f;
    pid->D_First = PID_D_First_DISABLE;

    PID_Reset(pid);
}

void PID_Reset(PID_TypeDef *pid)
{
    pid->Target = 0.0f;
    pid->Now = 0.0f;
    pid->Integral_Error = 0.0f;
    pid->Out = 0.0f;

    pid->Pre_Now = 0.0f;
    pid->Pre_Target = 0.0f;
    pid->Pre_Error = 0.0f;
}

float PID_Location_Calc(PID_TypeDef *pid, float target, float now)
{
    float p_out = 0.0f;         /* P 项输出 */
    float i_out = 0.0f;         /* I 项输出 */
    float d_out = 0.0f;         /* D 项输出 */
    float f_out = 0.0f;         /* 前馈输出 */
    float error;                /* 本次误差 */
    float abs_error;            /* 误差绝对值 */
    float speed_ratio = 1.0f;   /* 变速积分系数 */

    pid->Target = target;
    pid->Now = now;

    error = pid->Target - pid->Now;
    abs_error = PID_Abs(error);

    /* ---- 死区：误差足够小时直接把目标拉到当前值，避免在小偏差上反复微调 ---- */
    if ((pid->Dead_Zone > 0.0f) && (abs_error < pid->Dead_Zone))
    {
        pid->Target = pid->Now;
        error = 0.0f;
        abs_error = 0.0f;
    }

    /* ---- P 项 ---- */
    p_out = pid->K_P * error;

    /* ---- I 项 ---- */

    /* 变速积分：误差越大，积分权重越低，直到完全停止 */
    if ((pid->I_Variable_Speed_A == 0.0f) && (pid->I_Variable_Speed_B == 0.0f))
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error <= pid->I_Variable_Speed_A)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error < (pid->I_Variable_Speed_A + pid->I_Variable_Speed_B))
    {
        speed_ratio = 1.0f - (abs_error - pid->I_Variable_Speed_A) / pid->I_Variable_Speed_B;
    }
    else
    {
        speed_ratio = 0.0f;
    }

    /* 积分限幅：限的是积分项的最终输出，所以要按 K_I 换算回累计值 */
    if ((pid->I_Out_Max != 0.0f) && (pid->K_I != 0.0f))
    {
        float limit = pid->I_Out_Max / pid->K_I;
        pid->Integral_Error = PID_Constrain(pid->Integral_Error, -limit, limit);
    }

    if (pid->I_Separate_Threshold == 0.0f)
    {
        /* 未启用积分分离，正常累加 */
        pid->Integral_Error += speed_ratio * pid->D_T * error;
        i_out = pid->K_I * pid->Integral_Error;
    }
    else if (abs_error < pid->I_Separate_Threshold)
    {
        /* 误差已进入阈值范围，开始积分 */
        pid->Integral_Error += speed_ratio * pid->D_T * error;
        i_out = pid->K_I * pid->Integral_Error;
    }
    else
    {
        /* 误差过大，清空积分，防止起步阶段积分饱和 */
        pid->Integral_Error = 0.0f;
        i_out = 0.0f;
    }

    /* ---- D 项 ---- */
    if (pid->D_T > 0.0f)
    {
        if (pid->D_First == PID_D_First_DISABLE)
        {
            d_out = pid->K_D * (error - pid->Pre_Error) / pid->D_T;
        }
        else
        {
            /* 微分先行：对测量值求微分，目标突变时不产生冲击 */
            d_out = -pid->K_D * (pid->Now - pid->Pre_Now) / pid->D_T;
        }
    }

    /* ---- 前馈：按目标值的变化量提前给量 ---- */
    f_out = (pid->Target - pid->Pre_Target) * pid->K_F;

    pid->Out = p_out + i_out + d_out + f_out;

    if (pid->Out_Max != 0.0f)
    {
        pid->Out = PID_Constrain(pid->Out, -pid->Out_Max, pid->Out_Max);
    }

    /* ---- 保存本周期状态 ---- */
    pid->Pre_Now = pid->Now;
    pid->Pre_Target = pid->Target;
    pid->Pre_Error = error;

    return pid->Out;
}

void PID_Set_K_F(PID_TypeDef *pid, float kf)
{
    pid->K_F = kf;
}

void PID_Set_Dead_Zone(PID_TypeDef *pid, float dead_zone)
{
    pid->Dead_Zone = dead_zone;
}

void PID_Set_I_Variable_Speed(PID_TypeDef *pid, float a, float b)
{
    pid->I_Variable_Speed_A = a;
    pid->I_Variable_Speed_B = b;
}

void PID_Set_I_Separate_Threshold(PID_TypeDef *pid, float threshold)
{
    pid->I_Separate_Threshold = threshold;
}

void PID_Set_D_First(PID_TypeDef *pid, Enum_PID_D_First d_first)
{
    pid->D_First = d_first;
}

float PID_Get_Integral_Error(PID_TypeDef *pid)
{
    return pid->Integral_Error;
}

float PID_Get_Out(PID_TypeDef *pid)
{
    return pid->Out;
}
