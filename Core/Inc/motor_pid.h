//
// Created by Juniar on 2026/12/2.
//

#ifndef RM_MOTOR_PID_H
#define RM_MOTOR_PID_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 位置式 PID 控制器
 *
 * 输出直接作为 C620 的电流指令使用，取值范围 -16384 ~ 16384，
 * 对应电调输出的转矩电流 -20 A ~ 20 A。
 */
typedef struct
{
    float Kp;             /* 比例系数 */
    float Ki;             /* 积分系数 */
    float Kd;             /* 微分系数 */
    float Error;          /* 本次误差 */
    float Last_Error;     /* 上次误差，供微分项使用 */
    float Integral;       /* 误差累加值 */
    float Integral_Max;   /* 积分限幅，防止积分饱和 */
    float Output_Max;     /* 输出限幅，对应电流指令上下限 */
    float Output;         /* 输出值 */
} PID_TypeDef;

void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float integral_max, float output_max);

void PID_Reset(PID_TypeDef *pid);

float PID_Location_Calc(PID_TypeDef *pid, float target, float actual);

#ifdef __cplusplus
}
#endif

#endif //RM_MOTOR_PID_H
