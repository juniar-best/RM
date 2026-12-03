//
// Created by Juniar on 2026/12/2.
//

#ifndef RM_MOTOR_PID_H
#define RM_MOTOR_PID_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PID 控制器
 *
 * 输出直接作为 C620 的电流指令使用，取值范围 -16384 ~ 16384，
 * 对应电调输出的转矩电流 -20 A ~ 20 A。
 *   - 前馈 K_F：按目标值的变化率提前给量，跟踪阶跃时明显减小滞后
 *   - 变速积分 I_Variable_Speed：误差大时减弱积分，避免超调
 *   - 积分分离 I_Separate_Threshold：误差超过阈值时清空积分，防止起步饱和
 *   - 微分先行 D_First：对测量值而非误差求微分，目标突变时不会产生微分冲击
 */

/**
 * @brief 微分先行开关
 */
typedef enum
{
    PID_D_First_DISABLE = 0,    /* 对误差求微分 */
    PID_D_First_ENABLE,         /* 对测量值求微分 */
} Enum_PID_D_First;

/**
 * @brief PID 控制器
 */
typedef struct
{
    /* ---------------- 配置参数 ---------------- */

    float K_P;                    /* 比例系数 */
    float K_I;                    /* 积分系数 */
    float K_D;                    /* 微分系数 */
    float K_F;                    /* 前馈系数 */

    float I_Out_Max;              /* 积分限幅（积分项的输出上限），0 为不限制 */
    float Out_Max;               /* 输出限幅，0 为不限制 */

    float D_T;                    /* 调用周期，单位 s。必须与实际调用间隔一致 */

    float Dead_Zone;              /* 死区，|误差| 小于此值时不动作，0 为关闭 */

    float I_Variable_Speed_A;     /* 变速积分：内段阈值，误差小于它时满速积分 */
    float I_Variable_Speed_B;     /* 变速积分：过渡区宽度 */
    float I_Separate_Threshold;   /* 积分分离阈值，0 为关闭 */

    Enum_PID_D_First D_First;     /* 微分先行开关 */

    /* ---------------- 运行状态 ---------------- */

    float Target;                 /* 目标值 */
    float Now;                    /* 当前值 */
    float Integral_Error;         /* 积分累计值，单位是「误差·秒」 */
    float Out;                    /* 输出值 */

    float Pre_Now;                /* 上一周期的当前值 */
    float Pre_Target;             /* 上一周期的目标值 */
    float Pre_Error;              /* 上一周期的误差 */
} PID_TypeDef;

/**
 * @brief 初始化 PID，高级功能自动置为关闭
 *
 * @param pid       PID 结构体
 * @param kp        比例系数
 * @param ki        积分系数
 * @param kd        微分系数
 * @param i_out_max 积分项输出上限，0 为不限制
 * @param out_max   输出上限，0 为不限制
 * @param d_t       调用周期，单位 s（100 Hz 控制环填 0.01f）
 */
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float i_out_max, float out_max, float d_t);

/**
 * @brief 清空运行状态，切换目标或故障恢复时调用
 *
 * @param pid PID 结构体
 */
void PID_Reset(PID_TypeDef *pid);

/**
 * @brief 执行一次 PID 运算（位置式）
 *
 * @param pid    PID 结构体
 * @param target 目标值
 * @param now    当前值
 * @return 限幅后的输出
 */
float PID_Location_Calc(PID_TypeDef *pid, float target, float now);

/* ---------------- 高级功能，按需开启 ---------------- */

void PID_Set_K_F(PID_TypeDef *pid, float kf);
void PID_Set_Dead_Zone(PID_TypeDef *pid, float dead_zone);
void PID_Set_I_Variable_Speed(PID_TypeDef *pid, float a, float b);
void PID_Set_I_Separate_Threshold(PID_TypeDef *pid, float threshold);
void PID_Set_D_First(PID_TypeDef *pid, Enum_PID_D_First d_first);

float PID_Get_Integral_Error(PID_TypeDef *pid);
float PID_Get_Out(PID_TypeDef *pid);

#ifdef __cplusplus
}
#endif

#endif //RM_MOTOR_PID_H
