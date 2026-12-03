//
// Created by Juniar on 2026/12/3.
//

#ifndef RM_DRV_MOTOR_H
#define RM_DRV_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "drv_can.h"

/* ---------------- 参数 ---------------- */

/* 摇杆行程缩放，大于 1 表示允许超程 */
#define RC_TARGET_MOVE_RATIO    1.0f

/* 摇杆打满对应的目标转速，单位 rpm（转子侧） */
#define MAX_TARGET_RPM          2000.0f

/* 反馈超时时间，超过则判为失联并切断输出，单位 ms */
#define MOTOR_LOST_TIMEOUT_MS   200u

/* 限幅宏，取自旧步兵 */
#define VAL_LIMIT(val, min, max) \
    do                           \
    {                            \
        if ((val) <= (min))      \
        {                        \
            (val) = (min);       \
        }                        \
        else if ((val) >= (max)) \
        {                        \
            (val) = (max);       \
        }                        \
    } while (0)

/* ---------------- 数据 ---------------- */

/**
 * @brief 电机反馈数据，由 CAN 接收中断写入
 */
typedef struct
{
    int16_t  Speed_RPM;      /* 转子转速，符号表示转向 */
    int16_t  Current;        /* 实际转矩电流，-16384 ~ 16384 */
    uint32_t Last_Rx_Tick;   /* 最后一次收到反馈的时刻 */
    uint8_t  Online;         /* 是否已收到过反馈帧 */
} Motor_TypeDef;

extern volatile Motor_TypeDef Motor1;
/* 目标转速 */
extern volatile float Target_RPM;
/* PID 输出的电流指令，-16384 ~ 16384，用于和电调回传的实际电流对比 */
extern volatile int16_t Motor1_Pid_Out;

/* ---------------- 接口 ---------------- */

/**
 * @brief 初始化电机驱动
 *
 * 完成 CAN 验收滤波器配置、启动 CAN、初始化速度环 PID 参数。
 * 必须在 MX_CAN1_Init() 之后调用。
 */
void Motor_Init(void);

/**
 * @brief CAN 接收回调：解析 C620 的 0x201 反馈帧
 *
 * @param Rx_Buffer CAN 接收结构体
 */
void Motor_Call_Back(struct Struct_CAN_Rx_Buffer *Rx_Buffer);

/**
 * @brief 速度环周期任务
 *
 * 由时基以 100 Hz 调用，运行在 TIM1 中断上下文中。
 * 依次完成：遥控器映射 → 失联判断 → PID 运算 → 0x200 报文发送。
 */
void Motor_Control_Task(void);

#ifdef __cplusplus
}
#endif

#endif //RM_DRV_MOTOR_H
