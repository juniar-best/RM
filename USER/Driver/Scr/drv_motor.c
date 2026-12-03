//
// Created by Juniar on 2026/12/3.
//

/**
  ******************************************************************************
  * @file    drv_motor.c
  * @brief   M3508 + C620 速度环驱动
  *
  * 对外只暴露三个接口：Motor_Init / Motor_Call_Back / Motor_Control_Task，
  * PID 实例与遥控器映射都在本文件内部
  ******************************************************************************
  */

#include "../Inc/drv_motor.h"

#include "../../Device/Inc/dbus_rc.h"
#include "../../Algorithm/Inc/motor_pid.h"
#include "time_base.h"

/* PID 调用周期由时基决定，避免两处各写一个 0.01 而对不上 */
#define MOTOR_PID_DT    ((float)TIME_BASE_PERIOD_MS / 1000.0f)

volatile Motor_TypeDef Motor1 = {0};

volatile float Target_RPM = 0.0f;

/* PID 输出的电流指令，供上位机观察指令与实际电流的差异 */
volatile int16_t Motor1_Pid_Out = 0;

/* 速度环 PID 实例，参数在 Motor_Init 里设置 */
static PID_TypeDef Speed_PID;

/**
 * @brief 将遥控器数据转换为控制指令
 *
 *   1. 用 rc_now 指针取当前帧
 *   2. 用 switch (sw2) 做拨杆状态机
 *   3. 通道值按 ch * RATIO / RC_DBUS_MAX_VALUE * MAX 折算
 *   4. 末尾统一 VAL_LIMIT 限幅
 *
 * 遥控器离线时 DBUS_Get_Data 会把数据清零、拨杆置为上，
 * 此时 ch4 为 0，目标转速自然归零，无需额外判断。
 */
static void Remote_To_Cmd(void)
{
    DBUS_DataTypeDef *rc_now = DBUS_Get_Data();

    switch (rc_now->sw2)
    {
    case RC_UP:
        /* 左摇杆上下控制转速，ch4 范围 -660 ~ 660 */
        Target_RPM = (float)rc_now->ch4 * RC_TARGET_MOVE_RATIO
                     / RC_DBUS_MAX_VALUE * MAX_TARGET_RPM;
        break;

    case RC_MI:
    case RC_DN:
    default:
        Target_RPM = 0.0f;
        break;
    }

    VAL_LIMIT(Target_RPM, -MAX_TARGET_RPM, MAX_TARGET_RPM);
}

void Motor_Init(void)
{
    /* 验收滤波器：全通配置，保证能收到 C620 的 0x201 反馈帧。
       必须在 CAN_Init 之前调用——它内部第一句就是 HAL_CAN_Start。 */
    CAN_Filter_Mask_Config(&hcan1, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    CAN_Init(&hcan1, Motor_Call_Back);

    PID_Init(&Speed_PID,
             6.0f,          /* Kp */
             10.0f,         /* Ki = 0.15 / 0.01，与按次累加的 0.15 等效 */
             0.0f,          /* Kd：转速信号噪声大，先不加微分 */
             2000.0f,       /* 积分项输出上限，约占输出上限的 25% */
             8000.0f,       /* 输出上限，8000 / 16384 × 20 A ≈ 9.8 A */
             MOTOR_PID_DT); /* 调用周期，随 TIME_BASE_PERIOD_MS 自动同步 */

    /* 启用积分分离：误差超过阈值时清空积分，避免大阶跃下的积分饱和。
       不加这一条时，目标快速下降会让积分往负方向一直累积，
       速度追上目标后积分来不及退出，把转速压到目标以下形成深下冲。 */
    PID_Set_I_Separate_Threshold(&Speed_PID, 200.0f);
}

void Motor_Call_Back(struct Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    /* 回传标识符 = 0x200 + 电调 ID，ID = 1 时就是 0x201 */
    if (Rx_Buffer->Header.StdId == 0x201)
    {
        /* DATA[2..3]：转子转速，高字节在前 */
        Motor1.Speed_RPM = (int16_t)((Rx_Buffer->Data[2] << 8) | Rx_Buffer->Data[3]);
        /* DATA[4..5]：实际转矩电流 */
        Motor1.Current   = (int16_t)((Rx_Buffer->Data[4] << 8) | Rx_Buffer->Data[5]);

        Motor1.Last_Rx_Tick = HAL_GetTick();
        Motor1.Online       = 1;
    }
}

void Motor_Control_Task(void)
{
    int16_t cmd;
    uint32_t now = HAL_GetTick();

    /* 每周期先刷新目标值，再进闭环 */
    Remote_To_Cmd();

    if ((Motor1.Online == 0) || ((now - Motor1.Last_Rx_Tick) > MOTOR_LOST_TIMEOUT_MS))
    {
        /* 反馈超时：电调未上电、接线断开或 ID 不匹配，
           清空 PID 状态并切断输出，避免积分继续累积 */
        PID_Reset(&Speed_PID);
        Motor1.Online = 0;
        cmd = 0;
    }
    else
    {
        /* 速度环：目标转速与实测转速的偏差 → 电流指令 */
        cmd = (int16_t)PID_Location_Calc(&Speed_PID, Target_RPM, (float)Motor1.Speed_RPM);
    }

    /* 对外暴露本周期实际下发的电流指令，供上位机与电调回传值对比 */
    Motor1_Pid_Out = cmd;

    CAN1_0x200_Tx_Data[0] = (uint8_t)(cmd >> 8);
    CAN1_0x200_Tx_Data[1] = (uint8_t)(cmd);

    CAN_Send_Data(&hcan1, 0x200, CAN1_0x200_Tx_Data, 8);
}
