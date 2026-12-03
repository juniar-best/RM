//
// Created by Juniar on 2026/12/3.
//

#ifndef RM_DVC_VOFA_H
#define RM_DVC_VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief VOFA+ 波形上位机驱动（FireWater 文本协议）
 *
 * 硬件：USART1_TX（PA9），115200 8N1。
 * 串口的时钟、引脚、NVIC 由 CubeMX 生成的 MX_USART1_UART_Init 完成，
 * 本模块只负责组帧与发送，不再重复初始化外设。
 *
 * 注意 USART3 已被 DBUS 遥控器占用（100000 8E1），不能复用。
 *
 * 采用 FireWater 的「精简格式」，每帧发送四个数值：
 *   1000,1000,120,3400
 * 通道按顺序自动对应 I0 / I1 / I2 / I3：
 *   I0 = 实测转速   I1 = 目标转速
 *   I2 = 电调回传的实际转矩电流   I3 = PID 输出的电流指令
 *
 * I2 与 I3 一起看能判断电调是否跟上指令、有无饱和。
 * 通道名在 VOFA+ 控件里重命名后保存配置即可。
 */

/* 发送缓冲区长度 */
#define VOFA_TX_BUF_SIZE   96u

/**
 * @brief 推送一帧三通道数据
 *
 * 采用非阻塞发送：上一帧尚未发完时直接丢弃本帧，不会阻塞调用者。
 * 本函数在定时器中断中调用，务必保持短小。
 *
 * @param speed_rpm  实测转速
 * @param target_rpm 目标转速
 * @param current    电调回传的实际转矩电流
 * @param pid_out    PID 输出的电流指令
 */
void VOFA_Send(int16_t speed_rpm, int16_t target_rpm, int16_t current, int16_t pid_out);

#ifdef __cplusplus
}
#endif

#endif //RM_DVC_VOFA_H
