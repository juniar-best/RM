//
// Created by Juniar on 2026/12/3.
//

/**
  ******************************************************************************
  * @file    dvc_vofa.c
  * @brief   VOFA+ 波形上位机驱动
  *
  * 为什么用中断发送而不是阻塞发送：
  *   本函数在 TIM1 中断（控制环）里被调用，阻塞发送 36 字节要 3 ms 以上，
  *   会把 10 ms 的控制周期直接拖垮。
  ******************************************************************************
  */

#include "../Inc/dvc_vofa.h"

#include "usart.h"

#include <stdio.h>

/* 静态缓冲区：HAL_UART_Transmit_IT 是异步发送，缓冲区必须活到发送结束 */
static char Vofa_Tx_Buf[VOFA_TX_BUF_SIZE];

void VOFA_Send(int16_t speed_rpm, int16_t target_rpm, int16_t current, int16_t pid_out)
{
    /* 上一帧还在发送中就丢弃本帧，避免 HAL_BUSY 或阻塞控制环 */
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    int len = snprintf(Vofa_Tx_Buf, sizeof(Vofa_Tx_Buf),
                       "%d,%d,%d,%d\n",
                       (int)speed_rpm, (int)target_rpm, (int)current, (int)pid_out);

    if (len > 0)
    {
        HAL_UART_Transmit_IT(&huart1, (uint8_t *)Vofa_Tx_Buf, (uint16_t)len);
    }
}
