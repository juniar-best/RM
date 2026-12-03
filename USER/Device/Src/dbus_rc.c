//
// Created by Juniar on 2026/12/3.
//

/**
  ******************************************************************************
  * @file    dbus_rc.c
  * @brief   DBUS 遥控器接收
  *
  * 移植自 HNU_Embedded_Framework

  ******************************************************************************
  */

#include "../Inc/dbus_rc.h"

#include "usart.h"

#include <string.h>

/* CubeMX 只在 usart.h 里声明了 huart3，DMA 句柄需要自己 extern */
extern DMA_HandleTypeDef hdma_usart3_rx;

/* DMA 双缓冲，每个缓冲区都留了 2 倍帧长的余量 */
static uint8_t DBUS_Rx_Buf[2][DBUS_RX_BUF_NUM];

DBUS_DataTypeDef DBUS_Data[2];

/* 最后一次收到完整帧的时刻 */
static volatile uint32_t DBUS_Last_Rx_Tick = 0;

/* 已收到过至少一帧 */
static volatile uint8_t DBUS_Has_Received = 0;

/**
 * @brief 解析一帧 18 字节的 DBUS 数据
 *
 * @param buf 指向 DMA 缓冲区
 */
static void DBUS_Decode(uint8_t *buf)
{
    int16_t tmp;

    /* 先保存上一帧，保证 DBUS_Data[1] 是真正的「上一帧」，
       原实现把这句放在函数末尾，导致 [1] 永远等于 [0]，边沿判断失效 */
    DBUS_Data[1] = DBUS_Data[0];

    /* 四个摇杆通道，各占 11 位，减 1024 后范围为 -1024 ~ 1023 */
    DBUS_Data[0].ch1 = (int16_t)(((buf[0] | (buf[1] << 8)) & 0x07FF) - 1024);
    DBUS_Data[0].ch2 = (int16_t)((((buf[1] >> 3) | (buf[2] << 5)) & 0x07FF) - 1024);
    DBUS_Data[0].ch3 = (int16_t)((((buf[2] >> 6) | (buf[3] << 2) | (buf[4] << 10)) & 0x07FF) - 1024);
    DBUS_Data[0].ch4 = (int16_t)((((buf[4] >> 1) | (buf[5] << 7)) & 0x07FF) - 1024);

    /* 消除摇杆零点漂移，避免回中后仍输出几个数的残余量 */
    if ((DBUS_Data[0].ch1 <= 5) && (DBUS_Data[0].ch1 >= -5)) DBUS_Data[0].ch1 = 0;
    if ((DBUS_Data[0].ch2 <= 5) && (DBUS_Data[0].ch2 >= -5)) DBUS_Data[0].ch2 = 0;
    if ((DBUS_Data[0].ch3 <= 5) && (DBUS_Data[0].ch3 >= -5)) DBUS_Data[0].ch3 = 0;
    if ((DBUS_Data[0].ch4 <= 5) && (DBUS_Data[0].ch4 >= -5)) DBUS_Data[0].ch4 = 0;

    /* 拨杆：sw1 在 bit7:6，sw2 在 bit5:4 */
    DBUS_Data[0].sw1 = (uint8_t)((buf[5] >> 6) & 0x03);
    DBUS_Data[0].sw2 = (uint8_t)((buf[5] >> 4) & 0x03);

    /* 通道值越界说明数据异常，整帧丢弃 */
    tmp = DBUS_Data[0].ch1;
    if ((tmp > RC_DBUS_MAX_VALUE) || (tmp < -RC_DBUS_MAX_VALUE)) goto invalid;
    tmp = DBUS_Data[0].ch2;
    if ((tmp > RC_DBUS_MAX_VALUE) || (tmp < -RC_DBUS_MAX_VALUE)) goto invalid;
    tmp = DBUS_Data[0].ch3;
    if ((tmp > RC_DBUS_MAX_VALUE) || (tmp < -RC_DBUS_MAX_VALUE)) goto invalid;
    tmp = DBUS_Data[0].ch4;
    if ((tmp > RC_DBUS_MAX_VALUE) || (tmp < -RC_DBUS_MAX_VALUE)) goto invalid;

    /* 鼠标 */
    DBUS_Data[0].mouse.x = (int16_t)(buf[6] | (buf[7] << 8));
    DBUS_Data[0].mouse.y = (int16_t)(buf[8] | (buf[9] << 8));
    DBUS_Data[0].mouse.l = buf[12];
    DBUS_Data[0].mouse.r = buf[13];

    /* 键盘 */
    DBUS_Data[0].kb.key_code = (uint16_t)(buf[14] | (buf[15] << 8));

    /* 左侧拨轮 */
    DBUS_Data[0].wheel = (int16_t)((buf[16] | (buf[17] << 8)) - 1024);

    DBUS_Last_Rx_Tick = HAL_GetTick();
    DBUS_Has_Received = 1;
    return;

invalid:
    memset(&DBUS_Data[0], 0, sizeof(DBUS_DataTypeDef));
}

void DBUS_Init(void)
{
    DBUS_Last_Rx_Tick = 0;
    DBUS_Has_Received = 0;

    memset(DBUS_Data, 0, sizeof(DBUS_Data));
    DBUS_Data[0].sw1 = RC_UP;
    DBUS_Data[0].sw2 = RC_UP;
    DBUS_Data[1].sw1 = RC_UP;
    DBUS_Data[1].sw2 = RC_UP;

    /* UART 与 DMA 通道已由 MX_USART3_UART_Init 配置好（含 __HAL_LINKDMA），
       这里只接管 DMA 的双缓冲模式与串口的空闲中断。
       必须在 MX_USART3_UART_Init() 之后调用。 */

    __HAL_DMA_DISABLE(&hdma_usart3_rx);

    hdma_usart3_rx.Instance->PAR  = (uint32_t)&(USART3->DR);
    hdma_usart3_rx.Instance->M0AR = (uint32_t)DBUS_Rx_Buf[0];
    hdma_usart3_rx.Instance->M1AR = (uint32_t)DBUS_Rx_Buf[1];
    hdma_usart3_rx.Instance->NDTR = DBUS_RX_BUF_NUM;
    SET_BIT(hdma_usart3_rx.Instance->CR, DMA_SxCR_DBM);

    __HAL_DMA_ENABLE(&hdma_usart3_rx);

    /* DMA 接收请求 + 空闲中断 */
    SET_BIT(USART3->CR3, USART_CR3_DMAR);
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
}

uint8_t DBUS_Is_Online(void)
{
    if (DBUS_Has_Received == 0)
    {
        return 0;
    }

    return ((HAL_GetTick() - DBUS_Last_Rx_Tick) <= DBUS_TIMEOUT_MS) ? 1 : 0;
}

DBUS_DataTypeDef *DBUS_Get_Data(void)
{
    /* 离线时给出安全值：摇杆与拨轮归零、拨杆置上，调用方无需再判空 */
    if (DBUS_Is_Online() == 0)
    {
        memset(&DBUS_Data[0], 0, sizeof(DBUS_DataTypeDef));
        DBUS_Data[0].sw1 = RC_UP;
        DBUS_Data[0].sw2 = RC_UP;
    }

    return &DBUS_Data[0];
}

void DBUS_IDLE_Handler(void)
{
    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE) == RESET)
    {
        return;
    }

    uint16_t rx_len;
    volatile uint32_t tmp;

    /* 先读 SR 再读 DR，可同时清掉 IDLE 与可能存在的溢出标志 */
    tmp = USART3->SR;
    tmp = USART3->DR;
    (void)tmp;

    __HAL_DMA_DISABLE(&hdma_usart3_rx);

    rx_len = (uint16_t)(DBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR);
    hdma_usart3_rx.Instance->NDTR = DBUS_RX_BUF_NUM;

    if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET)
    {
        /* 当前指向缓冲区 0，说明刚收完的是缓冲区 0 */
        hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;
        __HAL_DMA_ENABLE(&hdma_usart3_rx);

        if (rx_len == DBUS_FRAME_SIZE)
        {
            DBUS_Decode(DBUS_Rx_Buf[0]);
        }
    }
    else
    {
        /* 当前指向缓冲区 1 */
        hdma_usart3_rx.Instance->CR &= ~DMA_SxCR_CT;
        __HAL_DMA_ENABLE(&hdma_usart3_rx);

        if (rx_len == DBUS_FRAME_SIZE)
        {
            DBUS_Decode(DBUS_Rx_Buf[1]);
        }
    }
}
