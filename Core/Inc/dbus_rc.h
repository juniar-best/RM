//
// Created by Juniar on 2026/12/3.
//

#ifndef RM_DBUS_RC_H
#define RM_DBUS_RC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "stm32f4xx_hal.h"

/**
 * @brief DBUS 遥控器接收（移植自 HNU_Embedded_Framework 的 rc_dbus 模块）
 *
 * 硬件通路：DT7 接收机 → 开发板 C 型的 DBUS 接口（含反相电路）→ USART3_RX（PC11）
 * 串口参数：100000 bps、8 数据位、偶校验、1 停止位（即 100k 8E1）
 * 接收方式：DMA 双缓冲 + 空闲中断，每帧 18 字节，接收机约 70 Hz 发送
 */

/* DMA 缓冲区长度，比帧长多留余量，防止 DMA 越界写 */
#define DBUS_RX_BUF_NUM       36u

/* 一帧的有效长度 */
#define DBUS_FRAME_SIZE       18u

/* 超过这个时间没收到新帧，判定为离线，单位 ms */
#define DBUS_TIMEOUT_MS       100u

/* 通道值的合法上限，超过即认为数据异常 */
#define RC_DBUS_MAX_VALUE     660

/**
 * @brief 拨杆位置
 */
enum
{
    RC_UP = 1,      /* 上 */
    RC_MI = 3,      /* 中 */
    RC_DN = 2,      /* 下 */
};

/**
 * @brief 解析后的遥控器数据
 */
typedef struct
{
    /* 摇杆通道，数值范围 -660 ~ 660 */
    int16_t ch1;        /* 右侧左右 */
    int16_t ch2;        /* 右侧上下 */
    int16_t ch3;        /* 左侧左右 */
    int16_t ch4;        /* 左侧上下 */

    /* 拨杆，上中下分别为 1、3、2 */
    uint8_t sw1;        /* 左侧拨杆 */
    uint8_t sw2;        /* 右侧拨杆 */

    /* 鼠标数据 */
    struct
    {
        int16_t x;
        int16_t y;
        uint8_t l;      /* 左键，1 为按下 */
        uint8_t r;      /* 右键，1 为按下 */
    } mouse;

    /* 键盘按键，按位对应 */
    union
    {
        uint16_t key_code;
        struct
        {
            uint16_t W : 1;
            uint16_t S : 1;
            uint16_t A : 1;
            uint16_t D : 1;
            uint16_t SHIFT : 1;
            uint16_t CTRL : 1;
            uint16_t Q : 1;
            uint16_t E : 1;
            uint16_t R : 1;
            uint16_t F : 1;
            uint16_t G : 1;
            uint16_t Z : 1;
            uint16_t X : 1;
            uint16_t C : 1;
            uint16_t V : 1;
            uint16_t B : 1;
        } bit;
    } kb;

    /* 左侧拨轮，数值范围 -660 ~ 660 */
    int16_t wheel;
} DBUS_DataTypeDef;

/**
 * @brief 解析结果，[0] 为当前帧，[1] 为上一帧
 *
 * 需要做边沿判断（例如检测拨杆是否刚被拨动）时用 [1] 与 [0] 比较。
 */
extern DBUS_DataTypeDef DBUS_Data[2];

/**
 * @brief 初始化遥控器接收
 *
 * 内部完成 USART3、PC11、DMA1 Stream1 的配置，并开启 DMA 双缓冲与空闲中断。
 * 不依赖 CubeMX 生成的 usart.c，因此不要把 CubeMX 里的 USART3 也打开。
 */
void DBUS_Init(void);

/**
 * @brief 获取遥控器数据
 *
 * 若已超过 DBUS_TIMEOUT_MS 未收到新帧，返回的数据会被清零、拨杆置为上，
 * 调用方可以直接使用，不必额外判断在线状态。
 *
 * @return 指向 [0]（当前帧）的指针
 */
DBUS_DataTypeDef *DBUS_Get_Data(void);

/**
 * @brief 查询遥控器是否在线
 *
 * @return 1 在线，0 离线
 */
uint8_t DBUS_Is_Online(void);

/**
 * @brief 串口空闲中断处理，需在 USART3_IRQHandler 中调用
 *
 * USART3 的中断服务函数由 CubeMX 生成在 stm32f4xx_it.c 中，
 * 其内部只调用 HAL_UART_IRQHandler，而 HAL 不处理空闲中断，
 * 因此在 USER CODE BEGIN USART3_IRQn 0 区调用本函数补上这部分逻辑。
 */
void DBUS_IDLE_Handler(void);

#ifdef __cplusplus
}
#endif

#endif //RM_DBUS_RC_H
