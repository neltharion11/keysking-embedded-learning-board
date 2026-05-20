/*
 * @file    ws2812.h
 * @brief   WS2812 智能 LED 灯带驱动 — 头文件
 *
 * @details
 * WS2812 是一种单线归零码（One-Wire NRZ）通信的 RGB LED 灯珠。
 * 每个灯珠内置驱动 IC，数据从 DIN 输入、DOUT 级联输出到下一颗。
 * 本驱动使用 STM32 定时器的 PWM 输出 + DMA 自动传输的方式，
 * 精确产生 WS2812 所需的 0 码和 1 码脉冲宽度波形。
 *
 * 通信接口：
 *   - 数据线：PB4 (TIM3_CH1 的 PWM 输出引脚)
 *   - 定时器：TIM3, CH1, PWM Mode 1
 *   - DMA：DMA1_Channel6, 存储器到外设, 半字传输
 *
 * 时序说明（基于 72MHz 定时器时钟, 预分频器=0）：
 *   定时器周期 = 90 个 tick → PWM 频率 ≈ 800 kHz, 每 bit 时长 ≈ 1.25 µs
 *   逻辑 0: 高电平 ~29 ticks (~0.40 µs) + 低电平 ~61 ticks (~0.85 µs)
 *   逻辑 1: 高电平 ~61 ticks (~0.85 µs) + 低电平 ~29 ticks (~0.40 µs)
 *   RESET 信号: 持续低电平 >50 µs（由末尾填充的 120 个零值 slot 保证）
 *
 * 数据格式（每颗灯珠 24 bit）： G8(bit15~8) R8(bit7~0) B8(bit23~16)
 *   WS2812 内部颜色顺序为 GRB, 但本驱动按 RGB 顺序存储和写入。
 *   （出厂测试发现写入顺序与实际颜色顺序需要对照调整）
 */

#ifndef WS2812_H
#define WS2812_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * ======================== 宏定义 ========================
 */

/** @brief 本驱动支持的最大灯珠数量 */
#define WS2812_MAX_PIXELS         16U

/**
 * @brief RESET 信号的填充槽位数
 *
 * WS2812 要求两个数据帧之间至少 50 µs 的低电平作为 RESET。
 * 每个 PWM slot = 90 ticks ≈ 1.25 µs, 120 slots ≈ 150 µs, 满足要求。
 */
#define WS2812_RESET_SLOTS        120U

/**
 * @brief PWM 缓冲区的总长度
 *
 * 每颗灯珠 24 bit (R/G/B 各 8 bit) × 灯珠数 + RESET 槽位。
 * 每个缓冲区元素是一个 uint16_t, 直接作为 TIM 的 CCR 值写入。
 */
#define WS2812_PWM_BUFFER_LENGTH  ((WS2812_MAX_PIXELS * 24U) + WS2812_RESET_SLOTS)

/** @brief 默认亮度值 (0~255), 96 ≈ 37.6% */
#define WS2812_DEFAULT_BRIGHTNESS 96U

/*
 * ======================== 枚举类型 ========================
 */

/**
 * @brief WS2812 灯效模式枚举
 *
 * 这些模式由上层应用逻辑驱动, 本驱动仅提供底层像素设置和显示刷新。
 * MODE_COUNT 用于数组边界检查, 不是一种有效模式。
 */
typedef enum
{
  WS2812_MODE_RAINBOW = 0,   /**< 彩虹流水效果 */
  WS2812_MODE_BREATH,        /**< 呼吸灯效果 */
  WS2812_MODE_CHASE,         /**< 追逐/跑马灯效果 */
  WS2812_MODE_COMET,         /**< 彗星拖尾效果 */
  WS2812_MODE_COUNT          /**< 模式总数（非有效模式, 用于边界检查） */
} WS2812_Mode_t;

/*
 * ======================== 结构体类型 ========================
 */

/**
 * @brief WS2812 灯带句柄结构体
 *
 * 保存灯带的所有状态和配置信息。
 * 使用者通过 WS2812_Init() 初始化后, 调用各种 API 控制灯带。
 */
typedef struct
{
  TIM_HandleTypeDef *htim;                          /**< 定时器句柄指针, 用于产生 PWM 波形 */
  uint32_t channel;                                 /**< 定时器通道号, 如 TIM_CHANNEL_1 */
  uint16_t pixel_count;                             /**< 实际使用的灯珠数量, ≤ WS2812_MAX_PIXELS */
  uint8_t brightness;                               /**< 全局亮度系数 (0~255), 0=灭 255=全亮 */
  WS2812_Mode_t mode;                               /**< 当前灯效模式 */
  uint8_t pixels[WS2812_MAX_PIXELS][3];             /**< 像素颜色缓冲区 [灯珠索引][R/G/B] */
  uint16_t pwm_buffer[WS2812_PWM_BUFFER_LENGTH];    /**< PWM 占空比序列缓冲区, 每个元素是 CCR 值 */
  volatile uint8_t busy;                            /**< 忙标志, 1=正在 DMA 传输中, 0=空闲 */
} WS2812_HandleTypeDef;

/*
 * ======================== 函数声明 ========================
 */

/**
 * @brief   初始化 WS2812 灯带
 * @param   strip        灯带句柄指针
 * @param   htim         已配置的定时器句柄（需支持 PWM 输出）
 * @param   channel      定时器通道号（如 TIM_CHANNEL_1）
 * @param   pixel_count  灯珠数量（最大 WS2812_MAX_PIXELS）
 * @return  无
 */
void WS2812_Init(WS2812_HandleTypeDef *strip,
                 TIM_HandleTypeDef *htim,
                 uint32_t channel,
                 uint16_t pixel_count);

/**
 * @brief   清除所有灯珠颜色（全部设为 0, 即熄灭）
 * @param   strip  灯带句柄指针
 * @return  无
 */
void WS2812_Clear(WS2812_HandleTypeDef *strip);

/**
 * @brief   设置全局亮度
 * @param   strip       灯带句柄指针
 * @param   brightness  亮度值 (0~255)
 * @return  无
 */
void WS2812_SetBrightness(WS2812_HandleTypeDef *strip, uint8_t brightness);

/**
 * @brief   设置灯效模式
 * @param   strip  灯带句柄指针
 * @param   mode   模式枚举值
 * @return  无
 */
void WS2812_SetMode(WS2812_HandleTypeDef *strip, WS2812_Mode_t mode);

/**
 * @brief   获取当前灯效模式
 * @param   strip  灯带句柄指针（const）
 * @return  当前模式枚举值
 */
WS2812_Mode_t WS2812_GetMode(const WS2812_HandleTypeDef *strip);

/**
 * @brief   获取灯效模式的字符串名称
 * @param   mode  模式枚举值
 * @return  模式名称字符串指针
 */
const char *WS2812_GetModeName(WS2812_Mode_t mode);

/**
 * @brief   设置单颗灯珠的 RGB 颜色
 * @param   strip  灯带句柄指针
 * @param   index  灯珠索引 (0 ~ pixel_count-1)
 * @param   red    R 分量 (0~255)
 * @param   green  G 分量 (0~255)
 * @param   blue   B 分量 (0~255)
 * @return  无
 * @note    颜色数据暂存于 pixels 缓冲区, 调用 WS2812_Show 后才实际输出到灯带。
 */
void WS2812_SetPixelRGB(WS2812_HandleTypeDef *strip,
                        uint16_t index,
                        uint8_t red,
                        uint8_t green,
                        uint8_t blue);

/**
 * @brief   将所有灯珠填充为同一颜色
 * @param   strip  灯带句柄指针
 * @param   red    R 分量 (0~255)
 * @param   green  G 分量 (0~255)
 * @param   blue   B 分量 (0~255)
 * @return  无
 */
void WS2812_Fill(WS2812_HandleTypeDef *strip, uint8_t red, uint8_t green, uint8_t blue);

/**
 * @brief   将像素缓冲区数据刷新到灯带
 *
 * 本函数将 pixels 中的 RGB 数据经过亮度缩放后,
 * 逐 bit 编码为 PWM 占空比序列填入 pwm_buffer,
 * 然后启动 DMA 传输, 由定时器自动逐个周期输出 PWM 波形。
 *
 * @param   strip  灯带句柄指针
 * @return  HAL_OK     传输成功
 * @return  HAL_ERROR  参数错误或 DMA 启动失败
 * @return  HAL_TIMEOUT  传输超时
 *
 * @note    本函数为阻塞式, 会等待 DMA 传输完成或超时。
 *          传输期间不能再次调用 Show()。
 */
HAL_StatusTypeDef WS2812_Show(WS2812_HandleTypeDef *strip);

#ifdef __cplusplus
}
#endif

#endif /* WS2812_H */
