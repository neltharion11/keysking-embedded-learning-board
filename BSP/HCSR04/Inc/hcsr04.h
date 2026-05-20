/*
 * @file    hcsr04.h
 * @brief   HC-SR04 / HC-SR04-P 超声波测距模块驱动头文件
 *          通信接口：GPIO（TRIG 触发引脚 + ECHO 回响引脚）
 *          测距原理：TRIG 引脚发送 >=10us 高电平脉冲，模块自动发射 40kHz 超声波，
 *          然后 ECHO 引脚输出高电平，其宽度等于超声波往返飞行时间。
 *          距离 = 高电平宽度(us) × 声速(0.0343 cm/us) / 2（往返除 2）
 * @note    1. 测距范围 2cm ~ 450cm，精度约 3mm。
 *          2. ECHO 信号为 5V 电平，STM32 GPIO 为 3.3V 容忍，需加电平转换或分压电阻。
 *          3. 本驱动使用 DWT（数据观察点与跟踪）模块实现微秒级延时，
 *             替代 HAL_Delay（仅毫秒级）和定时器（占用硬件资源）。
 *          4. 驱动支持非阻塞模式：Trigger 启动测量后，通过 HCSR04_Process 轮询超时，
 *             通过外部中断或轮询 ECHO 电平调用 HCSR04_HandleEchoEdge。
 */

#ifndef HCSR04_H
#define HCSR04_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * HC-SR04 时序参数宏定义
 */
#define HCSR04_TRIGGER_PULSE_US         15U     /* TRIG 触发脉冲宽度：15us（数据手册要求 >=10us） */
#define HCSR04_MEASUREMENT_PERIOD_MS    100U    /* 两次测量的最小间隔：100ms（避免声波串扰） */
#define HCSR04_ECHO_TIMEOUT_US          30000U  /* ECHO 超时时间：30ms（对应约 5m 距离，超过模块最大量程） */
#define HCSR04_MAX_DISTANCE_CM          450.0f  /* 模块有效最大量程：450cm */

/**
 * @struct  HCSR04_HandleTypeDef
 * @brief   HC-SR04 超声波传感器句柄结构体
 *          包含 TRIG/ECHO 引脚信息、测量状态标志和时间戳
 */
typedef struct
{
  GPIO_TypeDef *trig_port;                /**< TRIG 触发引脚所在 GPIO 端口 */
  uint16_t      trig_pin;                 /**< TRIG 触发引脚号 */
  GPIO_TypeDef *echo_port;                /**< ECHO 回响引脚所在 GPIO 端口 */
  uint16_t      echo_pin;                 /**< ECHO 回响引脚号 */

  volatile uint8_t  waiting_for_echo;     /**< 是否在等待 ECHO 信号：1=已触发正在等回响，0=空闲 */
  volatile uint8_t  measurement_ready;    /**< 测量结果是否就绪：1=已完成一次测量，0=未就绪 */
  volatile uint32_t echo_rise_us;         /**< ECHO 上升沿的微秒时间戳（通过 DWT 获取） */
  volatile uint32_t echo_pulse_us;        /**< ECHO 高电平脉冲宽度（微秒），即超声波往返时间 */
  volatile uint32_t last_trigger_us;      /**< 上一次发送 TRIG 脉冲的微秒时间戳，用于超时判断 */

  float distance_cm;                      /**< 计算出的距离值（单位：厘米） */
} HCSR04_HandleTypeDef;

/* ---------- 初始化与控制 ---------- */

/**
 * @brief  初始化 HC-SR04 传感器句柄
 * @param  sensor    传感器句柄指针（输出参数）
 * @param  trig_port TRIG 引脚所在的 GPIO 端口
 * @param  trig_pin  TRIG 引脚号
 * @param  echo_port ECHO 引脚所在的 GPIO 端口
 * @param  echo_pin  ECHO 引脚号
 * @note   函数内部会：
 *         1. 使能 DWT 周期计数器（用于微秒级计时）
 *         2. 将 TRIG 引脚初始输出设为低电平
 *         3. 清零所有测量状态标志
 */
void HCSR04_Init(HCSR04_HandleTypeDef *sensor,
                 GPIO_TypeDef *trig_port,
                 uint16_t trig_pin,
                 GPIO_TypeDef *echo_port,
                 uint16_t echo_pin);

/**
 * @brief  发送 TRIG 触发脉冲，启动一次超声波测距
 * @param  sensor 传感器句柄指针
 * @note   发送 15us 高电平脉冲到 TRIG 引脚，模块收到后自动发射 8 个 40kHz 超声波脉冲。
 *         函数会将 waiting_for_echo 置 1 并记录触发时间戳。
 *         测量完成后需调用 HCSR04_HandleEchoEdge 或 HCSR04_Process 获取结果。
 */
void HCSR04_Trigger(HCSR04_HandleTypeDef *sensor);

/**
 * @brief  处理 ECHO 引脚的边沿事件（由外部中断或轮询调用）
 * @param  sensor     传感器句柄指针
 * @param  echo_level 当前的 ECHO 引脚电平（GPIO_PIN_SET=高/上升沿，GPIO_PIN_RESET=低/下降沿）
 * @note   上升沿（GPIO_PIN_SET）：记录当前微秒时间戳到 echo_rise_us
 *         下降沿（GPIO_PIN_RESET）：计算脉冲宽度和距离，设置 measurement_ready
 *         distance_cm = pulse_us * 0.0343 / 2
 *         其中 0.0343 是声速（343m/s 换算为 cm/us），除以 2 是因为往返时间
 */
void HCSR04_HandleEchoEdge(HCSR04_HandleTypeDef *sensor, GPIO_PinState echo_level);

/**
 * @brief  定期轮询处理函数：检查 ECHO 是否超时
 * @param  sensor 传感器句柄指针
 * @note   如果触发后超过 HCSR04_ECHO_TIMEOUT_US (30ms) 未收到下降沿，
 *         认为测量超时（可能是无障碍物或模块故障），
 *         清除 waiting_for_echo 标志并将距离置零。
 *         建议在主循环或定时器中断中每隔几 ms 调用一次。
 */
void HCSR04_Process(HCSR04_HandleTypeDef *sensor);

/* ---------- 结果查询 ---------- */

/**
 * @brief  检查一次测量是否完成
 * @param  sensor 传感器句柄指针（const）
 * @return 1 表示测量结果已就绪，0 表示尚未完成
 */
uint8_t HCSR04_IsMeasurementReady(const HCSR04_HandleTypeDef *sensor);

/**
 * @brief  获取测量距离（厘米）
 * @param  sensor 传感器句柄指针（const）
 * @return 距离值（厘米），如果尚未测量或超时返回 0.0f
 */
float HCSR04_GetDistanceCm(const HCSR04_HandleTypeDef *sensor);

/**
 * @brief  获取 ECHO 脉冲宽度（微秒）
 * @param  sensor 传感器句柄指针（const）
 * @return ECHO 高电平持续时间（微秒），即超声波往返飞行时间
 * @note   可用于手动计算距离或调试
 */
uint32_t HCSR04_GetPulseWidthUs(const HCSR04_HandleTypeDef *sensor);

/* ---------- 微秒级延时工具 ---------- */

/**
 * @brief  获取当前微秒时间戳（基于 DWT 周期计数器）
 * @return 从系统启动到现在的微秒数
 * @note   DWT（Data Watchpoint and Trace）是 Cortex-M3/M4 内核的调试组件，
 *         CYCCNT 寄存器以 CPU 内核时钟频率递增。
 *         通过 SystemCoreClock / 1000000 将 CPU 周期数转换为微秒数。
 */
uint32_t HCSR04_GetMicros(void);

/**
 * @brief  微秒级延时（忙等待）
 * @param  delay_us 需要延时的微秒数
 * @note   通过轮询 DWT->CYCCNT 实现，精度取决于 CPU 主频。
 *         适用于对时序要求精确的场景（如 TRIG 脉冲宽度控制）。
 */
void HCSR04_DelayUs(uint32_t delay_us);

#ifdef __cplusplus
}
#endif

#endif
