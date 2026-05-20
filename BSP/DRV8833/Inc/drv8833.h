/*
 * @file    drv8833.h
 * @brief   DRV8833 直流有刷电机驱动（H 桥）— 头文件
 *
 * @details
 * DRV8833 是一款双通道 H 桥电机驱动芯片, 可驱动两路直流有刷电机
 * 或一路步进电机。每路 H 桥由两个输入引脚 (IN1, IN2) 控制。
 *
 * IN1/IN2 控制逻辑 (真值表):
 *   ┌─────────────┬─────────────┬──────────────────┐
 *   │    IN1      │    IN2      │    电机状态      │
 *   ├─────────────┼─────────────┼──────────────────┤
 *   │    PWM      │     0       │  正转 (Fast Decay) │
 *   │     0       │    PWM      │  反转 (Fast Decay) │
 *   │     1       │     1       │  刹车 (Brake)    │
 *   │     0       │     0       │  滑行/停止 (Coast)│
 *   └─────────────┴─────────────┴──────────────────┘
 *
 * 速度控制:
 *   通过 PWM 调节 IN1 或 IN2 输入的有效电平占空比来控制电机速度。
 *   PWM 频率通常为 20~100 kHz, 使用定时器互补通道输出。
 *
 * 通信接口:
 *   - 控制线: IN1, IN2 (连接到 STM32 定时器的两路 PWM 输出通道)
 *   - 使用同一定时器的两个不同通道, 便于同步控制
 */

#ifndef DRV8833_H
#define DRV8833_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * ======================== 枚举类型 ========================
 */

/**
 * @brief DRV8833 电机运行模式枚举
 *
 * 对应 DRV8833 数据手册的真值表:
 *   COAST:  IN1=0, IN2=0  — 电机自由滑行
 *   FORWARD: IN1=PWM, IN2=0 — 正转
 *   REVERSE: IN1=0, IN2=PWM — 反转
 *   BRAKE:  IN1=1, IN2=1  — 刹车 (两路同时高电平, 电机绕组短路制动)
 */
typedef enum
{
  DRV8833_MODE_COAST = 0,    /**< 滑行模式: 电机自由转动, 无制动力 */
  DRV8833_MODE_FORWARD,      /**< 正转模式: IN1=PWM, IN2=0 */
  DRV8833_MODE_REVERSE,      /**< 反转模式: IN1=0, IN2=PWM */
  DRV8833_MODE_BRAKE         /**< 刹车模式: IN1=1, IN2=1, 电机立即停止 */
} DRV8833_Mode_t;

/*
 * ======================== 结构体类型 ========================
 */

/**
 * @brief DRV8833 电机句柄结构体
 *
 * 保存一个电机的控制资源和状态。
 * 每个电机占用定时器的两个 PWM 通道 (IN1, IN2)。
 */
typedef struct
{
  TIM_HandleTypeDef *htim;          /**< 定时器句柄指针, 需配置为 PWM 输出模式 */
  uint32_t channel_in1;             /**< IN1 对应的定时器通道号 (如 TIM_CHANNEL_1) */
  uint32_t channel_in2;             /**< IN2 对应的定时器通道号 (如 TIM_CHANNEL_2) */
  uint32_t pwm_period;              /**< 定时器 PWM 周期 (ARR+1), 用于计算占空比 */
  int16_t speed_percent;            /**< 当前速度 (-100~100), 负值=反转, 正值=正转, 0=停止 */
  DRV8833_Mode_t mode;              /**< 当前运行模式 */
} DRV8833_HandleTypeDef;

/*
 * ======================== 函数声明 ========================
 */

/**
 * @brief   初始化 DRV8833 电机驱动
 *
 * 保存定时器句柄和通道配置, 获取 PWM 周期值,
 * 初始状态设为滑行 (Coast) 模式并停止电机。
 *
 * @param   motor         电机句柄指针
 * @param   htim          已配置为 PWM 输出的定时器句柄
 * @param   channel_in1   IN1 对应的定时器通道
 * @param   channel_in2   IN2 对应的定时器通道
 * @return  无
 *
 * @note    两个通道应属于同一个定时器实例。
 *          PWM 输出需在调用本函数之前由外部启动 (HAL_TIM_PWM_Start)。
 */
void DRV8833_Init(DRV8833_HandleTypeDef *motor,
                  TIM_HandleTypeDef *htim,
                  uint32_t channel_in1,
                  uint32_t channel_in2);

/**
 * @brief   设置电机速度
 *
 * 根据速度值的符号决定正转/反转:
 *   - speed_percent > 0: 正转, IN1=PWM, IN2=0
 *   - speed_percent < 0: 反转, IN1=0, IN2=PWM
 *   - speed_percent = 0: 停止 (Coast)
 *
 * 速度值会被钳制到 [-100, 100] 范围。
 *
 * @param   motor           电机句柄指针
 * @param   speed_percent  目标速度百分比 (-100 ~ 100)
 * @return  无
 */
void DRV8833_SetSpeed(DRV8833_HandleTypeDef *motor, int16_t speed_percent);

/**
 * @brief   停止电机 (滑行模式)
 *
 * 将 IN1 和 IN2 都设为低电平。
 * 电机在惯性下滑行减速, 比刹车模式更平缓。
 *
 * @param   motor  电机句柄指针
 * @return  无
 */
void DRV8833_Stop(DRV8833_HandleTypeDef *motor);

/**
 * @brief   刹车 (制动模式)
 *
 * 将 IN1 和 IN2 都设为高电平 (100% 占空比)。
 * DRV8833 内部 H 桥两下管导通, 电机绕组短路,
 * 产生反电动势制动电流, 电机快速停止。
 *
 * @param   motor  电机句柄指针
 * @return  无
 */
void DRV8833_Brake(DRV8833_HandleTypeDef *motor);

/**
 * @brief   获取当前速度
 * @param   motor  电机句柄指针 (const)
 * @return  当前速度值 (-100 ~ 100)
 */
int16_t DRV8833_GetSpeed(const DRV8833_HandleTypeDef *motor);

/**
 * @brief   获取当前运行模式
 * @param   motor  电机句柄指针 (const)
 * @return  当前模式枚举值
 */
DRV8833_Mode_t DRV8833_GetMode(const DRV8833_HandleTypeDef *motor);

/**
 * @brief   获取运行模式的字符串名称
 * @param   mode  模式枚举值
 * @return  模式名称字符串: "FWD" / "REV" / "BRK" / "CST"
 */
const char *DRV8833_GetModeName(DRV8833_Mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* DRV8833_H */
