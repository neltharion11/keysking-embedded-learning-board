/*
 * @file    sg90.h
 * @brief   SG90 微型舵机 PWM 驱动 — 头文件
 *
 * @details
 * SG90 是一种廉价、通用的微型舵机 (Servo Motor)。
 * 控制方式为 50 Hz 的 PWM 信号（周期 20 ms）:
 *   - 脉宽 (高电平持续时间) 决定舵机旋转角度
 *   - 0.5  ms 脉宽 → 0°
 *   - 1.0  ms 脉宽 → 45°
 *   - 1.5  ms 脉宽 → 90° (中立/中位)
 *   - 2.0  ms 脉宽 → 135°
 *   - 2.5  ms 脉宽 → 180°
 *
 * 通信接口：
 *   - 控制信号线: 连接到 STM32 定时器的 PWM 输出引脚
 *   - 定时器: 需配置为 50 Hz PWM (周期 20 ms)
 *   - 通过改变定时器 CCR 值调整脉宽
 *
 * @note
 * 定时器 PWM 周期的计算:
 *   假设定时器时钟 = 72 MHz, 预分频器 PSC = 71
 *   则定时器频率 = 72 MHz / (71+1) = 1 MHz (1 tick = 1 µs)
 *   要得到 50 Hz (周期 20 ms = 20000 µs):
 *   需要 ARR = 20000 - 1 = 19999
 *   这样 CCR 的值直接等于脉宽微秒数 (如 1500 = 1.5 ms)
 */

#ifndef SG90_H
#define SG90_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * ======================== 宏定义 ========================
 */

/**
 * @brief SG90 最小脉宽 (µs)
 *
 * 对应 0° 角度。
 * SG90 数据手册指定脉宽范围为 500 µs 到 2500 µs。
 */
#define SG90_MIN_PULSE_US            500U

/**
 * @brief SG90 最大脉宽 (µs)
 *
 * 对应 180° 角度。
 * 部分舵机可能支持略大的角度, 但标准范围到 180°。
 */
#define SG90_MAX_PULSE_US           2500U

/**
 * @brief SG90 中立脉宽 (µs)
 *
 * 对应 90° 角度（中位）。
 * 舵机在此位置时输出臂与机身垂直（在标准安装下）。
 */
#define SG90_NEUTRAL_PULSE_US       1500U

/**
 * @brief SG90 最大旋转角度 (°)
 *
 * 标准 SG90 旋转范围为 0° ~ 180°。
 */
#define SG90_MAX_ANGLE_DEG           180.0f

/**
 * @brief 默认步进角度 (°)
 *
 * 在需要逐步旋转的场景中使用。
 * 例如按键控制舵机时, 每次按下增加/减少 5°。
 */
#define SG90_DEFAULT_STEP_DEG          5.0f

/*
 * ======================== 结构体类型 ========================
 */

/**
 * @brief SG90 舵机句柄结构体
 *
 * 保存舵机的配置参数和当前状态。
 * 支持自定义脉宽范围, 以适应不同品牌/型号的舵机差异。
 */
typedef struct
{
  TIM_HandleTypeDef *htim;      /**< 定时器句柄指针, 用于产生 50Hz PWM 信号 */
  uint32_t channel;             /**< 定时器通道号 (如 TIM_CHANNEL_1/2/3) */
  uint16_t min_pulse_us;        /**< 最小脉宽 (µs), 对应 0° */
  uint16_t max_pulse_us;        /**< 最大脉宽 (µs), 对应最大角度 */
  uint16_t neutral_pulse_us;    /**< 中立脉宽 (µs), 对应中位角度 */
  float max_angle_deg;          /**< 最大旋转角度 (°) */
  float current_angle_deg;      /**< 当前角度 (°) */
} SG90_HandleTypeDef;

/*
 * ======================== 函数声明 ========================
 */

/**
 * @brief   初始化 SG90 舵机
 *
 * 设置舵机句柄的默认参数 (500~2500 µs, 180°),
 * 并将舵机旋转到中位 (90°)。
 *
 * @param   servo    舵机句柄指针
 * @param   htim     已配置为 50Hz PWM 的定时器句柄
 * @param   channel  定时器通道号
 * @return  无
 */
void SG90_Init(SG90_HandleTypeDef *servo,
               TIM_HandleTypeDef *htim,
               uint32_t channel);

/**
 * @brief   设置舵机旋转角度
 * @param   servo      舵机句柄指针
 * @param   angle_deg  目标角度 (°), 范围会被钳制在 [0, max_angle_deg]
 * @return  无
 *
 * @note    本函数会自动将角度转换为脉宽并写入 CCR 寄存器。
 *          角度到脉宽的转换使用线性插值公式。
 */
void SG90_SetAngle(SG90_HandleTypeDef *servo, float angle_deg);

/**
 * @brief   直接设置 PWM 脉宽 (µs)
 *
 * 更底层的控制方式, 绕过角度计算直接控制舵机。
 *
 * @param   servo     舵机句柄指针
 * @param   pulse_us  脉宽 (µs), 会被钳制在 [min_pulse_us, max_pulse_us]
 * @return  无
 */
void SG90_SetPulseUs(SG90_HandleTypeDef *servo, uint16_t pulse_us);

/**
 * @brief   将舵机旋转到中位 (90°)
 * @param   servo  舵机句柄指针
 * @return  无
 */
void SG90_Center(SG90_HandleTypeDef *servo);

/**
 * @brief   获取当前舵机角度
 * @param   servo  舵机句柄指针 (const)
 * @return  当前角度 (°), 如果指针为空返回 0.0f
 */
float SG90_GetAngle(const SG90_HandleTypeDef *servo);

/**
 * @brief   将角度转换为对应的脉宽 (µs)
 * @param   servo      舵机句柄指针 (const)
 * @param   angle_deg  角度 (°)
 * @return  对应的脉宽值 (µs)
 *
 * @note    转换公式:
 *           pulse_us = min_pulse_us + (angle_deg / max_angle_deg) × (max_pulse_us - min_pulse_us)
 *           即角度在 0°~180° 范围内线性映射到 500~2500 µs。
 */
uint16_t SG90_AngleToPulseUs(const SG90_HandleTypeDef *servo, float angle_deg);

#ifdef __cplusplus
}
#endif

#endif /* SG90_H */
