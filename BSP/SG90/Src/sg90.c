/*
 * @file    sg90.c
 * @brief   SG90 微型舵机 PWM 驱动 — 实现文件
 *
 * @details
 * ============================ SG90 舵机工作原理 ============================
 *
 * SG90 是一种微型舵机, 内部包含直流电机、减速齿轮组、位置反馈电位计
 * 和控制电路。控制信号为 50 Hz 的 PWM 方波 (周期 20 ms)。
 *
 * PWM 脉宽 (高电平持续时间) 与角度的对应关系:
 *   ┌─────────────────────┬─────────────┐
 *   │     脉宽 (µs)       │  角度 (°)   │
 *   ├─────────────────────┼─────────────┤
 *   │        500          │      0      │
 *   │        1000         │     45      │
 *   │        1500         │     90      │  ← 中立/中位
 *   │        2000         │    135      │
 *   │        2500         │    180      │
 *   └─────────────────────┴─────────────┘
 *
 * 舵机内部的控制芯片根据高电平脉宽与内部电位计反馈比较,
 * 驱动电机旋转至目标位置。脉宽每变化约 5.56 µs 对应 1°。
 *
 * ============================ 定时器配置说明 ============================
 *
 * 要产生 50 Hz / 20 ms 周期的 PWM, 定时器参数推荐如下
 * (以 72 MHz 定时器时钟为例):
 *
 *   预分频器 PSC = 71       → 定时器频率 = 72 MHz / 72 = 1 MHz
 *   自动重装载 ARR = 19999  → PWM 周期 = 20000 ticks = 20 ms
 *
 * 这样, 定时器的 CCR 值直接等于脉宽的微秒数:
 *   CCR = 500  → 脉宽 500 µs  →  0°
 *   CCR = 1500 → 脉宽 1500 µs → 90°
 *   CCR = 2500 → 脉宽 2500 µs → 180°
 *
 * 本驱动不配置定时器参数, 使用者在外部初始化定时器后传入句柄。
 *
 * ============================ 注意事项 ============================
 *
 * 1. 舵机启动时会有瞬间大电流, 建议外部供电, 避免从 STM32 的 5V 引脚取电。
 * 2. 频繁改变角度会增加舵机磨损和电源负担。
 * 3. 部分 SG90 的实际角度范围可能略小于 180°,
 *    可通过修改 max_angle_deg 和脉冲范围来适配。
 * 4. SG90 反应速度约为 0.1~0.12 sec/60° (4.8V 时),
 *    设置角度变化频率时需要考虑此因素。
 */

#include "sg90.h"

/**
 * @brief   将角度钳制在有效范围内
 *
 * 如果输入角度小于 0°, 返回 0°。
 * 如果输入角度大于 max_angle_deg, 返回 max_angle_deg。
 *
 * @param   servo      舵机句柄指针 (const), 用于获取 max_angle_deg
 * @param   angle_deg  待钳制的角度值 (°)
 * @return  钳制后的角度值 (°), 范围 [0, max_angle_deg]
 */
static float SG90_ClampAngle(const SG90_HandleTypeDef *servo, float angle_deg)
{
  /* 下限钳制: 舵机不能旋转到负角度 */
  if (angle_deg < 0.0f)
  {
    return 0.0f;
  }

  /* 上限钳制: 不超过最大角度, 保护舵机机械结构 */
  if (angle_deg > servo->max_angle_deg)
  {
    return servo->max_angle_deg;
  }

  return angle_deg;
}

/**
 * @brief   初始化 SG90 舵机
 *
 * 初始化舵机句柄各字段为默认值, 并将舵机旋转到中位 (90°)。
 * 中位脉宽 1500 µs 对应舵机输出臂与机身垂直。
 *
 * @param   servo    舵机句柄指针
 * @param   htim     已配置为 50Hz PWM 的定时器句柄
 *                    (建议 ARR=19999, PSC 使定时器频率=1MHz)
 * @param   channel  定时器通道号 (如 TIM_CHANNEL_1/2/3/4)
 * @return  无
 */
void SG90_Init(SG90_HandleTypeDef *servo,
               TIM_HandleTypeDef *htim,
               uint32_t channel)
{
  /* 参数合法性检查 */
  if ((servo == NULL) || (htim == NULL))
  {
    return;
  }

  /* 保存定时器配置 */
  servo->htim = htim;
  servo->channel = channel;

  /*
   * 设置 SG90 标准参数:
   *   min_pulse_us    = 500  µs (0°)
   *   max_pulse_us    = 2500 µs (180°)
   *   neutral_pulse_us = 1500 µs (90°)
   *   max_angle_deg   = 180°
   */
  servo->min_pulse_us = SG90_MIN_PULSE_US;
  servo->max_pulse_us = SG90_MAX_PULSE_US;
  servo->neutral_pulse_us = SG90_NEUTRAL_PULSE_US;
  servo->max_angle_deg = SG90_MAX_ANGLE_DEG;

  /* 当前角度初始化为中位 (90°) */
  servo->current_angle_deg = SG90_MAX_ANGLE_DEG / 2.0f;

  /* 将舵机旋转到中位, 确保上电后的位置是确定的 */
  SG90_Center(servo);
}

/**
 * @brief   将角度转换为对应的 PWM 脉宽 (µs)
 *
 * 使用线性插值公式将角度映射到脉宽范围。
 *
 * 公式推导:
 *   给定角度在 [0°, max_angle_deg] 范围内,
 *   对应的脉宽在 [min_pulse_us, max_pulse_us] 范围内。
 *
 *   pulse_us = min_pulse_us + angle_deg × (max_pulse_us - min_pulse_us) / max_angle_deg
 *
 *   当 max_angle_deg = 180°, 比例因子 ≈ (2500-500)/180 ≈ 11.11 µs/°
 *
 * @param   servo      舵机句柄指针 (const)
 * @param   angle_deg  角度 (°), 内部会先钳制到 [0, max_angle_deg]
 * @return  脉宽值 (µs), 范围 [min_pulse_us, max_pulse_us]
 */
uint16_t SG90_AngleToPulseUs(const SG90_HandleTypeDef *servo, float angle_deg)
{
  float clamped_angle;   /* 钳制后的角度 */
  float span_deg;        /* 角度范围 (max_angle_deg - 0) */
  float span_us;         /* 脉宽范围 (max_pulse_us - min_pulse_us) */
  float pulse_us;        /* 计算得到的脉宽 (浮点) */

  if (servo == NULL)
  {
    return SG90_NEUTRAL_PULSE_US;
  }

  /* 先将角度限制在有效范围内 */
  clamped_angle = SG90_ClampAngle(servo, angle_deg);

  /* 计算角度跨度 (通常为 180°) */
  span_deg = servo->max_angle_deg;

  /* 计算脉宽跨度 (通常为 2000 µs = 2.5ms - 0.5ms) */
  span_us = (float)(servo->max_pulse_us - servo->min_pulse_us);

  /*
   * 防御性检查: 防止 max_angle_deg 未初始化或为 0 导致除零错误。
   * 如果角度跨度为 0, 直接返回中立脉宽。
   */
  if (span_deg <= 0.0f)
  {
    return servo->neutral_pulse_us;
  }

  /*
   * 线性插值:
   * pulse_us = 500 + (clamped_angle / 180) × (2500 - 500)
   *          = 500 + clamped_angle × 11.11...
   *
   * 加 0.5f 实现四舍五入到最近的整数。
   */
  pulse_us = (float)servo->min_pulse_us + ((clamped_angle * span_us) / span_deg);
  return (uint16_t)(pulse_us + 0.5f);
}

/**
 * @brief   直接设置 PWM 脉宽 (µs)
 *
 * 跳过角度计算, 直接写入 CCR 寄存器控制舵机。
 *
 * @param   servo     舵机句柄指针
 * @param   pulse_us  目标脉宽 (µs)
 *                    - 若 < min_pulse_us, 自动提升到 min_pulse_us
 *                    - 若 > max_pulse_us, 自动降低到 max_pulse_us
 * @return  无
 */
void SG90_SetPulseUs(SG90_HandleTypeDef *servo, uint16_t pulse_us)
{
  if ((servo == NULL) || (servo->htim == NULL))
  {
    return;
  }

  /*
   * 脉宽钳制: 防止设置超出舵机范围的脉宽值。
   * 超出范围的脉宽可能导致舵机堵转、发热甚至损坏。
   */
  if (pulse_us < servo->min_pulse_us)
  {
    pulse_us = servo->min_pulse_us;
  }
  else if (pulse_us > servo->max_pulse_us)
  {
    pulse_us = servo->max_pulse_us;
  }

  /*
   * 使用 HAL 库宏直接写入定时器的 CCR (捕获/比较寄存器)。
   *
   * __HAL_TIM_SET_COMPARE(htim, channel, compare_value)
   * 这个宏实现:
   *   将 compare_value 写入定时器指定通道的 CCR 寄存器。
   *   对于 PWM 模式, CCR 的值决定了每个 PWM 周期中的高电平时间:
   *     - 当前计数器值 CNT < CCR → 输出高电平
   *     - 当前计数器值 CNT ≥ CCR → 输出低电平
   *
   * 假设 ARR=19999, CCR=1500:
   *   - CNT 从 0 计数到 1499 → 输出高 (1500 ticks = 1.5 ms)
   *   - CNT 从 1500 到 19999 → 输出低 (18500 ticks = 18.5 ms)
   *   - 总周期 = 20000 ticks = 20 ms = 50 Hz ✓
   */
  __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse_us);
}

/**
 * @brief   设置舵机旋转到指定角度
 *
 * 将角度转换为脉宽, 然后写入 CCR 寄存器控制舵机。
 * 同时记录当前角度到句柄中。
 *
 * @param   servo      舵机句柄指针
 * @param   angle_deg  目标角度 (°)
 *                     内部会自动钳制到 [0, max_angle_deg]
 * @return  无
 *
 * @note    角度转换流程:
 *           angle_deg → SG90_ClampAngle() 钳制
 *                     → SG90_AngleToPulseUs() 线性插值
 *                     → SG90_SetPulseUs() 写入 CCR
 */
void SG90_SetAngle(SG90_HandleTypeDef *servo, float angle_deg)
{
  if (servo == NULL)
  {
    return;
  }

  /* 保存钳制后的角度到句柄中 */
  servo->current_angle_deg = SG90_ClampAngle(servo, angle_deg);

  /*
   * 将角度转换为脉宽并写入定时器。
   * 角度→脉宽 的转换由 SG90_AngleToPulseUs() 完成 (线性插值)。
   * 脉宽→CCR 的写入由 SG90_SetPulseUs() 完成 (硬件控制)。
   */
  SG90_SetPulseUs(servo, SG90_AngleToPulseUs(servo, servo->current_angle_deg));
}

/**
 * @brief   将舵机旋转到中位 (90°)
 *
 * 中位角度 = max_angle_deg / 2 = 90° (默认配置下)。
 * 常用于上电初始化或复位舵机位置。
 *
 * @param   servo  舵机句柄指针
 * @return  无
 */
void SG90_Center(SG90_HandleTypeDef *servo)
{
  if (servo == NULL)
  {
    return;
  }

  /*
   * 设置角度为最大角度的一半 (默认 90°)。
   * 对应的脉宽为中性脉宽 (默认 1500 µs)。
   */
  SG90_SetAngle(servo, servo->max_angle_deg / 2.0f);
}

/**
 * @brief   获取当前舵机角度
 * @param   servo  舵机句柄指针 (const)
 * @return  当前角度 (°), 如果指针为空返回 0.0f
 */
float SG90_GetAngle(const SG90_HandleTypeDef *servo)
{
  if (servo == NULL)
  {
    return 0.0f;
  }

  /* 返回上次 SetAngle 记录的角度值 */
  return servo->current_angle_deg;
}
