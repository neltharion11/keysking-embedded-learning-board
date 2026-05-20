/*
 * @file    drv8833.c
 * @brief   DRV8833 直流有刷电机驱动（H 桥）— 实现文件
 *
 * @details
 * ============================ DRV8833 工作原理 ============================
 *
 * DRV8833 是一个双通道 H 桥电机驱动芯片, 每通道包含四个 MOSFET
 * (两个高侧、两个低侧), 组成全桥结构驱动直流电机。
 *
 * ============================ IN1/IN2 控制 ============================
 *
 * 每个通道由两个输入引脚 IN1 和 IN2 控制, 真值表如下:
 *
 *   IN1  IN2 |  功能   | H 桥状态
 *   ─────────────────────────────────────────
 *    0    0  | COAST  | 所有 MOSFET 关闭, 电机绕组开路, 自由滑行
 *    1    0  | FORWARD| 高侧左管 + 低侧右管导通, 电流正向
 *    0    1  | REVERSE| 高侧右管 + 低侧左管导通, 电流反向
 *    1    1  | BRAKE  | 两个低侧管导通, 电机绕组短路, 电磁制动
 *   PWM  0  | FWD调速| IN1 输入 PWM, IN2=0, 通过占空比调速
 *    0  PWM  | REV调速| IN1=0, IN2 输入 PWM, 通过占空比调速
 *
 * 本驱动采用 PWM 调速方式:
 *   - 正转: IN1 输出 PWM, IN2=0 (低电平)
 *   - 反转: IN1=0 (低电平), IN2 输出 PWM
 *   - 停止: IN1=0, IN2=0 (滑行)
 *   - 刹车: IN1=1, IN2=1 (100% 占空比)
 *
 * 速度与占空比的关系:
 *   speed_percent (-100~100) → duty = |speed|% × pwm_period / 100
 *   即 100% 速度 = CCR = pwm_period (全速)
 *
 * ============================ 定时器配置 ============================
 *
 * 假设定时器频率 = 72 MHz, PSC = 71, 则 1 tick = 1 µs。
 * 如果配置 PWM 频率为 20 kHz (周期 50 µs):
 *   ARR = 50 - 1 = 49
 *   PWM 周期 = 50 ticks = 50 µs
 *   占空比范围: CCR = 0~49, 对应 0%~100%
 *
 * 两个通道 (IN1, IN2) 使用同一定时器的不同比较通道,
 * 确保相位同步, 避免 H 桥出现直通等异常状态。
 *
 * ============================ 注意事项 ============================
 *
 * 1. 本驱动仅设置 TIM 的 CCR, 不会启用/禁用 PWM 输出。
 *    调用者需要在初始化前调用 HAL_TIM_PWM_Start() 启动所有通道。
 * 2. 电机启动电流较大, 建议使用独立电源供电。
 * 3. IN1/IN2 之间应插入死区时间 (Dead Time), 防止上下管直通。
 *    如果定时器支持死区插入 (如高级定时器 TIM1/TIM8), 建议开启。
 * 4. 频繁切换正反转时, 应先减速到 0 再切换, 避免大电流冲击。
 */

#include "drv8833.h"

/**
 * @brief   将速度百分比转换为 CCR 占空比
 *
 * 将 |-100~100| 的绝对值映射到 0 ~ pwm_period 范围的 CCR 值。
 * 结果直接用于 __HAL_TIM_SET_COMPARE()。
 *
 * 公式: duty = |speed_percent| × pwm_period / 100
 *
 * @param   motor          电机句柄指针 (const)
 * @param   speed_percent  速度百分比, 支持负值 (内部取绝对值)
 * @return  CCR 值 (0 ~ pwm_period)
 */
static uint32_t DRV8833_ClampDuty(const DRV8833_HandleTypeDef *motor, int16_t speed_percent)
{
  uint32_t magnitude;  /* 速度绝对值 */

  /*
   * 如果速度为负 (反转), 取其绝对值:
   * 正转 50% 和反转 50% 对应的占空比绝对值相同,
   * 区别是 IN1/IN2 哪个通道输出 PWM。
   */
  if (speed_percent < 0)
  {
    speed_percent = (int16_t)(-speed_percent);
  }

  /* 上限钳制: 速度最大 100% */
  if (speed_percent > 100)
  {
    speed_percent = 100;
  }

  /*
   * 将百分比转换为 CCR 值:
   *   magnitude 在 0~100 范围
   *   pwm_period 是定时器自动重装载值 (ARR)
   *   duty = magnitude × pwm_period / 100
   *
   * 例如:
   *   速度 50%, pwm_period=1999:
   *   duty = 50 × 1999 / 100 = 999
   *   → CCR=999, 占空比 = 999/2000 ≈ 49.95% ≈ 50%
   */
  magnitude = (uint32_t)speed_percent;
  return (motor->pwm_period * magnitude) / 100U;
}

/**
 * @brief   初始化 DRV8833 电机驱动
 *
 * 保存控制资源句柄和通道配置, 读取定时器的 PWM 周期,
 * 初始状态为 Coast (滑行), 电机停止。
 *
 * @param   motor         电机句柄指针
 * @param   htim          定时器句柄 (需已配置 PWM 模式)
 * @param   channel_in1   IN1 对应的定时器通道
 * @param   channel_in2   IN2 对应的定时器通道
 * @return  无
 *
 * @note    PWM 输出必须由调用者在初始化后单独启动:
 *          HAL_TIM_PWM_Start(htim, channel_in1);
 *          HAL_TIM_PWM_Start(htim, channel_in2);
 */
void DRV8833_Init(DRV8833_HandleTypeDef *motor,
                  TIM_HandleTypeDef *htim,
                  uint32_t channel_in1,
                  uint32_t channel_in2)
{
  /* 参数合法性检查 */
  if ((motor == NULL) || (htim == NULL))
  {
    return;
  }

  /* 保存定时器和通道配置 */
  motor->htim = htim;
  motor->channel_in1 = channel_in1;
  motor->channel_in2 = channel_in2;

  /*
   * 读取定时器的自动重装载值 (ARR) 作为 PWM 周期。
   * 实际 PWM 周期 = ARR + 1 个 tick。
   *
   * __HAL_TIM_GET_AUTORELOAD(htim) 是一个 HAL 宏,
   * 直接从定时器 ARR 寄存器读取当前值。
   * 该值用于 DRV8833_ClampDuty() 将百分比转换为 CCR。
   */
  motor->pwm_period = __HAL_TIM_GET_AUTORELOAD(htim);

  /* 初始速度 = 0 (停止) */
  motor->speed_percent = 0;

  /* 初始模式 = 滑行 (COAST) */
  motor->mode = DRV8833_MODE_COAST;

  /*
   * 调用 Stop() 将 IN1 和 IN2 都置为低电平,
   * 确保电机上电时处于安全的停止状态。
   */
  DRV8833_Stop(motor);
}

/**
 * @brief   设置电机速度
 *
 * 根据速度的符号决定电机的旋转方向, 并通过 PWM 占空比控制速度。
 *
 * @param   motor           电机句柄指针
 * @param   speed_percent  目标速度: -100~100
 *                         正值 = 正转, 负值 = 反转, 0 = 停止
 * @return  无
 *
 * @note    速度值自动钳制到 [-100, 100] 范围。
 *          切换方向前建议先调用 SetSpeed(0) 减速, 再设置目标方向。
 */
void DRV8833_SetSpeed(DRV8833_HandleTypeDef *motor, int16_t speed_percent)
{
  uint32_t duty;  /* 计算得到的 CCR 占空比值 */

  if ((motor == NULL) || (motor->htim == NULL))
  {
    return;
  }

  /* 钳制速度到 [-100, 100] 范围 */
  if (speed_percent > 100)
  {
    speed_percent = 100;
  }
  else if (speed_percent < -100)
  {
    speed_percent = -100;
  }

  /* 保存当前速度值 */
  motor->speed_percent = speed_percent;

  /* 将速度绝对值转换为 CCR 占空比值 */
  duty = DRV8833_ClampDuty(motor, speed_percent);

  /*
   * === 根据速度符号设置 IN1/IN2 的 PWM 输出 ===
   *
   * 速度 > 0 (正转):
   *   根据 DRV8833 真值表:
   *     IN1 = PWM (duty cycle = duty)
   *     IN2 = 0   (低电平)
   *   电机正向旋转, 速度由 duty/period 占空比决定。
   *
   * 速度 < 0 (反转):
   *   根据 DRV8833 真值表:
   *     IN1 = 0   (低电平)
   *     IN2 = PWM (duty cycle = duty)
   *   电机反向旋转。
   *
   * 速度 = 0 (停止):
   *   调用 Stop(), 两个输入均为低电平 (滑行)。
   */
  if (speed_percent > 0)
  {
    /*
     * 正转:
     * 将 duty 写入 IN1 通道的 CCR, IN2 写 0。
     * __HAL_TIM_SET_COMPARE 直接写入定时器的捕获/比较寄存器,
     * 改变 PWM 占空比。
     */
    motor->mode = DRV8833_MODE_FORWARD;
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in1, duty);
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in2, 0U);
  }
  else if (speed_percent < 0)
  {
    /*
     * 反转:
     * 将 duty 写入 IN2 通道的 CCR, IN1 写 0。
     * duty 经过 ClampDuty 已经取绝对值, 所以始终为正。
     */
    motor->mode = DRV8833_MODE_REVERSE;
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in1, 0U);
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in2, duty);
  }
  else
  {
    /* 速度为 0: 停止电机 (滑行模式) */
    DRV8833_Stop(motor);
  }
}

/**
 * @brief   停止电机 (滑行模式 / Coast)
 *
 * 将 IN1 和 IN2 都设为低电平 (CCR = 0)。
 * H 桥所有 MOSFET 关闭, 电机绕组开路,
 * 电机在惯性下滑行减速。
 *
 * 滑行 vs 刹车:
 *   - 滑行: 电机自然减速, 停止较慢但无冲击
 *   - 刹车: 电机快速停止, 但产生较大电流和反电动势
 *
 * @param   motor  电机句柄指针
 * @return  无
 */
void DRV8833_Stop(DRV8833_HandleTypeDef *motor)
{
  if ((motor == NULL) || (motor->htim == NULL))
  {
    return;
  }

  /* 重置状态 */
  motor->speed_percent = 0;
  motor->mode = DRV8833_MODE_COAST;

  /*
   * 将两个通道的 CCR 都设为 0。
   * 对于 PWM Mode 1, CCR=0 意味着整个 PWM 周期都输出低电平。
   * DRV8833 检测到 IN1=0, IN2=0 → 进入滑行 (Coast) 模式。
   */
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in1, 0U);
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in2, 0U);
}

/**
 * @brief   刹车 (制动模式 / Brake)
 *
 * 将 IN1 和 IN2 都设为高电平 (CCR = pwm_period)。
 *
 * DRV8833 内部行为:
 *   当 IN1=1, IN2=1 时, H 桥的两个低侧 MOSFET 同时导通,
 *   电机两端通过低侧 MOSFET 短路到 GND。
 *
 * 制动原理:
 *   电机旋转时会产生反电动势 (Back EMF),
 *   短路电机绕组会在绕组中产生反向电流,
 *   该电流产生与电机旋转方向相反的电磁力矩, 使电机快速停止。
 *
 * @param   motor  电机句柄指针
 * @return  无
 *
 * @note    刹车时电流较大, 长时间刹车可能导致 MOSFET 过热。
 *          建议在应用中限制刹车持续时间。
 */
void DRV8833_Brake(DRV8833_HandleTypeDef *motor)
{
  if ((motor == NULL) || (motor->htim == NULL))
  {
    return;
  }

  /* 重置速度并设置模式为刹车 */
  motor->speed_percent = 0;
  motor->mode = DRV8833_MODE_BRAKE;

  /*
   * 将两个通道的 CCR 都设为 pwm_period (即 ARR+1)。
   * 在 PWM Mode 1 下, 当 CCR = period 时:
   *   - 由于计数器 CNT 从 0 到 period, 且 CNT >= CCR 的条件在
   *     CNT = period 时才满足
   *   - 因此整个计数周期 (除了最后一个 tick) 都输出高电平
   *   - 实际上接近 100% 占空比 → 持续高电平
   *
   * DRV8833 检测到 IN1=1, IN2=1 → 进入刹车 (Brake) 模式。
   *
   * 注意: 这里写入 pwm_period 而非 pwm_period-1, 因为
   * CCR 的比较逻辑是 CNT < CCR 时输出有效电平。
   * 当 CCR = ARR+1 = period 时, 有效电平覆盖整个周期 (100%)。
   */
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in1, motor->pwm_period);
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channel_in2, motor->pwm_period);
}

/**
 * @brief   获取当前速度
 * @param   motor  电机句柄指针 (const)
 * @return  当前速度 (-100~100), 如果指针为空返回 0
 */
int16_t DRV8833_GetSpeed(const DRV8833_HandleTypeDef *motor)
{
  if (motor == NULL)
  {
    return 0;
  }

  return motor->speed_percent;
}

/**
 * @brief   获取当前运行模式
 * @param   motor  电机句柄指针 (const)
 * @return  当前模式枚举值, 如果指针为空返回 COAST
 */
DRV8833_Mode_t DRV8833_GetMode(const DRV8833_HandleTypeDef *motor)
{
  if (motor == NULL)
  {
    return DRV8833_MODE_COAST;
  }

  return motor->mode;
}

/**
 * @brief   获取运行模式的字符串名称
 *
 * 用于调试输出、串口监控或用户界面显示。
 *
 * @param   mode  模式枚举值
 * @return  模式名称字符串:
 *           "FWD" = 正转 (FORWARD)
 *           "REV" = 反转 (REVERSE)
 *           "BRK" = 刹车 (BRAKE)
 *           "CST" = 滑行 (COAST, 默认)
 */
const char *DRV8833_GetModeName(DRV8833_Mode_t mode)
{
  switch (mode)
  {
    case DRV8833_MODE_FORWARD:
      return "FWD";    /**< 正转 */
    case DRV8833_MODE_REVERSE:
      return "REV";    /**< 反转 */
    case DRV8833_MODE_BRAKE:
      return "BRK";    /**< 刹车 */
    default:
      return "CST";    /**< 滑行（默认） */
  }
}
