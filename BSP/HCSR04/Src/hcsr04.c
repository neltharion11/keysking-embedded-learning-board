/*
 * @file    hcsr04.c
 * @brief   HC-SR04 / HC-SR04-P 超声波测距模块驱动程序
 *          通信接口：GPIO（TRIG 输出 + ECHO 输入）
 *          工作原理：
 *          1. 向 TRIG 引脚发送 >=10us 的高电平脉冲
 *          2. 模块自动发射 8 个 40kHz 超声波脉冲并等待回波
 *          3. ECHO 引脚输出高电平，高电平宽度 = 超声波往返飞行时间
 *          4. 距离(cm) = 脉冲宽度(us) × 声速(0.0343 cm/us) / 2
 * @note    1. 本驱动使用 Cortex-M3/M4 内核的 DWT（Data Watchpoint and Trace）
 *             模块实现微秒级计时，不需要占用额外的硬件定时器。
 *          2. 驱动采用非阻塞设计：HCSR04_Trigger() 只发送触发脉冲，
 *             HCSR04_HandleEchoEdge() 处理 ECHO 边沿事件，
 *             HCSR04_Process() 处理超时情况。
 *          3. ECHO 信号建议接外部中断（EXTI）来捕获上升沿和下降沿，
 *             也可在主循环中轮询 GPIO 电平。
 *          4. 两次测量之间建议间隔 >= 60ms（HCSR04_MEASUREMENT_PERIOD_MS），
 *             以避免上一次的余波影响下一次测量。
 */

#include "hcsr04.h"
#include "core_cm3.h"

/**
 * @brief  使能 DWT（Data Watchpoint and Trace）模块的周期计数器
 * @note   DWT_CYCCNT 是 Cortex-M3 内核的一个 32 位寄存器，
 *         在每个 CPU 时钟周期自动递增，溢出后从 0 重新开始（约 2^32 / 主频 秒溢出一次）。
 *         使能步骤：
 *         1. 设置 CoreDebug->DEMCR 的 TRCENA 位（第 24 位），使能 DWT 模块
 *         2. 设置 DWT->CTRL 的 CYCCNTENA 位（第 0 位），使能周期计数器
 */
static void HCSR04_EnableCycleCounter(void)
{
  /*
   * CoreDebug_DEMCR_TRCENA_Msk = (1 << 24)
   * DEMCR（Debug Exception and Monitor Control Register）：
   * TRCENA 位控制跟踪系统（包括 DWT）的使能。
   * 如果不设置此位，对 DWT 寄存器的访问将无效。
   */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  /*
   * DWT_CTRL_CYCCNTENA_Msk = (1 << 0)
   * CTRL（Control Register）的第 0 位为 CYCCNTENA：
   * 置 1 使能 CYCCNT 寄存器开始在每个 CPU 周期递增。
   */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * @brief  获取当前微秒时间戳
 * @return 从 DWT 使能到现在的微秒数
 * @note   DWT->CYCCNT 是 32 位寄存器，最大计数值 2^32 - 1，
 *         在 72MHz 主频下约 59.6 秒溢出一次。
 *         本函数只做差值运算，溢出不影响差值结果（无符号算术自动回绕）。
 */
uint32_t HCSR04_GetMicros(void)
{
  /*
   * DWT->CYCCNT：DWT 周期计数器寄存器，只读。
   * 每个 CPU 时钟周期自动加 1。
   * SystemCoreClock 是 STM32 的系统时钟频率（Hz），由 SystemInit() 自动设置。
   * SystemCoreClock / 1000000U 计算出每秒的百万周期数（即 1 微秒的周期数）。
   * CYCCNT / (SystemCoreClock / 1000000U) 将周期数转换为微秒数。
   * 例如：72MHz 时钟下，每微秒 72 个周期，返回值 = CYCCNT / 72。
   */
  return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

/**
 * @brief  微秒级延时函数（精确忙等待）
 * @param  delay_us 需要延时的微秒数
 * @note   通过轮询 HCSR04_GetMicros() 的差值实现，精度约为 ±1us。
 *         相比 HAL_Delay（仅有 ms 级精度），本函数适用于 HC-SR04 的 TRIG 脉冲宽度控制。
 *         注意：这是忙等待，会阻塞 CPU 执行。
 */
void HCSR04_DelayUs(uint32_t delay_us)
{
  /* 记录起始时刻的微秒数 */
  uint32_t start_us = HCSR04_GetMicros();

  /*
   * 循环等待，直到经过的微秒数 >= delay_us。
   * (HCSR04_GetMicros() - start_us) 的计算利用了无符号整数的回绕特性，
   * 即使 GetMicros() 溢出也能得到正确的时间差。
   */
  while ((HCSR04_GetMicros() - start_us) < delay_us)
  {
    /* 空循环等待，编译器通常会优化为单条 nop 或 cmp/jmp 指令序列 */
  }
}

/**
 * @brief  初始化 HC-SR04 传感器句柄
 * @param  sensor    传感器句柄指针
 * @param  trig_port TRIG 引脚 GPIO 端口
 * @param  trig_pin  TRIG 引脚号
 * @param  echo_port ECHO 引脚 GPIO 端口
 * @param  echo_pin  ECHO 引脚号
 * @note   初始化序列：
 *         1. 使能 DWT 周期计数器（用于微秒计时）
 *         2. 保存 TRIG/ECHO 引脚信息到句柄
 *         3. 清零所有测量状态和标志
 *         4. 将 TRIG 引脚初始输出设为低电平（确保不误触发）
 */
void HCSR04_Init(HCSR04_HandleTypeDef *sensor,
                 GPIO_TypeDef *trig_port,
                 uint16_t trig_pin,
                 GPIO_TypeDef *echo_port,
                 uint16_t echo_pin)
{
  /* 空指针保护 */
  if (sensor == NULL)
  {
    return;
  }

  /*
   * 使能 DWT 周期计数器，只需在系统初始化时调用一次。
   * 此函数被设计为 static，从 Init 调用确保计时系统在首次测量前就绪。
   * 注意：如果系统中其他模块已经使能了 DWT，重复使能没有副作用。
   */
  HCSR04_EnableCycleCounter();

  /* 保存 TRIG 引脚信息 —— TRIG 为输出引脚，用于发送触发脉冲 */
  sensor->trig_port = trig_port;
  sensor->trig_pin = trig_pin;

  /* 保存 ECHO 引脚信息 —— ECHO 为输入引脚，用于接收回响信号 */
  sensor->echo_port = echo_port;
  sensor->echo_pin = echo_pin;

  /* 初始化所有状态标志为 0 */
  sensor->waiting_for_echo = 0U;       /* 初始不在等待回响状态 */
  sensor->measurement_ready = 0U;      /* 初始无测量结果 */
  sensor->echo_rise_us = 0U;           /* 清空上升沿时间戳 */
  sensor->echo_pulse_us = 0U;          /* 清空脉冲宽度 */
  sensor->last_trigger_us = 0U;        /* 清空上次触发时间戳 */
  sensor->distance_cm = 0.0f;          /* 距离初始化为 0 */

  /*
   * 将 TRIG 引脚输出拉低，确保模块处于空闲状态。
   * HC-SR04 的 TRIG 引脚在空闲时必须为低电平，否则模块可能误触发。
   */
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_RESET);
}

/**
 * @brief  发送 TRIG 触发脉冲，启动一次超声波测距
 * @param  sensor 传感器句柄指针
 * @note   时序流程：
 *         1. 清除上次测量结果，标记正在等待回响
 *         2. 记录触发时刻的微秒时间戳
 *         3. TRIG 引脚输出高电平（15us）
 *         4. 延时 15us（通过 DWT 微秒延时）
 *         5. TRIG 引脚恢复低电平
 *         模块检测到 TRIG 上升沿后，自动发射 8 个 40kHz 超声波脉冲。
 */
void HCSR04_Trigger(HCSR04_HandleTypeDef *sensor)
{
  if (sensor == NULL)
  {
    return;
  }

  /*
   * 准备开始新的一次测量：
   * - 清除就绪标志，等待新结果
   * - 设置等待回响标志
   * - 清空上一次的脉冲宽度
   */
  sensor->measurement_ready = 0U;
  sensor->waiting_for_echo = 1U;
  sensor->echo_pulse_us = 0U;

  /*
   * 记录触发时的微秒时间戳，后续 Process 函数用此时间戳判断是否超时。
   * last_trigger_us 和 echo_rise_us 是分开的：
   * - last_trigger_us 用于超时判断（软件定时器作用）
   * - echo_rise_us 由 HandleEchoEdge 在上升沿时更新
   */
  sensor->last_trigger_us = HCSR04_GetMicros();

  /*
   * 向 TRIG 引脚发送 15us 的高电平脉冲：
   * HC-SR04 数据手册要求 TRIG 高电平 >=10us
   * 这里使用 15us 留有一定余量确保模块可靠触发
   */
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_SET);
  HCSR04_DelayUs(HCSR04_TRIGGER_PULSE_US);  /* 等待 15us */
  HAL_GPIO_WritePin(sensor->trig_port, sensor->trig_pin, GPIO_PIN_RESET);
}

/**
 * @brief  处理 ECHO 引脚的边沿事件
 * @param  sensor     传感器句柄指针
 * @param  echo_level 当前的 ECHO 引脚电平
 *                    GPIO_PIN_SET  = 上升沿（回响开始）
 *                    GPIO_PIN_RESET = 下降沿（回响结束）
 * @note   上升沿处理：记录当前微秒时间戳作为回响开始时间
 *         下降沿处理：
 *         1. 计算脉冲宽度 = 下降沿时间 - 上升沿时间
 *         2. 计算距离：distance_cm = pulse_us × 0.0343 / 2
 *            0.0343 = 343m/s 换算为 cm/us (34300/1000000)
 *            除 2 是因为超声波走了往返路径（去程+回程）
 *         3. 设置 measurement_ready = 1
 */
void HCSR04_HandleEchoEdge(HCSR04_HandleTypeDef *sensor, GPIO_PinState echo_level)
{
  uint32_t now_us;

  /*
   * 参数校验：
   * 如果正在等待回响（waiting_for_echo == 0），说明不在测量周期内，
   * 此时收到的 ECHO 边沿可能是噪声或上一次的残留，直接忽略。
   */
  if ((sensor == NULL) || (sensor->waiting_for_echo == 0U))
  {
    return;
  }

  /* 获取当前微秒时间戳（取一次，避免两次调用产生微小时间差） */
  now_us = HCSR04_GetMicros();

  if (echo_level == GPIO_PIN_SET)
  {
    /*
     * 上升沿：ECHO 引脚由低变高，表示模块开始接收回波。
     * 记录此时间戳，等待下降沿到来后计算脉冲宽度。
     * 注意：此处不校验是否已有 echo_rise_us，如果连续出现上升沿，
     * 以最新的为准（覆盖旧值）。
     */
    sensor->echo_rise_us = now_us;
  }
  else if (sensor->echo_rise_us != 0U)
  {
    /*
     * 下降沿且已记录过上升沿时间戳：这是正常测量完成的情况。
     * 计算高电平脉冲宽度（即超声波往返飞行时间）：
     * echo_pulse_us = 下降沿时间 - 上升沿时间
     */
    sensor->echo_pulse_us = now_us - sensor->echo_rise_us;

    /*
     * 将脉冲宽度换算为距离（厘米）：
     * 声速约 343m/s = 34300 cm/s = 0.0343 cm/us
     * 距离 = 时间 × 速度 / 2 （往返）
     * 系数 0.0343 ≈ 34300 / 1000000，使用 float 计算保证精度。
     * 除法使用 2.0f 而不是 2，以确保浮点运算。
     */
    sensor->distance_cm = ((float)sensor->echo_pulse_us * 0.0343f) / 2.0f;

    /* 一次测量完成，设置就绪标志 */
    sensor->measurement_ready = 1U;
    /* 清除等待标志，表示本次测量周期结束 */
    sensor->waiting_for_echo = 0U;
  }
  /*
   * 如果下降沿到达时 echo_rise_us == 0，说明在未记录上升沿的情况下
   * 直接收到了下降沿（异常情况），不做任何处理。
   */
}

/**
 * @brief  定期轮询处理函数：检查 ECHO 是否超时
 * @param  sensor 传感器句柄指针
 * @note   在触发后，如果长时间（>30ms）未收到 ECHO 下降沿，
 *         说明测量超时（可能的原因为测距超出范围、无障碍物、模块故障）。
 *         超时处理：清除等待标志、距离置零。
 *         建议在主循环（如 10ms 周期）或定时器中断中调用此函数。
 */
void HCSR04_Process(HCSR04_HandleTypeDef *sensor)
{
  uint32_t now_us;

  /*
   * 只有在等待回响状态才需要处理超时判断，
   * 否则直接返回以减少不必要的计算。
   */
  if ((sensor == NULL) || (sensor->waiting_for_echo == 0U))
  {
    return;
  }

  now_us = HCSR04_GetMicros();

  /*
   * 判断是否超时：自触发以来经过的时间 > ECHO_TIMEOUT_US（30ms）
   * 30ms 对应约 5m 的测距距离（30000us × 0.0343 / 2 ≈ 514.5cm），
   * 超出 HC-SR04 最大量程（450cm），因此用作超时门限是合理的。
   * 无符号整数减法自动处理回绕（即使 now_us 回绕到 0 也能正确计算差值）。
   */
  if ((now_us - sensor->last_trigger_us) > HCSR04_ECHO_TIMEOUT_US)
  {
    /* 超时：放弃本次测量，重置所有状态 */
    sensor->waiting_for_echo = 0U;      /* 停止等待 */
    sensor->measurement_ready = 0U;     /* 清除就绪标志 */
    sensor->echo_pulse_us = 0U;         /* 脉冲宽度置零 */
    sensor->distance_cm = 0.0f;         /* 距离置零，表示无效测量 */
  }
}

/**
 * @brief  检查测量结果是否就绪
 * @param  sensor 传感器句柄指针（const）
 * @return 1 测量完成且结果有效，0 未完成
 */
uint8_t HCSR04_IsMeasurementReady(const HCSR04_HandleTypeDef *sensor)
{
  if (sensor == NULL)
  {
    return 0U;
  }

  return sensor->measurement_ready;
}

/**
 * @brief  获取距离值（厘米）
 * @param  sensor 传感器句柄指针（const）
 * @return 距离（厘米），无效时返回 0.0f
 * @note   应在确认 HCSR04_IsMeasurementReady() 返回 1 后调用
 */
float HCSR04_GetDistanceCm(const HCSR04_HandleTypeDef *sensor)
{
  if (sensor == NULL)
  {
    return 0.0f;
  }

  return sensor->distance_cm;
}

/**
 * @brief  获取 ECHO 脉冲宽度（微秒）
 * @param  sensor 传感器句柄指针（const）
 * @return ECHO 高电平宽度（微秒），无效时返回 0
 * @note   可用于调试或自定义距离换算公式
 */
uint32_t HCSR04_GetPulseWidthUs(const HCSR04_HandleTypeDef *sensor)
{
  if (sensor == NULL)
  {
    return 0U;
  }

  return sensor->echo_pulse_us;
}
