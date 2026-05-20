/*
 * @file    ws2812.c
 * @brief   WS2812 智能 LED 灯带驱动 — 实现文件
 *
 * @details
 * ============================ 工作原理 ============================
 *
 * WS2812 采用单线归零码（One-Wire NRZ）通信协议：
 *   - 只有一根数据线 DIN, 没有独立的时钟线
 *   - 每个 bit 通过高电平（H）和低电平（L）的持续时间来区分
 *   - 逻辑 0: T0H (高) + T0L (低)
 *   - 逻辑 1: T1H (高) + T1L (低)
 *   - 每 24 bit 组成一颗灯珠的颜色数据 (G8+R8+B8)
 *   - 帧结束: >50 µs 的低电平作为 RESET 信号
 *
 * ============================ 本驱动的实现方式 ============================
 *
 * 使用 STM32 定时器的 PWM 输出 + DMA 自动重装载 CCR 来实现精确时序：
 *
 * 1. 定时器 TIM3 工作在 PWM Mode 1:
 *    - 预分频器 = 0, 自动重装载值 (ARR) = 89
 *    - 时钟频率 72 MHz → 每个 tick ≈ 13.89 ns
 *    - PWM 周期 = (89+1) ticks = 90 ticks ≈ 1.25 µs
 *    - 每 1.25 µs 就是一个 WS2812 的 bit
 *
 * 2. 通过改变 CCR (捕获/比较寄存器) 的值来控制高电平宽度：
 *    - PWM Mode 1: 当 CNT < CCR 时输出高电平, CNT ≥ CCR 时输出低电平
 *    - CCR = 29 → 高 29 ticks ≈ 0.40 µs → 这是逻辑 0 的高电平 (T0H)
 *    - CCR = 61 → 高 61 ticks ≈ 0.85 µs → 这是逻辑 1 的高电平 (T1H)
 *
 *    编码对照表：
 *      逻辑 0: [高 29 ticks | 低 61 ticks] → 共 90 ticks = 1.25 µs
 *      逻辑 1: [高 61 ticks | 低 29 ticks] → 共 90 ticks = 1.25 µs
 *
 * 3. DMA 自动传输 CCR 序列:
 *    - 预先将 24 bit/灯珠 × N 灯珠的 CCR 值填入 pwm_buffer[]
 *    - 调用 HAL_TIM_PWM_Start_DMA() 启动 DMA 传输
 *    - DMA 每次传输一个 uint16_t 到 TIM3 的 CCR1 寄存器
 *    - TIM3 每个 PWM 周期结束时触发 DMA 请求, 自动加载下一个 CCR 值
 *    - 这样每个 PWM 周期都能输出不同的占空比, 硬件自动完成时序编码
 *
 * 4. RESET 信号:
 *    - 所有数据 bit 发送完毕后, 末尾填充 120 个 0 值
 *    - CCR = 0 → 整个周期输出低电平 → 持续 120 × 1.25 µs = 150 µs > 50 µs
 *    - WS2812 检测到 >50 µs 的低电平, 确认一帧数据结束
 *
 * ============================ 引脚与资源 ============================
 *   数据引脚: PB4 (复用推挽输出, TIM3_CH1)
 *   定时器:   TIM3, CH1
 *   DMA:      DMA1_Channel6 (复用 USART2_RX 的 DMA 通道)
 *            方向: 存储器 → 外设, 半字 (16-bit) 传输
 */

#include "ws2812.h"

#include "gpio.h"
#include "tim.h"
#include "usart.h"

#include <string.h>

/*
 * ======================== 时序参数 ========================
 */

/**
 * @brief 定时器自动重装载值 (ARR)
 *
 * ARR = 89 → 实际 PWM 周期 = ARR + 1 = 90 个 tick。
 * 72 MHz 下, 每 bit 时长 = 90 / 72 MHz ≈ 1.25 µs。
 */
#define WS2812_TIMER_PERIOD   89U

/**
 * @brief 逻辑 0 的高电平宽度 (CCR 值)
 *
 * T0H = 29 ticks ≈ 0.40 µs。
 * 当 CCR = 29 时, PWM 输出高 29 ticks、低 61 ticks。
 * WS2812 数据手册要求 T0H 在 0.35 µs ± 0.15 µs 范围内, 本值满足。
 * 低电平部分 T0L = 90 - 29 = 61 ticks ≈ 0.85 µs。
 */
#define WS2812_T0H_TICKS      29U

/**
 * @brief 逻辑 1 的高电平宽度 (CCR 值)
 *
 * T1H = 61 ticks ≈ 0.85 µs。
 * 当 CCR = 61 时, PWM 输出高 61 ticks、低 29 ticks。
 * WS2812 数据手册要求 T1H 在 0.70 µs ± 0.15 µs 范围内。
 * 低电平部分 T1L = 90 - 61 = 29 ticks ≈ 0.40 µs。
 */
#define WS2812_T1H_TICKS      61U

/**
 * @brief DMA 传输超时时间 (ms)
 *
 * 如果 DMA 传输在 20 ms 内未完成, 视为超时并强制停止。
 * 正常情况下一帧传输约需 (16×24 + 120) × 1.25 µs ≈ 630 µs, 远小于 20 ms。
 */
#define WS2812_TIMEOUT_MS     20U

/*
 * ======================== 全局变量 ========================
 */

/**
 * @brief 引用外部定义的 DMA 句柄
 *
 * 该句柄原本用于 USART2 的 RX DMA,
 * 本驱动将其重新配置为 TIM3_CH1 的 PWM DMA 传输。
 */
extern DMA_HandleTypeDef hdma_usart2_rx;

/**
 * @brief 当前正在执行 Show() 操作的灯带句柄
 *
 * 保存在全局变量中, 供 HAL_TIM_PWM_PulseFinishedCallback()
 * 回调函数使用, 从而在该回调中停止 DMA 和清除忙标志。
 */
static WS2812_HandleTypeDef *g_active_strip;

/*
 * ======================== 内部函数声明 ========================
 */

/** @brief 配置定时器的 PWM 参数 */
static HAL_StatusTypeDef WS2812_ConfigureTimer(WS2812_HandleTypeDef *strip);

/** @brief 配置 DMA 通道参数并链接到定时器 */
static HAL_StatusTypeDef WS2812_ConfigureDma(WS2812_HandleTypeDef *strip);

/** @brief 配置 PWM 输出引脚（GPIO 复用模式） */
static void WS2812_ConfigureOutputPin(WS2812_HandleTypeDef *strip);

/**
 * @brief 对单通道颜色值应用亮度缩放
 * @param value      原始颜色值 (0~255)
 * @param brightness 亮度系数 (0~255)
 * @return 缩放后的颜色值 (0~255)
 */
static uint8_t WS2812_Scale(uint8_t value, uint8_t brightness);

/*
 * ======================== 公开 API ========================
 */

/**
 * @brief   初始化 WS2812 灯带
 *
 * 初始化灯带句柄的各个字段, 清零像素缓冲区和 PWM 缓冲区,
 * 配置定时器、DMA 和输出引脚。
 *
 * @param   strip        灯带句柄指针
 * @param   htim         定时器句柄指针
 * @param   channel      定时器通道号 (如 TIM_CHANNEL_1)
 * @param   pixel_count  灯珠数量
 * @return  无
 */
void WS2812_Init(WS2812_HandleTypeDef *strip,
                 TIM_HandleTypeDef *htim,
                 uint32_t channel,
                 uint16_t pixel_count)
{
  /* 参数合法性检查：句柄和定时器不能为空 */
  if ((strip == NULL) || (htim == NULL))
  {
    return;
  }

  /* 保存用户传入的定时器配置 */
  strip->htim = htim;
  strip->channel = channel;

  /* 限制灯珠数量不超过硬件支持的最大值 */
  strip->pixel_count = (pixel_count > WS2812_MAX_PIXELS) ? WS2812_MAX_PIXELS : pixel_count;

  /* 初始亮度设为默认值 96 (~37.6%) */
  strip->brightness = WS2812_DEFAULT_BRIGHTNESS;

  /* 默认灯效模式为彩虹 */
  strip->mode = WS2812_MODE_RAINBOW;

  /* 初始状态：空闲（非忙） */
  strip->busy = 0U;

  /* 清零像素缓冲区：所有灯珠初始为熄灭状态 */
  memset(strip->pixels, 0, sizeof(strip->pixels));

  /* 清零 PWM 缓冲区：避免上电时出现不确定的 CCR 值 */
  memset(strip->pwm_buffer, 0, sizeof(strip->pwm_buffer));

  /* 依次配置定时器、DMA 和 GPIO */
  (void)WS2812_ConfigureTimer(strip);
  (void)WS2812_ConfigureDma(strip);
  WS2812_ConfigureOutputPin(strip);
}

/**
 * @brief   清除所有灯珠颜色（全部熄灭）
 * @param   strip  灯带句柄指针
 * @return  无
 */
void WS2812_Clear(WS2812_HandleTypeDef *strip)
{
  if (strip == NULL)
  {
    return;
  }

  /* 将像素缓冲区全部写零, 所有灯珠设为 (R=0, G=0, B=0) */
  memset(strip->pixels, 0, sizeof(strip->pixels));
}

/**
 * @brief   设置全局亮度
 * @param   strip       灯带句柄指针
 * @param   brightness  亮度值 (0~255)
 * @return  无
 */
void WS2812_SetBrightness(WS2812_HandleTypeDef *strip, uint8_t brightness)
{
  if (strip == NULL)
  {
    return;
  }

  /* 亮度值在下次调用 WS2812_Show() 时生效 */
  strip->brightness = brightness;
}

/**
 * @brief   设置灯效模式
 * @param   strip  灯带句柄指针
 * @param   mode   模式枚举值
 * @return  无
 */
void WS2812_SetMode(WS2812_HandleTypeDef *strip, WS2812_Mode_t mode)
{
  if (strip == NULL)
  {
    return;
  }

  /* 保存模式, 由上层应用逻辑根据模式驱动像素数据的变化 */
  strip->mode = mode;
}

/**
 * @brief   获取当前灯效模式
 * @param   strip  灯带句柄指针
 * @return  当前模式枚举值, 如果指针为空则返回 WS2812_MODE_RAINBOW
 */
WS2812_Mode_t WS2812_GetMode(const WS2812_HandleTypeDef *strip)
{
  if (strip == NULL)
  {
    return WS2812_MODE_RAINBOW;
  }

  return strip->mode;
}

/**
 * @brief   获取灯效模式的字符串名称
 * @param   mode  模式枚举值
 * @return  模式名称字符串 (用于调试输出或 UI 显示)
 */
const char *WS2812_GetModeName(WS2812_Mode_t mode)
{
  switch (mode)
  {
    case WS2812_MODE_BREATH:
      return "BREATH";     /**< 呼吸 */
    case WS2812_MODE_CHASE:
      return "CHASE";      /**< 追逐/跑马灯 */
    case WS2812_MODE_COMET:
      return "COMET";      /**< 彗星拖尾 */
    case WS2812_MODE_RAINBOW:
    default:
      return "RAINBOW";    /**< 彩虹（默认） */
  }
}

/**
 * @brief   设置单颗灯珠的 RGB 颜色值
 *
 * 颜色数据仅写入内部像素缓冲区, 不立即输出到灯带。
 * 需调用 WS2812_Show() 将缓冲区内容实际发送到灯带。
 *
 * @param   strip  灯带句柄指针
 * @param   index  灯珠索引 (0 ~ pixel_count-1)
 * @param   red    R 分量 (0~255)
 * @param   green  G 分量 (0~255)
 * @param   blue   B 分量 (0~255)
 * @return  无
 */
void WS2812_SetPixelRGB(WS2812_HandleTypeDef *strip,
                        uint16_t index,
                        uint8_t red,
                        uint8_t green,
                        uint8_t blue)
{
  /* 检查参数合法性：句柄不能为空, 索引必须在有效范围内 */
  if ((strip == NULL) || (index >= strip->pixel_count))
  {
    return;
  }

  /* 将 RGB 值存入内部像素缓冲区 */
  strip->pixels[index][0] = red;
  strip->pixels[index][1] = green;
  strip->pixels[index][2] = blue;
}

/**
 * @brief   将所有灯珠填充为同一颜色
 * @param   strip  灯带句柄指针
 * @param   red    R 分量 (0~255)
 * @param   green  G 分量 (0~255)
 * @param   blue   B 分量 (0~255)
 * @return  无
 *
 * @note    本函数内部逐个调用 WS2812_SetPixelRGB, 效率较低但保证边界检查。
 *          如需频繁全填充, 可考虑直接操作 pixels 缓冲区。
 */
void WS2812_Fill(WS2812_HandleTypeDef *strip, uint8_t red, uint8_t green, uint8_t blue)
{
  uint16_t index;

  if (strip == NULL)
  {
    return;
  }

  /* 遍历所有灯珠, 逐个设置为同一种颜色 */
  for (index = 0U; index < strip->pixel_count; ++index)
  {
    WS2812_SetPixelRGB(strip, index, red, green, blue);
  }
}

/**
 * @brief   将像素缓冲区数据刷新到灯带
 *
 * 这是核心函数, 完成以下步骤：
 *   1. 对每个像素的 R/G/B 值应用亮度缩放
 *   2. 逐 bit 编码为 PWM 占空比序列, 存入 pwm_buffer
 *      - 每个 bit: CCR = T0H_TICKS（逻辑 0）或 T1H_TICKS（逻辑 1）
 *      - 先传高位 (MSB first), 符合 WS2812 协议要求
 *   3. 末尾填充零值, 产生 RESET 信号
 *   4. 启动 DMA 传输, 由定时器自动逐周期输出 PWM 波形
 *   5. 阻塞等待传输完成或超时
 *
 * @param   strip  灯带句柄指针
 * @return  HAL_OK     成功
 * @return  HAL_ERROR  参数错误或 DMA 启动失败
 * @return  HAL_TIMEOUT  传输超时
 */
HAL_StatusTypeDef WS2812_Show(WS2812_HandleTypeDef *strip)
{
  uint16_t pixel_index;      /* 灯珠索引 */
  uint16_t buffer_index = 0U; /* pwm_buffer 写入位置 */
  uint32_t start_tick;       /* 超时计时起始 tick */

  if (strip == NULL)
  {
    return HAL_ERROR;
  }

  /*
   * ====== 第一步：编码像素数据为 PWM 占空比序列 ======
   *
   * 遍历每颗灯珠的 3 个颜色通道 (R/G/B),
   * 对每个通道的 8 bit 数据逐 bit 编码：
   *   - 该 bit 为 1 → 存入 T1H_TICKS (CCR = 61)
   *   - 该 bit 为 0 → 存入 T0H_TICKS (CCR = 29)
   * 高位先传 (MSB first), 即先检查 bit 7, 最后检查 bit 0。
   */
  for (pixel_index = 0U; pixel_index < strip->pixel_count; ++pixel_index)
  {
    uint8_t colors[3];        /* 亮度缩放后的 R/G/B 值 */
    uint8_t color_index;      /* 颜色通道索引: 0=R, 1=G, 2=B */

    /*
     * 对每个颜色值应用亮度缩放。
     * WS2812_Scale 将原始值 × brightness / 255,
     * 得到 (0~255) 范围内的缩放值。
     */
    colors[0] = WS2812_Scale(strip->pixels[pixel_index][0], strip->brightness);
    colors[1] = WS2812_Scale(strip->pixels[pixel_index][1], strip->brightness);
    colors[2] = WS2812_Scale(strip->pixels[pixel_index][2], strip->brightness);

    /* 遍历 R/G/B 三个颜色通道 */
    for (color_index = 0U; color_index < 3U; ++color_index)
    {
      uint8_t value = colors[color_index]; /* 当前通道的缩放后颜色值 */
      uint8_t bit_index;                   /* bit 位置: 0~7 */

      /*
       * 逐 bit 编码, 从高位 (bit 7) 到低位 (bit 0)。
       * WS2812 协议要求 MSB first（高位先传）。
       *
       * 位运算说明：
       *   value & 0x80  — 取出当前字节的最高位
       *   !!(value & 0x80) — 非零即为 1, 零为 0
       *   三目运算符: 该位为 1 → 写入 T1H_TICKS, 否则写入 T0H_TICKS
       *
       * 写入 pwm_buffer 的每个值都将作为 TIM 的 CCR (捕获/比较寄存器)。
       * DMA 会逐个将这些值送入 CCR, 改变每个 PWM 周期的占空比。
       */
      for (bit_index = 0U; bit_index < 8U; ++bit_index)
      {
        /*
         * 关键代码行 —— 硬件行为说明：
         * ==============================================
         * 这是将逻辑 bit 编码为 PWM 占空比的核心操作。
         *
         * 如果当前 bit 为 1:
         *   CCR = T1H_TICKS = 61 → PWM 输出高 61 tick + 低 29 tick
         *   → 对应 WS2812 的 T1H = 0.85 µs (逻辑 1 的高电平)
         *
         * 如果当前 bit 为 0:
         *   CCR = T0H_TICKS = 29 → PWM 输出高 29 tick + 低 61 tick
         *   → 对应 WS2812 的 T0H = 0.40 µs (逻辑 0 的高电平)
         *
         * 最终, pwm_buffer[] 中存储的是一串 CCR 值序列,
         * 每个值对应一个 WS2812 bit 周期的 PWM 占空比设置。
         */
        strip->pwm_buffer[buffer_index++] = ((value & 0x80U) != 0U) ? WS2812_T1H_TICKS : WS2812_T0H_TICKS;

        /*
         * 左移一位, 处理下一个 bit。
         * 例如: 0xA5 (10100101)
         *   bit7→bit6: 0xA5→0x4A (01001010)
         *   下次 &0x80 取出的是原始 bit6 → 实现了从 MSB 到 LSB 的遍历
         */
        value <<= 1U;
      }
    }
  }

  /*
   * ====== 第二步：填充 RESET 信号 ======
   *
   * 数据 bit 发送完毕后, 需要连续低电平 >50 µs 让 WS2812 复位。
   * 将剩余缓冲区全部写 0 (CCR=0), CCR=0 意味着整个 PWM 周期输出低电平。
   * WS2812_RESET_SLOTS = 120 个 slot → 120 × 1.25 µs = 150 µs > 50 µs ✓
   */
  while (buffer_index < WS2812_PWM_BUFFER_LENGTH)
  {
    strip->pwm_buffer[buffer_index++] = 0U;
  }

  /*
   * ====== 第三步：启动 DMA 传输 ======
   */

  /* 设置忙标志, 防止重复启动 */
  strip->busy = 1U;

  /* 记录当前灯带为活动实例, 供回调函数使用 */
  g_active_strip = strip;

  /*
   * 调用 HAL 库函数启动定时器 PWM 输出 + DMA 传输。
   *
   * 函数原型: HAL_TIM_PWM_Start_DMA(htim, Channel, pData, Length)
   *
   * 这个 HAL API 做了以下事情：
   *   1. 使能定时器的更新中断 / DMA 请求
   *   2. 启动定时器计数器
   *   3. 启动 DMA 传输: 从 pwm_buffer 向 TIM->CCR1 寄存器搬运数据
   *   4. 每次定时器更新事件 (即每个 PWM 周期结束) 触发一次 DMA 请求
   *   5. DMA 将下一个 uint16_t 从 pwm_buffer 写入 CCR1
   *   6. 这样每个 PWM 周期的占空比由 pwm_buffer 中对应的值决定
   *
   * 传输完成后, HAL 会调用回调函数 HAL_TIM_PWM_PulseFinishedCallback()。
   */
  if (HAL_TIM_PWM_Start_DMA(strip->htim,
                            strip->channel,
                            (uint32_t *)strip->pwm_buffer,
                            WS2812_PWM_BUFFER_LENGTH) != HAL_OK)
  {
    /* DMA 启动失败, 清除忙标志并返回错误 */
    strip->busy = 0U;
    return HAL_ERROR;
  }

  /*
   * ====== 第四步：等待传输完成（阻塞式） ======
   */

  /* 记录当前 tick 用于超时判断 */
  start_tick = HAL_GetTick();

  /*
   * 忙等待循环: 轮询 busy 标志。
   * busy 在 HAL_TIM_PWM_PulseFinishedCallback() 中被清零。
   */
  while (strip->busy != 0U)
  {
    /* 超时检查: 防止硬件故障导致无限等待 */
    if ((HAL_GetTick() - start_tick) > WS2812_TIMEOUT_MS)
    {
      /*
       * 超时处理:
       * HAL_TIM_PWM_Stop_DMA() 停止定时器 PWM 输出和 DMA 传输。
       * 这确保引脚不会持续输出不确定信号。
       */
      (void)HAL_TIM_PWM_Stop_DMA(strip->htim, strip->channel);
      strip->busy = 0U;
      return HAL_TIMEOUT;
    }
  }

  return HAL_OK;
}

/*
 * ======================== HAL 回调函数 ========================
 */

/**
 * @brief   HAL 定时器 PWM 脉冲传输完成回调
 *
 * 当 DMA 将 pwm_buffer 中所有数据都传输完毕后,
 * HAL 库自动调用此函数。
 *
 * @param   htim  触发回调的定时器句柄指针
 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  /*
   * 检查是否是我们正在使用的定时器。
   * g_active_strip 在 Show() 开始时设置, 在传输完成后清除。
   */
  if ((g_active_strip != NULL) && (htim == g_active_strip->htim))
  {
    /*
     * 停止定时器的 PWM 输出和 DMA 传输。
     * 注意: 此时所有数据 bit 和 RESET 信号已经全部发出。
     */
    (void)HAL_TIM_PWM_Stop_DMA(g_active_strip->htim, g_active_strip->channel);

    /*
     * 将 CCR 强制设为 0, 确保 PWM 输出引脚回到低电平。
     * 避免引脚悬空或输出不确定电平影响后续操作。
     *
     * __HAL_TIM_SET_COMPARE 是 HAL 库提供的宏,
     * 直接写入定时器的 CCR 寄存器。
     */
    __HAL_TIM_SET_COMPARE(g_active_strip->htim, g_active_strip->channel, 0U);

    /* 清除忙标志, 解除 Show() 的阻塞等待 */
    g_active_strip->busy = 0U;
  }
}

/*
 * ======================== 内部函数 ========================
 */

/**
 * @brief   配置定时器的 PWM 参数
 *
 * 将定时器配置为 PWM Mode 1 输出。
 * PWM Mode 1 的定义：
 *   - 向上计数时, CNT < CCR 时输出有效电平（此处为高电平）
 *   - CNT ≥ CCR 时输出无效电平（低电平）
 *
 * @param   strip  灯带句柄指针
 * @return  HAL_OK  配置成功
 * @return  HAL_ERROR  配置失败
 */
static HAL_StatusTypeDef WS2812_ConfigureTimer(WS2812_HandleTypeDef *strip)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  /*
   * 配置定时器基础参数：
   *   Prescaler = 0 → 定时器时钟 = 72 MHz (1 tick = 13.89 ns)
   *   CounterMode = UP → 向上计数 (0 → ARR 循环)
   *   Period = 89 → ARR = 89, 周期 = 90 ticks = 1.25 µs
   *   ClockDivision = DIV1 → 无额外分频
   *   AutoReloadPreload = DISABLE → ARR 立即生效, 不等待更新事件
   */
  strip->htim->Init.Prescaler = 0U;
  strip->htim->Init.CounterMode = TIM_COUNTERMODE_UP;
  strip->htim->Init.Period = WS2812_TIMER_PERIOD;
  strip->htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  strip->htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  /*
   * 调用 HAL 库的定时器 PWM 初始化函数。
   * 该函数会调用 HAL_TIM_Base_Init() 配置时基,
   * 然后配置 PWM 相关的寄存器。
   */
  if (HAL_TIM_PWM_Init(strip->htim) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /*
   * 配置输出比较 (OC) 通道参数：
   *   OCMode = PWM1 → PWM 模式 1
   *   Pulse = 0 → 初始 CCR = 0 (初始输出低电平)
   *   OCPolarity = HIGH → 有效电平为高电平
   *   OCFastMode = DISABLE → 不使用快速模式
   */
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0U;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  /*
   * HAL_TIM_PWM_ConfigChannel() 将 OC 配置写入指定的定时器通道。
   * 这个 HAL API 设置 TIM_CCMRx 寄存器的 OCxM/OCxPE 等位,
   * 以及 TIM_CCER 寄存器的 CCxE/CCxP 等位。
   */
  return HAL_TIM_PWM_ConfigChannel(strip->htim, &sConfigOC, strip->channel);
}

/**
 * @brief   配置 DMA 通道并链接到定时器
 *
 * 本驱动复用了 USART2_RX 的 DMA 通道 (DMA1_Channel6)。
 * 重新配置为：
 *   - 方向：存储器 → 外设 (从 pwm_buffer 读取, 写入 TIM->CCR)
 *   - 外设地址不自增 (始终写入同一个 CCR 寄存器)
 *   - 存储器地址自增 (依次遍历 pwm_buffer 数组)
 *   - 半字传输 (16-bit, 匹配 uint16_t 缓冲区和 16-bit CCR)
 *   - 普通模式 (NORMAL), 非循环模式 (传输一次即停止)
 *   - 高优先级
 *
 * @param   strip  灯带句柄指针
 * @return  HAL_OK  配置成功
 * @return  HAL_ERROR  配置失败
 */
static HAL_StatusTypeDef WS2812_ConfigureDma(WS2812_HandleTypeDef *strip)
{
  /* 避免 unused parameter 编译警告 */
  (void)strip;

  /*
   * 使能 DMA1 时钟。
   * 如果 DMA1 时钟未使能, 后续的所有 DMA 操作都会失效。
   * __HAL_RCC_DMA1_CLK_ENABLE() 这个宏操作 RCC->AHBENR 寄存器的 DMA1EN 位。
   */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /*
   * 先反初始化 DMA 句柄, 清除之前的配置。
   * HAL_DMA_DeInit() 会复位 DMA 通道寄存器到默认状态。
   */
  (void)HAL_DMA_DeInit(&hdma_usart2_rx);

  /* 指定使用 DMA1 的通道 6 */
  hdma_usart2_rx.Instance = DMA1_Channel6;

  /*
   * 配置 DMA 传输参数:
   *
   * Direction = MEMORY_TO_PERIPH
   *   DMA 从存储器 (pwm_buffer) 读取数据, 写入外设 (TIM3->CCR1)。
   *
   * PeriphInc = DISABLE
   *   外设地址 (TIM3->CCR1 寄存器) 固定不变, 不需要自增。
   *   每次 DMA 传输都写入同一个寄存器地址。
   *
   * MemInc = ENABLE
   *   存储器地址自动递增, 依次读取 pwm_buffer[0], [1], [2]...
   *
   * PeriphDataAlignment = HALFWORD
   *   外设数据宽度为 16 位 (TIM 的 CCR 寄存器是 16-bit)。
   *
   * MemDataAlignment = HALFWORD
   *   存储器数据宽度为 16 位 (pwm_buffer 是 uint16_t 数组)。
   *
   * Mode = NORMAL
   *   普通模式: 传输完指定长度后自动停止。
   *   不使用 CIRCULAR (循环) 模式, 因为一帧数据只需要发送一次。
   *
   * Priority = HIGH
   *   DMA 通道优先级为高, 确保时序稳定性。
   */
  hdma_usart2_rx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma_usart2_rx.Init.Mode = DMA_NORMAL;
  hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH;

  /*
   * 调用 HAL_DMA_Init() 将上述配置写入 DMA 的寄存器。
   * 这包括: DMA_CCRx 的 DIR/MINC/PSIZE/MSIZE/CIRC/PL 等位,
   *         DMA_CPARx (外设地址寄存器),
   *         DMA_CMARx (存储器地址寄存器),
   *         DMA_CNDTRx (传输数量寄存器)。
   */
  if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /*
   * __HAL_LINKDMA 宏: 将 DMA 句柄链接到定时器句柄的 DMA 句柄指针数组。
   *
   * htim->hdma[TIM_DMA_ID_CC1] 用于 CC1 的 DMA 请求。
   * 链接后, 当调用 HAL_TIM_PWM_Start_DMA() 时,
   * HAL 库会通过 htim->hdma[TIM_DMA_ID_CC1] 找到对应的 DMA 句柄并启动传输。
   *
   * 这里的 TIM_DMA_ID_CC1 表示定时器 CC1 (Capture/Compare 1) 的 DMA 请求 ID。
   */
  __HAL_LINKDMA(strip->htim, hdma[TIM_DMA_ID_CC1], hdma_usart2_rx);

  /*
   * 配置 DMA 中断优先级并使能。
   * NVIC (Nested Vectored Interrupt Controller) 是 STM32 的中断控制器。
   * 抢占优先级 = 0, 子优先级 = 0 (最高优先级)。
   * 传输完成中断用于通知 HAL 回调函数。
   */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);

  return HAL_OK;
}

/**
 * @brief   配置 PWM 输出引脚为 GPIO 复用推挽输出
 *
 * 根据定时器和通道的组合配置对应的 GPIO 引脚。
 * 目前仅支持 TIM3_CH1 → PB4 的组合。
 *
 * @param   strip  灯带句柄指针
 */
static void WS2812_ConfigureOutputPin(WS2812_HandleTypeDef *strip)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /*
   * 检查定时器实例和通道:
   * 只有 TIM3 的通道 1 在 PB4 上有复用输出功能。
   *
   * STM32F103 的引脚复用关系:
   *   TIM3_CH1 可映射到 PA6 (默认) 或 PB4 (部分重映射)
   */
  if ((strip->htim->Instance == TIM3) && (strip->channel == TIM_CHANNEL_1))
  {
    /*
     * 使能 GPIOB 端口的时钟。
     * 不使能时钟就去配置 GPIO, 寄存器写入无效。
     */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*
     * 使能 TIM3 的部分重映射 (Partial Remap)。
     * 默认情况下 TIM3_CH1 映射到 PA6,
     * 调用此宏后, TIM3_CH1 的功能被重映射到 PB4。
     *
     * 这个宏操作 AFIO->MAPR 寄存器的 TIM3_REMAP 位。
     */
    __HAL_AFIO_REMAP_TIM3_PARTIAL();

    /*
     * 配置 PB4 为复用开漏输出 (Alternate Function Open-Drain)。
     *
     * WS2812 的 DIN 引脚内部有上拉, 使用开漏输出可以适配不同电平。
     * 但实际也可使用推挽输出 (AF_PP), 取决于硬件设计。
     *
     * GPIO 各参数含义:
     *   Pin:   GPIO_PIN_4 → PB4
     *   Mode:  GPIO_MODE_AF_OD → 复用功能开漏输出
     *          定时器的 PWM 信号通过复用功能自动输出到此引脚
     *   Pull:  GPIO_NOPULL → 不使用内部上拉/下拉
     *   Speed: GPIO_SPEED_FREQ_HIGH → 高速模式 (~50 MHz)
     *          足够支持 800 kHz 的 PWM 切换
     */
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
}

/**
 * @brief   亮度缩放函数
 *
 * 对单个颜色值应用全局亮度系数。
 * 公式: result = value × brightness / 255
 *
 * 使用 uint16_t 中间运算避免溢出:
 *   value (8-bit) × brightness (8-bit) → 最大 65025 (fits uint16_t)
 *   除以 255 → 结果范围为 0~255
 *
 * @param   value       原始颜色值 (0~255)
 * @param   brightness  亮度系数 (0~255), 0=全灭, 255=原始值
 * @return  缩放后的颜色值 (0~255)
 */
static uint8_t WS2812_Scale(uint8_t value, uint8_t brightness)
{
  /*
   * 乘法前将两个 uint8_t 提升到 uint16_t 防止溢出：
   * 255 × 255 = 65025, 仍然在 uint16_t 范围内。
   * 除法后结果 ∈ [0, 255], 可安全转换为 uint8_t。
   */
  return (uint8_t)(((uint16_t)value * brightness) / 255U);
}
