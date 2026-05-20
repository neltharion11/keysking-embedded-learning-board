/*
 * @file    ntc.c
 * @brief   NTC 热敏电阻温度转换库
 *          基于 10KΩ / B3950 规格 NTC 热敏电阻（如 MF52 系列）的 datasheet 实现。
 *          电阻-温度对照表覆盖 -20°C 到 105°C，每度一个数据点（共 126 个点）。
 *          使用线性插值法在相邻温度点之间进行精确换算。
 * @note    1. 电阻表数据来自官方的 10K/B3950 NTC 特性表，表中电阻值单调递减
 *              （温度越高，NTC 电阻越小）。
 *          2. 支持两种分压拓扑的 ADC -> 电阻值换算：
 *             - NTC_DIVIDER_FIXED_TO_VREF：固定电阻接 VREF，NTC 接 GND
 *             - NTC_DIVIDER_NTC_TO_VREF：NTC 接 VREF，固定电阻接 GND
 *          3. 计算公式：
 *             - 拓扑 A（固定接 VREF）：Rntc = Rseries × ADC / (ADC_FS - ADC)
 *             - 拓扑 B（NTC 接 VREF）：Rntc = Rseries × (ADC_FS - ADC) / ADC
 *          4. 温度查表采用线性插值法，比 B 值公式更精确（实际 NTC 特性并非理想指数曲线）。
 */

#include "ntc.h"

/*
 * 电阻表条目数 = (105 - (-20)) + 1 = 126
 * 从 -20°C 开始到 105°C 结束，共 126 个温度点。
 */
#define NTC_TABLE_ENTRY_COUNT  ((NTC_TABLE_MAX_TEMP_C - NTC_TABLE_MIN_TEMP_C) + 1)

/*
 * NTC 电阻-温度对照表（10KΩ / B3950）
 * 数组下标 0 对应 -20°C，下标 125 对应 105°C。
 * 电阻值单位：Ω。数值随温度升高单调递减（负温度系数）。
 * 数据来源：MF52 系列 10K/B3950 NTC 热敏电阻 datasheet。
 *
 * 温度索引计算方法：index = temp_C - NTC_TABLE_MIN_TEMP_C = temp_C + 20
 */
static const float ntc_resistance_table[NTC_TABLE_ENTRY_COUNT] =
{
  /* -20°C ~ -9°C：低温区，电阻值很大（> 50KΩ） */
  97839.6f, 92302.0f, 87112.4f, 82247.1f, 77683.7f, 73401.8f, 69382.3f, 65607.7f,
  62061.6f, 58728.8f, 55595.3f,
  /* -8°C ~ 4°C */
  52648.0f, 49874.7f, 47264.3f, 44806.2f, 42490.6f,
  40308.6f, 38251.6f, 36311.7f, 34481.7f, 32754.7f, 31124.3f, 29584.7f, 28130.1f,
  /* 5°C ~ 19°C */
  26755.6f, 25456.2f, 24227.4f, 23065.0f, 21965.0f, 20923.9f, 19938.0f, 19004.1f,
  18119.3f, 17280.7f, 16485.7f, 15731.7f, 15016.4f, 14337.6f, 13693.3f,
  /* 20°C ~ 34°C：常温区，25°C 时约 10KΩ */
  13081.6f,
  12500.5f, 11948.5f, 11423.9f, 10925.2f, 10451.0f, 10000.0f,  9570.9f, 9162.6f,
  8773.8f, 8403.7f, 8051.2f, 7715.4f, 7395.3f, 7090.3f,
  /* 35°C ~ 49°C */
  6799.5f, 6522.1f,
  6257.6f, 6005.1f, 5764.2f, 5534.2f, 5314.6f, 5104.9f, 4904.5f, 4713.0f,
  4530.0f, 4355.1f, 4187.8f, 4027.8f, 3874.8f, 3728.3f,
  /* 50°C ~ 64°C */
  3588.2f, 3454.0f,
  3325.5f, 3202.5f, 3084.6f, 2971.7f, 2863.5f, 2759.7f, 2660.3f, 2564.9f,
  2473.4f, 2385.6f, 2301.4f, 2220.6f, 2143.1f, 2068.6f,
  /* 65°C ~ 79°C */
  1997.0f, 1928.3f,
  1862.3f, 1798.9f, 1738.0f, 1679.4f, 1623.1f, 1568.9f, 1516.8f, 1466.7f,
  1418.5f, 1372.2f, 1327.5f, 1284.5f, 1243.1f, 1203.3f,
  /* 80°C ~ 94°C：高温区，电阻值降至 1KΩ 以下 */
  1164.9f, 1127.9f,
  1092.3f, 1058.0f, 1024.9f,  993.0f,  962.3f,  932.6f,  904.0f,  876.4f,
   849.8f,  824.1f,  799.4f,  775.4f,  752.3f,  730.0f,
  /* 95°C ~ 105°C */
   708.5f,  687.7f,
   667.6f,  648.2f,  629.5f,  611.3f,  593.8f,  576.9f
};

/*
 * 内部工具函数声明
 * 给定温度值，查表返回该温度下的 NTC 电阻值（带线性插值）
 * 此函数是 NTC_TemperatureToResistance 的反向操作
 */
static float NTC_TemperatureToResistance(float temperature_c);

/**
 * @brief  内部工具函数：根据温度值查表得到对应的 NTC 电阻值（带线性插值）
 * @param  temperature_c 温度值（°C）
 * @return 该温度对应的 NTC 电阻值（Ω）
 * @note   由于电阻表只有整数温度的数据点，对于非整数温度使用线性插值。
 *         插值公式：R(t) = R(floor(t)) + (R(ceil(t)) - R(floor(t))) × fraction
 *         其中 fraction = t - floor(t)
 */
static float NTC_TemperatureToResistance(float temperature_c)
{
  int32_t low_index;
  float fraction;
  float low_resistance;
  float high_resistance;

  /*
   * 边界处理：如果温度低于表格最低值（-20°C），
   * 直接返回表格第一个值（-20°C 对应的电阻）。
   * 注意：NTC 在极低温下电阻很大，返回值可能接近 100KΩ。
   */
  if (temperature_c <= (float)NTC_TABLE_MIN_TEMP_C)
  {
    return ntc_resistance_table[0];
  }

  /*
   * 边界处理：如果温度高于表格最高值（105°C），
   * 直接返回表格最后一个值。
   * 注意：105°C 时电阻约 576.9Ω，温度再高电阻会更小。
   */
  if (temperature_c >= (float)NTC_TABLE_MAX_TEMP_C)
  {
    return ntc_resistance_table[NTC_TABLE_ENTRY_COUNT - 1U];
  }

  /*
   * 计算温度在表中的整数部分下标：
   * low_index = (int32_t)temperature_c - (-20) = (int32_t)temperature_c + 20
   * 例如：25.7°C -> low_index = 25 + 20 = 45，对应表中 25°C 的数据
   */
  low_index = (int32_t)temperature_c - NTC_TABLE_MIN_TEMP_C;

  /*
   * 计算温度的小数部分（0.0 ~ 0.999...）
   * fraction = temperature_c - (int32_t)temperature_c
   * 例如：25.7 - 25 = 0.7
   */
  fraction = temperature_c - (float)((int32_t)temperature_c);

  /*
   * 处理负温度的小数部分：
   * 例如 temperature_c = -5.3°C，C 语言中 (int32_t)(-5.3) = -5
   * fraction = -5.3 - (-5) = -0.3，需要调整为 0.7
   * 同时 low_index 需要减 1 以匹配正确的表下标
   */
  if (fraction < 0.0f)
  {
    fraction += 1.0f;   /* 将负数小数转换为正数 */
    low_index -= 1;      /* 下界下标回退一个 */
  }

  /*
   * 边界检查：如果插值下界超出表格范围，则返回边界值
   * low_index 可能为 -1（恰好是 NTC_TABLE_MIN_TEMP_C 且 fraction < 0 的情况）
   */
  if (low_index < 0)
  {
    low_index = 0;
  }

  /*
   * 边界检查：如果 low_index 超过倒数第二个元素，
   * 说明 fraction 部分已无意义，直接返回最后一个元素
   */
  if ((uint32_t)low_index >= (NTC_TABLE_ENTRY_COUNT - 1U))
  {
    return ntc_resistance_table[NTC_TABLE_ENTRY_COUNT - 1U];
  }

  /*
   * 获取下界和上界的电阻值，执行线性插值：
   * low_resistance = 表中下标为 low_index 的电阻值（温度较低的端点）
   * high_resistance = 表中下标为 low_index + 1 的电阻值（温度较高的端点）
   * 插值结果 = low_resistance + (high_resistance - low_resistance) × fraction
   * 注意：电阻值随温度升高而减小，所以 low_resistance > high_resistance，
   * 插值得到的系数是负的，这是正确的。
   */
  low_resistance = ntc_resistance_table[(uint32_t)low_index];
  high_resistance = ntc_resistance_table[(uint32_t)low_index + 1U];
  return low_resistance + ((high_resistance - low_resistance) * fraction);
}

/**
 * @brief  初始化 NTC 传感器句柄
 * @param  sensor 传感器句柄指针
 * @param  config 分压电路配置参数（串联电阻值、ADC 满量程、拓扑类型）
 * @note   将传入的配置复制到句柄中，设置初始化标志为 1。
 *         之后所有转换函数都依赖此配置参数。
 */
void NTC_Init(NTC_HandleTypeDef *sensor, const NTC_Config_t *config)
{
  if ((sensor == NULL) || (config == NULL))
  {
    return;
  }

  /*
   * 将配置结构体逐成员复制到句柄中。
   * 使用结构体赋值而不是指针保存，这样即使外部 config 变量被释放或修改，
   * 句柄内部的配置仍然有效。
   */
  sensor->config = *config;
  sensor->initialized = 1U;  /* 标记已初始化，转换函数依赖此标志 */
}

/**
 * @brief  将 ADC 原始值一次性转换为完整的测量结果
 * @param  sensor  已初始化的传感器句柄
 * @param  adc_raw ADC 原始采样值（由 STM32 HAL_ADC_GetValue() 或 DMA 获取）
 * @param  data    输出参数：包含 ADC 值、计算出的电阻值、查表得到的温度值
 * @return HAL_OK 表示转换成功
 *         HAL_ERROR 表示传感器未初始化、参数无效或电阻值计算异常（<=0）
 * @note   此函数是 NTC_AdcToResistance 和 NTC_ResistanceToTemperatureC 的组合调用。
 *         一次调用完成全部转换，适合大多数使用场景。
 */
HAL_StatusTypeDef NTC_ConvertRaw(const NTC_HandleTypeDef *sensor,
                                 uint16_t adc_raw,
                                 NTC_Data_t *data)
{
  float resistance_ohms;

  /*
   * 参数有效性检查：
   * - sensor 和 data 不能为 NULL
   * - sensor 必须已初始化（initialized == 1）
   */
  if ((sensor == NULL) || (data == NULL) || (sensor->initialized == 0U))
  {
    return HAL_ERROR;
  }

  /*
   * 第一步：将 ADC 原始值转换为 NTC 电阻值
   * 根据分压电路拓扑使用不同的公式
   */
  resistance_ohms = NTC_AdcToResistance(sensor, adc_raw);

  /*
   * 检查电阻值是否有效：NTC 电阻始终 > 0，
   * 如果计算得到 <= 0，说明 ADC 值有误或除零（如拓扑 A 且 ADC == ADC_FS）
   */
  if (resistance_ohms <= 0.0f)
  {
    return HAL_ERROR;
  }

  /*
   * 保存转换结果到 data 结构体：
   * - adc_raw：原始 ADC 值
   * - resistance_ohms：换算后的 NTC 电阻值
   * - temperature_c：查表插值得到的温度值
   */
  data->adc_raw = adc_raw;
  data->resistance_ohms = resistance_ohms;
  data->temperature_c = NTC_ResistanceToTemperatureC(resistance_ohms);
  return HAL_OK;
}

/**
 * @brief  将 ADC 原始采样值转换为 NTC 电阻值
 * @param  sensor  已初始化的传感器句柄
 * @param  adc_raw ADC 原始采样值（0 ~ adc_full_scale，通常由 ADC 外设的 12 位寄存器提供）
 * @return NTC 当前电阻值（单位 Ω）
 * @note   分压电路换算公式推导：
 *
 *         拓扑 A（NTC_DIVIDER_FIXED_TO_VREF）：
 *         Vout = VREF × (Rntc) / (Rseries + Rntc)   <- NTC 分得的电压
 *         ADC  = ADC_FS × Vout / VREF
 *              = ADC_FS × Rntc / (Rseries + Rntc)
 *         求得：Rntc = Rseries × ADC / (ADC_FS - ADC)
 *
 *         拓扑 B（NTC_DIVIDER_NTC_TO_VREF）：
 *         Vout = VREF × (Rseries) / (Rseries + Rntc)  <- 固定电阻分得的电压
 *         ADC  = ADC_FS × Vout / VREF
 *              = ADC_FS × Rseries / (Rseries + Rntc)
 *         求得：Rntc = Rseries × (ADC_FS - ADC) / ADC
 *
 *         其中 VREF = ADC 参考电压，ADC_FS = ADC 满量程值
 */
float NTC_AdcToResistance(const NTC_HandleTypeDef *sensor, uint16_t adc_raw)
{
  float adc;
  float full_scale;
  float denominator;

  /* 参数检查：传感器必须有效且已初始化，ADC 满量程不能为 0 */
  if ((sensor == NULL) || (sensor->initialized == 0U) || (sensor->config.adc_full_scale == 0U))
  {
    return 0.0f;
  }

  /* 将整数转换为浮点数，避免后续除法产生整数截断 */
  adc = (float)adc_raw;
  full_scale = (float)sensor->config.adc_full_scale;

  if (sensor->config.topology == NTC_DIVIDER_FIXED_TO_VREF)
  {
    /*
     * 拓扑 A：固定电阻接 VREF，NTC 接 GND
     * 公式：Rntc = Rseries × ADC / (ADC_FS - ADC)
     * 分母 = full_scale - adc，表示固定电阻上的"虚拟"ADC 值
     *
     * 特殊情况：当 adc == full_scale 时，分母 = 0，说明 NTC 短路或 ADC 饱和。
     * 这种情况下 denominator <= 0，返回 0 表示无效。
     */
    denominator = full_scale - adc;

    if (denominator <= 0.0f)
    {
      return 0.0f;  /* 无效的 ADC 值，返回 0 表示异常 */
    }

    return sensor->config.series_resistor_ohms * adc / denominator;
  }

  /*
   * 拓扑 B：NTC 接 VREF，固定电阻接 GND
   * 公式：Rntc = Rseries × (ADC_FS - ADC) / ADC
   *
   * 特殊情况：当 adc == 0 时，除零错误。
   * 如果 adc <= 0，说明 NTC 开路或 ADC 未连接，返回 0 表示无效。
   */
  if (adc <= 0.0f)
  {
    return 0.0f;
  }

  return sensor->config.series_resistor_ohms * (full_scale - adc) / adc;
}

/**
 * @brief  计算分压电路中串联电阻的推荐校准值
 * @param  adc_raw          在已知参考温度下测量的 ADC 原始值
 * @param  reference_temp_c 参考温度（°C），如用温度计测量的当前环境温度
 * @param  adc_full_scale   ADC 满量程值（如 12 位 ADC 为 4095）
 * @param  topology         分压电路拓扑
 * @return 串联电阻的建议实际值（单位 Ω）
 * @note   使用方法：
 *         1. 用万用表或精密温度计测量当前环境温度（如 25°C）
 *         2. 让 STM32 的 ADC 采样一次 NTC 分压电路，得到 adc_raw
 *         3. 调用此函数，传入 adc_raw、reference_temp_c、adc_full_scale、topology
 *         4. 将返回值用于 NTC_Config_t.series_resistor_ohms
 *
 *         这样做的原因是：实际电路中串联电阻可能有 ±1%~±5% 的误差，
 *         通过已知温度下的一次 ADC 测量可以反推出串联电阻的实际值，
 *         从而提高全量程的温度测量精度。
 *
 *         反向公式推导（以拓扑 A 为例）：
 *         已知 Rntc_ref（参考温度下的 NTC 标称电阻）和 ADC 值，
 *         从 Rntc = Rseries × ADC / (ADC_FS - ADC)
 *         可反推：Rseries = Rntc_ref × (ADC_FS - ADC) / ADC
 */
float NTC_CalculateSeriesResistor(uint16_t adc_raw,
                                  float reference_temp_c,
                                  uint32_t adc_full_scale,
                                  NTC_DividerTopology_t topology)
{
  float adc = (float)adc_raw;
  float full_scale = (float)adc_full_scale;

  /*
   * 查表得到参考温度下 NTC 的标称电阻值
   * 例如 reference_temp_c = 25°C 时，返回约 10000Ω
   */
  float ntc_resistance = NTC_TemperatureToResistance(reference_temp_c);

  /* 参数检查：ADC 满量程不能为 0，NTC 电阻必须大于 0 */
  if ((adc_full_scale == 0U) || (ntc_resistance <= 0.0f))
  {
    return 0.0f;
  }

  if (topology == NTC_DIVIDER_FIXED_TO_VREF)
  {
    /*
     * 拓扑 A（固定接 VREF）：反推串联电阻
     * 从 Rntc = Rseries × ADC / (ADC_FS - ADC)
     * 得 Rseries = Rntc × (ADC_FS - ADC) / ADC
     *
     * 注意：如果 ADC 值为 0，说明 NTC 开路，无法计算串联电阻
     */
    if (adc <= 0.0f)
    {
      return 0.0f;
    }

    return ntc_resistance * (full_scale - adc) / adc;
  }

  /*
   * 拓扑 B（NTC 接 VREF）：反推串联电阻
   * 从 Rntc = Rseries × (ADC_FS - ADC) / ADC
   * 得 Rseries = Rntc × ADC / (ADC_FS - ADC)
   *
   * 注意：如果 ADC 等于满量程，说明 NTC 短路，无法计算串联电阻
   */
  if (adc >= full_scale)
  {
    return 0.0f;
  }

  return ntc_resistance * adc / (full_scale - adc);
}

/**
 * @brief  将 NTC 电阻值查表转换为温度
 * @param  resistance_ohms NTC 当前电阻值（单位 Ω）
 * @return 对应的温度值（单位 °C）
 * @note   查表算法：
 *         1. 如果电阻 >= 表中第一个值（-20°C），返回 -20°C
 *         2. 如果电阻 <= 表中最后一个值（105°C），返回 105°C
 *         3. 否则遍历电阻表，找到电阻值所在区间 [high_res, low_res]
 *            其中 high_res 是温度较低的端点（电阻较大），
 *            low_res 是温度较高的端点（电阻较小）。
 *         4. 在该区间内进行线性插值：
 *            fraction = (high_res - R) / (high_res - low_res)
 *            temp = 区间起始温度 + fraction
 *
 *         注意：表中电阻值随温度升高递减，所以遍历时
 *         high_res 在前（下标小），low_res 在后（下标大）。
 */
float NTC_ResistanceToTemperatureC(float resistance_ohms)
{
  uint32_t index;

  /*
   * 边界检查：如果电阻值 >= -20°C 对应的电阻（约 97.8KΩ），
   * 说明温度 <= -20°C，返回最低温度。
   * NTC 在极低温下电阻很大，这是正常物理特性。
   */
  if (resistance_ohms >= ntc_resistance_table[0])
  {
    return (float)NTC_TABLE_MIN_TEMP_C;
  }

  /*
   * 边界检查：如果电阻值 <= 105°C 对应的电阻（约 576.9Ω），
   * 说明温度 >= 105°C，返回最高温度。
   * NTC 在高温下电阻很小，接近短路。
   */
  if (resistance_ohms <= ntc_resistance_table[NTC_TABLE_ENTRY_COUNT - 1U])
  {
    return (float)NTC_TABLE_MAX_TEMP_C;
  }

  /*
   * 遍历电阻表，找到电阻值所在的区间。
   * 表中数据：index=0 对应 -20°C（阻值最大），index=125 对应 105°C（阻值最小）。
   * 由于电阻值单调递减，对于给定的 resistance_ohms，要找到满足条件的区间：
   * 表中[index] >= R >= 表中[index+1]
   * 即 high_res（表格前面的值，温度低）>= R >= low_res（表格后面的值，温度高）
   */
  for (index = 0U; index < (NTC_TABLE_ENTRY_COUNT - 1U); ++index)
  {
    /*
     * 当前区间的两个端点：
     * high_res = ntc_resistance_table[index]      <- 温度较低的端点（电阻较大）
     * low_res  = ntc_resistance_table[index + 1]  <- 温度较高的端点（电阻较小）
     */
    float high_res = ntc_resistance_table[index];
    float low_res = ntc_resistance_table[index + 1U];

    /* 检查 resistance_ohms 是否在当前区间内 */
    if ((resistance_ohms <= high_res) && (resistance_ohms >= low_res))
    {
      /*
       * 在区间内，执行线性插值：
       * span = high_res - low_res（区间电阻跨度，恒为正值）
       * fraction = (high_res - resistance_ohms) / span
       *   -> 当 R = high_res 时 fraction = 0（对应区间起始温度）
       *   -> 当 R = low_res 时 fraction = 1（对应区间结束温度）
       *
       * 温度 = 区间起始温度 + fraction
       * 区间起始温度 = NTC_TABLE_MIN_TEMP_C + (int32_t)index
       * 例如：index=45 对应 25°C（因为 -20 + 45 = 25）
       */
      float span = high_res - low_res;
      float fraction = (span > 0.0f) ? ((high_res - resistance_ohms) / span) : 0.0f;
      return (float)(NTC_TABLE_MIN_TEMP_C + (int32_t)index) + fraction;
    }
  }

  /*
   * 到达此处说明电阻值未落在任何区间内（理论上不会发生，
   * 因为前面的边界检查已经覆盖了所有情况），
   * 返回最高温度作为 fallback。
   */
  return (float)NTC_TABLE_MAX_TEMP_C;
}

/**
 * @brief  根据温度查表获取对应的 NTC 标称电阻值
 * @param  temperature_c 温度值（°C），范围 -20 ~ 105
 * @return 该温度在表中对应的 NTC 电阻值（Ω）
 * @note   此函数直接查询表格，不做插值，仅返回整数温度点的精确值。
 *         可用于验证电阻表数据，或作为反向参考（从温度到电阻）。
 */
float NTC_GetResistanceFromTable(int16_t temperature_c)
{
  uint32_t index;

  /*
   * 边界处理：如果温度 <= -20°C，返回表中第一个值
   */
  if (temperature_c <= NTC_TABLE_MIN_TEMP_C)
  {
    return ntc_resistance_table[0];
  }

  /*
   * 边界处理：如果温度 >= 105°C，返回表中最后一个值
   */
  if (temperature_c >= NTC_TABLE_MAX_TEMP_C)
  {
    return ntc_resistance_table[NTC_TABLE_ENTRY_COUNT - 1U];
  }

  /*
   * 计算温度在表中的下标：
   * index = temperature_c - (-20) = temperature_c + 20
   * 例如 temperature_c = 25 -> index = 45，对应 ntc_resistance_table[45] = 10000.0f
   */
  index = (uint32_t)(temperature_c - NTC_TABLE_MIN_TEMP_C);
  return ntc_resistance_table[index];
}
