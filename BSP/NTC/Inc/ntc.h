/*
 * @file    ntc.h
 * @brief   NTC 热敏电阻温度转换库头文件
 *          本库基于 10KΩ / B3950 规格的 NTC 热敏电阻（如 MF52 系列），
 *          使用官方提供的 -20°C 到 105°C 电阻-温度对照表，通过线性插值计算温度。
 * @note    1. NTC 热敏电阻连接到 STM32 的 ADC 输入引脚，
 *              通过电阻分压电路测量电压，换算为电阻值后再查表得到温度。
 *          2. 支持两种分压拓扑：
 *             - NTC_DIVIDER_FIXED_TO_VREF：固定电阻接 VREF，NTC 接 GND
 *             - NTC_DIVIDER_NTC_TO_VREF：NTC 接 VREF，固定电阻接 GND
 *          3. 温度范围为 -20°C ~ +105°C，超出范围返回边界值。
 *          4. 提供工具函数 NTC_CalculateSeriesResistor 用于自动校准分压电阻值。
 */

#ifndef NTC_H
#define NTC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * NTC 热敏电阻参数宏定义
 * R25：25°C 时的标称电阻值（10KΩ）
 * B 值：热敏指数（3950K），用于描述电阻-温度特性曲线的陡峭程度
 */
#define NTC_R25_OHMS                         10000.0f   /* 25°C 时的标称电阻值，单位 Ω */
#define NTC_BETA_VALUE                       3950.0f    /* NTC 热敏电阻的 B 值（3950K） */
#define NTC_TABLE_MIN_TEMP_C                 (-20)      /* 电阻表最低温度：-20°C */
#define NTC_TABLE_MAX_TEMP_C                 105        /* 电阻表最高温度：105°C */
#define NTC_DEFAULT_SERIES_RESISTOR_OHMS     10000.0f   /* 默认分压电阻值，单位 Ω（通常与 R25 相同） */
#define NTC_DEFAULT_ADC_FULL_SCALE           4095U      /* 默认 ADC 满量程值（12 位 ADC：2^12 - 1 = 4095） */

/**
 * @enum    NTC_DividerTopology_t
 * @brief   NTC 分压电路拓扑枚举
 *          描述 NTC 热敏电阻和固定分压电阻在电路中的连接方式
 */
typedef enum
{
  NTC_DIVIDER_FIXED_TO_VREF = 0U, /**< 固定电阻接 VREF（参考电压），NTC 接 GND（地）。
                                         ADC 测量的是 NTC 两端的电压。
                                         温度升高 -> NTC 电阻减小 -> 分压降低 -> ADC 值减小 */
  NTC_DIVIDER_NTC_TO_VREF   = 1U  /**< NTC 接 VREF，固定电阻接 GND。
                                         ADC 测量的是固定电阻两端的电压。
                                         温度升高 -> NTC 电阻减小 -> 分压升高 -> ADC 值增大 */
} NTC_DividerTopology_t;

/**
 * @struct  NTC_Config_t
 * @brief   NTC 传感器配置结构体
 *          描述分压电路参数，用于将 ADC 原始值换算为 NTC 电阻值
 */
typedef struct
{
  float    series_resistor_ohms; /**< 与 NTC 串联的固定电阻值（单位 Ω），通常为 10KΩ */
  uint32_t adc_full_scale;      /**< ADC 满量程值：8位=255，10位=1023，12位=4095 */
  NTC_DividerTopology_t topology; /**< 分压电路拓扑：固定电阻接 VREF 或 NTC 接 VREF */
} NTC_Config_t;

/**
 * @struct  NTC_HandleTypeDef
 * @brief   NTC 传感器句柄结构体
 *          包含配置信息和初始化状态
 */
typedef struct
{
  NTC_Config_t config;      /**< NTC 分压电路配置参数 */
  uint8_t      initialized; /**< 初始化标志：1 表示已初始化，0 表示未初始化，
                                  所有转换函数在未初始化时返回错误或 0 */
} NTC_HandleTypeDef;

/**
 * @struct  NTC_Data_t
 * @brief   NTC 传感器一次转换的结果数据结构
 */
typedef struct
{
  uint16_t adc_raw;            /**< ADC 原始采样值（0 ~ adc_full_scale） */
  float    resistance_ohms;    /**< 计算得到的 NTC 当前电阻值（单位 Ω） */
  float    temperature_c;      /**< 查表插值得到的温度值（单位 °C） */
} NTC_Data_t;

/**
 * @def     NTC_DEFAULT_CONFIG
 * @brief   NTC_Config_t 的默认初始化值宏
 *          使用 10KΩ 分压电阻、12 位 ADC、固定电阻接 VREF 拓扑
 * @note    使用方法：NTC_Config_t cfg = NTC_DEFAULT_CONFIG;
 */
#define NTC_DEFAULT_CONFIG { \
  NTC_DEFAULT_SERIES_RESISTOR_OHMS, \
  NTC_DEFAULT_ADC_FULL_SCALE, \
  NTC_DIVIDER_FIXED_TO_VREF \
}

/* ---------- 初始化 ---------- */

/**
 * @brief  初始化 NTC 传感器句柄
 * @param  sensor 传感器句柄指针（输出参数）
 * @param  config 分压电路配置参数
 *                可从 datasheet 获取或使用 NTC_DEFAULT_CONFIG 宏
 */
void NTC_Init(NTC_HandleTypeDef *sensor, const NTC_Config_t *config);

/* ---------- 数据转换 ---------- */

/**
 * @brief  将 ADC 原始采样值一次转换为完整的测量结果
 * @param  sensor 已初始化的传感器句柄指针
 * @param  adc_raw ADC 原始采样值（0 ~ adc_full_scale）
 * @param  data    输出参数，存放转换结果（ADC值、电阻值、温度值）
 * @return HAL_OK 转换成功，HAL_ERROR 参数无效或传感器未初始化
 */
HAL_StatusTypeDef NTC_ConvertRaw(const NTC_HandleTypeDef *sensor,
                                 uint16_t adc_raw,
                                 NTC_Data_t *data);

/**
 * @brief  将 ADC 原始采样值转换为 NTC 电阻值
 * @param  sensor  已初始化的传感器句柄指针
 * @param  adc_raw ADC 原始采样值
 * @return NTC 当前电阻值（单位 Ω），无效时返回 0.0f
 * @note   根据分压电路拓扑使用不同的换算公式
 */
float NTC_AdcToResistance(const NTC_HandleTypeDef *sensor, uint16_t adc_raw);

/**
 * @brief  计算分压电路中串联电阻的推荐值
 * @param  adc_raw        在参考温度下测量的 ADC 原始值
 * @param  reference_temp_c 参考温度（如环境温度 25°C）
 * @param  adc_full_scale   ADC 满量程值
 * @param  topology         分压电路拓扑
 * @return 串联电阻的建议值（单位 Ω），用于替代出厂标称值以获得更准确的结果
 * @note   使用方法：在已知环境温度下测量一次 ADC，传入此函数即可算出串联电阻实际值。
 *         校准后可将该值写入 NTC_Config_t.series_resistor_ohms。
 */
float NTC_CalculateSeriesResistor(uint16_t adc_raw,
                                  float reference_temp_c,
                                  uint32_t adc_full_scale,
                                  NTC_DividerTopology_t topology);

/**
 * @brief  将 NTC 电阻值查表转换为温度（摄氏度）
 * @param  resistance_ohms NTC 当前电阻值（单位 Ω）
 * @return 对应温度值（单位 °C）
 * @note   使用线性插值法（Linear Interpolation）在电阻表中查找温度。
 *         超出 -20°C ~ 105°C 范围时返回边界值。
 *         此函数不依赖传感器句柄，可作为独立工具函数使用。
 */
float NTC_ResistanceToTemperatureC(float resistance_ohms);

/**
 * @brief  根据温度查表获取对应的 NTC 电阻值
 * @param  temperature_c 温度值（单位 °C），范围 -20 ~ 105
 * @return 该温度对应的 NTC 电阻值（单位 Ω）
 * @note   仅在温度恰好为整数度时查找表，不做插值。
 *         可用于验证表数据或反向计算。
 */
float NTC_GetResistanceFromTable(int16_t temperature_c);

#ifdef __cplusplus
}
#endif

#endif
