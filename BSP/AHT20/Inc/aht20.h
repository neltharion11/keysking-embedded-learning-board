/*
 * =============================================================================
 * 文件名  ： aht20.h
 * 功 能  ： AHT20 温湿度传感器 I2C 驱动接口定义（头文件）
 * 硬件接口： I2C（标准 I2C 协议）
 * 设备地址： 0x38（7 位地址）
 *           写操作： (0x38 << 1) = 0x70
 *           读操作： (0x38 << 1) | 0x01 = 0x71
 * 参考文档： ASAIR AHT20 产品规格书（V2.3）
 *
 * 使用示例：
 *   AHT20_HandleTypeDef sensor;
 *   AHT20_Data_t data;
 *
 *   AHT20_Init(&sensor, &hi2c1, AHT20_I2C_ADDR_7BIT);
 *   AHT20_ReadData(&sensor, &data);
 *   printf("Temp: %.2f C, Hum: %.2f %%\n", data.temperature_c, data.humidity_rh);
 * =============================================================================
 */

#ifndef AHT20_H
#define AHT20_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* =============================================================================
 * 宏定义常量
 * ============================================================================= */

/* AHT20 传感器 7 位 I2C 地址（默认值） */
#define AHT20_I2C_ADDR_7BIT          0x38U

/* 上电等待时间：传感器上电后需等待 40ms 才能进行通信 */
#define AHT20_POWER_ON_DELAY_MS      40U

/* 软复位等待时间：发送 0xBA 后需等待 20ms */
#define AHT20_SOFT_RESET_DELAY_MS    20U

/* 测量等待时间：触发 0xAC 后需等待 80ms 让传感器完成测量 */
#define AHT20_MEASURE_DELAY_MS       80U

/* 忙状态轮询间隔：每次检查忙标志之间的等待时间（5ms） */
#define AHT20_BUSY_POLL_DELAY_MS     5U

/* 忙状态等待超时：若 100ms 内传感器仍未就绪则判定超时 */
#define AHT20_BUSY_TIMEOUT_MS        100U

/* =============================================================================
 * 结构体类型定义
 * ============================================================================= */

/*
 * AHT20_HandleTypeDef —— AHT20 传感器句柄
 *
 * 成员说明：
 *   hi2c         —— HAL I2C 句柄指针，指向已初始化的 I2C 外设
 *   address_7bit —— 传感器的 7 位 I2C 地址（默认 0x38）
 *   initialized  —— 初始化标志（0=未初始化，1=已初始化）
 */
typedef struct
{
  I2C_HandleTypeDef *hi2c;       /* I2C 外设句柄（由 HAL 库提供） */
  uint8_t address_7bit;          /* 传感器 I2C 从机地址（7 位） */
  uint8_t initialized;           /* 初始化完成标志位 */
} AHT20_HandleTypeDef;

/*
 * AHT20_Data_t —— AHT20 温湿度数据存储结构体
 *
 * 成员说明：
 *   temperature_c  —— 温度值，单位 °C（摄氏度）
 *   humidity_rh    —— 相对湿度值，单位 %RH（百分比）
 *   status         —— 状态寄存器原始值（读取时的传感器状态）
 *   raw_data[6]    —— 6 字节原始数据，用于转换函数的输入
 *
 * 原始数据 raw_data[6] 布局：
 *   [0]: 状态寄存器
 *   [1]~[3]: 湿度原始值（20 位）+ 温度原始值高 4 位
 *   [4]~[5]: 温度原始值（16 位）
 *
 * 使用方式：
 *   调用 AHT20_ReadData() 后会自动填充所有字段
 */
typedef struct
{
  float temperature_c;            /* 温度值（°C） */
  float humidity_rh;              /* 相对湿度值（%RH） */
  uint8_t status;                 /* 最近一次读取的状态寄存器值 */
  uint8_t raw_data[6];            /* 6 字节原始传感器数据 */
} AHT20_Data_t;

/* =============================================================================
 * 函数声明
 * ============================================================================= */

/* 初始化传感器：上电等待 → 校准 → 准备工作 */
HAL_StatusTypeDef AHT20_Init(AHT20_HandleTypeDef *sensor,
                             I2C_HandleTypeDef *hi2c,
                             uint8_t address_7bit);

/* 软复位传感器：发送 0xBA 命令，复位内部状态 */
HAL_StatusTypeDef AHT20_SoftReset(AHT20_HandleTypeDef *sensor);

/* 读取状态寄存器：发送 0x71 命令，读取 1 字节状态 */
HAL_StatusTypeDef AHT20_ReadStatus(AHT20_HandleTypeDef *sensor, uint8_t *status);

/* 检查校准状态：读取状态寄存器 bit[3]，判断是否已校准 */
HAL_StatusTypeDef AHT20_IsCalibrated(AHT20_HandleTypeDef *sensor, bool *calibrated);

/* 触发测量：发送 0xAC + 0x33 + 0x00 命令启动温湿度测量 */
HAL_StatusTypeDef AHT20_TriggerMeasurement(AHT20_HandleTypeDef *sensor);

/* 读取原始数据：触发测量 → 等待就绪 → 读取 6 字节原始值 */
HAL_StatusTypeDef AHT20_ReadRawData(AHT20_HandleTypeDef *sensor, uint8_t raw_data[6]);

/* 读取转换后的数据：触发测量 → 读取 → 转换为物理值 */
HAL_StatusTypeDef AHT20_ReadData(AHT20_HandleTypeDef *sensor, AHT20_Data_t *data);

/* 原始湿度 → %RH：将 20 位湿度原始值转换为百分比相对湿度 */
float AHT20_ConvertHumidity(const uint8_t raw_data[6]);

/* 原始温度 → °C：将 20 位温度原始值转换为摄氏温度 */
float AHT20_ConvertTemperature(const uint8_t raw_data[6]);

#ifdef __cplusplus
}
#endif

#endif /* AHT20_H */
