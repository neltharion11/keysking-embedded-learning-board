/*
 * =============================================================================
 * 文件名  ： aht20.c
 * 功 能  ： AHT20 温湿度传感器 I2C 驱动实现
 * 硬件接口： I2C（标准 I2C 协议）
 * 设备地址： 0x38（7 位地址），I2C 总线读写时左移 1 位变为 0x70（写）/ 0x71（读）
 * 通信协议：
 *   - 主机写命令： 先发送设备地址（写方向），再发送命令字节 + 参数
 *   - 主机读数据： 先发送设备地址（写方向）+ 命令字节，再发送设备地址（读方向）
 *                 读取传感器返回的数据
 * 参考文档： ASAIR AHT20 产品规格书（V2.3）
 *
 * 注意： AHT20 上电后有大约 20~40ms 的不稳定期，在此期间不可发送命令，
 *        必须先等待 >40ms 后开始初始化流程。
 * =============================================================================
 */

#include "aht20.h"
#include <string.h>

/* =============================================================================
 * AHT20 寄存器 / 命令宏定义
 * ============================================================================= */

/* 初始化命令 0xBE，用于开启内部校准功能 */
#define AHT20_CMD_INIT               0xBEU

/*
 * 触发测量命令 0xAC
 * - 参数[0] = 0x33： 使能温度/湿度测量（bit[5:4]=11 表示温度+湿度）
 * - 参数[1] = 0x00： 保留/厂商自定义
 * 发完命令后需等待至少 75ms（典型值）让传感器完成测量
 */
#define AHT20_CMD_TRIGGER            0xACU

/* 软复位命令 0xBA，复位后需等待 20ms 再发其他命令 */
#define AHT20_CMD_SOFT_RESET         0xBAU

/*
 * 读状态寄存器命令 0x71
 * 状态寄存器（单字节）各 bit 含义：
 *   bit[7] —— 忙标志位（1=忙/正在测量，0=空闲）
 *   bit[6] —— 保留
 *   bit[5:4] —— 保留
 *   bit[3] —— 校准状态（1=已校准，0=未校准）—— 即 AHT20_STATUS_CAL_MASK
 *   bit[2:1] —— 保留
 *   bit[0] —— 校准使能位（也是校准状态标志，与 bit[3] 含义相同）
 */
#define AHT20_CMD_READ_STATUS        0x71U

/* 状态寄存器忙标志掩码：只取 bit[7] */
#define AHT20_STATUS_BUSY_MASK       0x80U

/* 状态寄存器校准标志掩码：只取 bit[3] */
#define AHT20_STATUS_CAL_MASK        0x08U

/* =============================================================================
 * 底层 I2C 读写函数（静态内部函数）
 * ============================================================================= */

/*
 * AHT20_Write —— 通过 I2C 向传感器写入数据
 *
 * 参数：
 *   sensor  —— AHT20 句柄指针
 *   data    —— 待发送的数据缓冲区
 *   length  —— 数据长度（字节数）
 *
 * I2C 写流程：
 *   1. START 信号
 *   2. 发送设备地址（7 位地址左移 1 位，bit[0] = 0 表示写操作）
 *   3. 等待 ACK
 *   4. 逐个字节发送 data[0..length-1]，每发一字节等待 ACK
 *   5. STOP 信号
 *
 * 返回： HAL_OK / HAL_ERROR / HAL_BUSY / HAL_TIMEOUT
 */
static HAL_StatusTypeDef AHT20_Write(AHT20_HandleTypeDef *sensor, const uint8_t *data, uint16_t length)
{
  return HAL_I2C_Master_Transmit(sensor->hi2c,
                                 (uint16_t)(sensor->address_7bit << 1),
                                 (uint8_t *)data,
                                 length,
                                 HAL_MAX_DELAY);
}

/*
 * AHT20_Read —— 通过 I2C 从传感器读取数据
 *
 * 参数：
 *   sensor  —— AHT20 句柄指针
 *   data    —— 接收缓冲区
 *   length  —— 期望读取的字节数
 *
 * I2C 读流程：
 *   1. START 信号
 *   2. 发送设备地址（7 位地址左移 1 位，bit[0] = 1 表示读操作）
 *   3. 等待 ACK
 *   4. 接收 length 个字节，每接收一字节发 ACK（最后字节发 NACK）
 *   5. STOP 信号
 *
 * 注意： 调用前通常需要先发一条读命令（如 0x71），才能读到状态寄存器值
 *
 * 返回： HAL_OK / HAL_ERROR / HAL_BUSY / HAL_TIMEOUT
 */
static HAL_StatusTypeDef AHT20_Read(AHT20_HandleTypeDef *sensor, uint8_t *data, uint16_t length)
{
  return HAL_I2C_Master_Receive(sensor->hi2c,
                                (uint16_t)((sensor->address_7bit << 1) | 0x01U),
                                data,
                                length,
                                HAL_MAX_DELAY);
}

/*
 * AHT20_EnsureReady —— 轮询等待传感器就绪（直到忙标志清除）
 *
 * 原理：
 *   发送 0x71 命令读取状态寄存器，检查 bit[7]（忙标志）。
 *   若 bit[7]=1 说明传感器正在执行测量或内部操作，需继续等待；
 *   若 bit[7]=0 说明传感器处于空闲状态，可以接收下一个命令。
 *
 * 超时机制： 若在 AHT20_BUSY_TIMEOUT_MS（100ms）内仍未就绪则返回 HAL_TIMEOUT
 *
 * 返回： HAL_OK（就绪）/ HAL_ERROR（通信失败）/ HAL_TIMEOUT（超时）
 */
static HAL_StatusTypeDef AHT20_EnsureReady(AHT20_HandleTypeDef *sensor)
{
  uint8_t status;
  uint32_t start_tick = HAL_GetTick();

  while ((HAL_GetTick() - start_tick) < AHT20_BUSY_TIMEOUT_MS)
  {
    if (AHT20_ReadStatus(sensor, &status) != HAL_OK)
    {
      return HAL_ERROR;
    }

    /* 检查忙标志位 bit[7]： 0 = 空闲，可继续操作 */
    if ((status & AHT20_STATUS_BUSY_MASK) == 0U)
    {
      return HAL_OK;
    }

    /* 每次轮询间隔 AHT20_BUSY_POLL_DELAY_MS（5ms），降低 I2C 总线负担 */
    HAL_Delay(AHT20_BUSY_POLL_DELAY_MS);
  }

  return HAL_TIMEOUT;
}

/* =============================================================================
 * 上层 API 函数
 * ============================================================================= */

/*
 * AHT20_SoftReset —— 软复位传感器
 *
 * 命令： 0xBA
 * 功能： 复位传感器的内部状态寄存器，但不改变校准状态
 * 时序： 发送 0xBA 后需等待至少 20ms（AHT20_SOFT_RESET_DELAY_MS）才能发后续命令
 *
 * 典型使用场景：
 *   1. 传感器工作异常时复位
 *   2. 初始化序列开始前调用（某些应用需要先复位再校准）
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef AHT20_SoftReset(AHT20_HandleTypeDef *sensor)
{
  uint8_t cmd = AHT20_CMD_SOFT_RESET;

  if ((sensor == NULL) || (sensor->hi2c == NULL))
  {
    return HAL_ERROR;
  }

  if (AHT20_Write(sensor, &cmd, 1U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 等待软复位完成 */
  HAL_Delay(AHT20_SOFT_RESET_DELAY_MS);
  return HAL_OK;
}

/*
 * AHT20_ReadStatus —— 读取传感器的状态寄存器
 *
 * 流程：
 *   1. 发送命令 0x71（写方向）
 *   2. 读取 1 字节的状态值（读方向）
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef AHT20_ReadStatus(AHT20_HandleTypeDef *sensor, uint8_t *status)
{
  uint8_t cmd = AHT20_CMD_READ_STATUS;

  if ((sensor == NULL) || (sensor->hi2c == NULL) || (status == NULL))
  {
    return HAL_ERROR;
  }

  /* 先发送读状态命令 */
  if (AHT20_Write(sensor, &cmd, 1U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 再读取传感器返回的状态字节 */
  return AHT20_Read(sensor, status, 1U);
}

/*
 * AHT20_IsCalibrated —— 检查传感器是否已完成校准
 *
 * 原理： 读取状态寄存器的 bit[3]（CAL_MASK = 0x08）
 *   - 1： 校准系数已从 ROM 加载到内部寄存器，可以进行测量
 *   - 0： 未校准，需要发送初始化命令 0xBE 启动校准
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef AHT20_IsCalibrated(AHT20_HandleTypeDef *sensor, bool *calibrated)
{
  uint8_t status;

  if (calibrated == NULL)
  {
    return HAL_ERROR;
  }

  if (AHT20_ReadStatus(sensor, &status) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* bit[3] = 1 表示已校准 */
  *calibrated = ((status & AHT20_STATUS_CAL_MASK) != 0U);
  return HAL_OK;
}

/*
 * AHT20_Init —— 初始化 AHT20 传感器
 *
 * 初始化序列（标准流程）：
 *   步骤1： 上电等待 —— delay >= 40ms（AHT20_POWER_ON_DELAY_MS）
 *           传感器上电后需要 20~40ms 稳定，期间 IC 通信不可靠
 *
 *   步骤2： 检查校准状态
 *           读取状态寄存器 bit[3]，判断是否已校准
 *
 *   步骤3a： 如果未校准 —— 发送初始化命令 0xBE + 参数 0x08 0x00
 *            0xBE 命令将使能内部校准功能，0x08 是校准参数（对应 bit[3]=1）
 *            发送后等待 10ms 让校准完成
 *            再次检查校准状态，确认校准成功
 *
 *   步骤3b： 如果已校准 —— 跳过初始化，直接进入工作状态
 *
 *   步骤4： 标记初始化完成，可以开始正常测量
 *
 * 返回： HAL_OK（成功）/ HAL_ERROR（参数无效或通信失败）
 */
HAL_StatusTypeDef AHT20_Init(AHT20_HandleTypeDef *sensor,
                             I2C_HandleTypeDef *hi2c,
                             uint8_t address_7bit)
{
  bool calibrated = false;
  /* 初始化命令数据包： [命令 0xBE] [参数1 0x08] [参数2 0x00] */
  uint8_t init_cmd[3] = { AHT20_CMD_INIT, 0x08U, 0x00U };

  if ((sensor == NULL) || (hi2c == NULL))
  {
    return HAL_ERROR;
  }

  sensor->hi2c = hi2c;
  sensor->address_7bit = address_7bit;
  sensor->initialized = 0U;

  /* 步骤1： 上电等待，等待传感器内部稳定 */
  HAL_Delay(AHT20_POWER_ON_DELAY_MS);

  /* 步骤2： 检查当前校准状态 */
  if (AHT20_IsCalibrated(sensor, &calibrated) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 步骤3： 若未校准则发送初始化命令 */
  if (!calibrated)
  {
    /* 发送初始化命令 0xBE + 参数 0x08 0x00，启动内部校准 */
    if (AHT20_Write(sensor, init_cmd, sizeof(init_cmd)) != HAL_OK)
    {
      return HAL_ERROR;
    }

    /* 等待校准完成 */
    HAL_Delay(10U);

    /* 再次检查校准状态，确认校准是否成功 */
    if (AHT20_IsCalibrated(sensor, &calibrated) != HAL_OK)
    {
      return HAL_ERROR;
    }

    /* 如果仍未校准，说明初始化失败 */
    if (!calibrated)
    {
      return HAL_ERROR;
    }
  }

  /* 步骤4： 初始化成功 */
  sensor->initialized = 1U;
  return HAL_OK;
}

/*
 * AHT20_TriggerMeasurement —— 触发一次温湿度测量
 *
 * 命令： 0xAC           —— 触发测量（强制转换，不管之前是否空闲）
 * 参数1： 0x33          —— 使能温度 + 湿度测量
 *                           bit[5]=1 使能温度，bit[4]=1 使能湿度
 * 参数2： 0x00          —— 保留/厂商自定义，固定为 0x00
 *
 * 发送后传感器进入忙状态（bit[7]=1），大约 75ms 后测量完成
 * 测量完成后需调用 AHT20_ReadRawData 或 AHT20_ReadData 获取结果
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef AHT20_TriggerMeasurement(AHT20_HandleTypeDef *sensor)
{
  uint8_t cmd[3] = { AHT20_CMD_TRIGGER, 0x33U, 0x00U };

  if ((sensor == NULL) || (sensor->hi2c == NULL))
  {
    return HAL_ERROR;
  }

  return AHT20_Write(sensor, cmd, sizeof(cmd));
}

/*
 * AHT20_ReadRawData —— 触发测量并读取 6 字节原始数据
 *
 * 原始数据格式（6 字节）：
 *   byte[0] —— 状态寄存器
 *   byte[2:1] —— 湿度原始值的高 16 位（20 位湿度值中的 bit[19:4]）
 *   byte[3] —— 湿度原始值的低 4 位（bit[3:0]）+ 温度原始值的高 4 位（bit[7:4]）
 *   byte[5:4] —— 温度原始值的低 16 位（20 位温度值中的 bit[19:4]）
 *
 * 完整的 20 位湿度 = (byte[1] << 12) | (byte[2] << 4) | (byte[3] >> 4)
 * 完整的 20 位温度 = ((byte[3] & 0x0F) << 16) | (byte[4] << 8) | byte[5]
 *
 * 流程：
 *   1. 触发测量（0xAC + 0x33 + 0x00）
 *   2. 等待 80ms（AHT20_MEASURE_DELAY_MS）让测量完成
 *   3. 轮询等待，直到忙标志清除（确保就绪）
 *   4. 读取 6 字节数据
 *
 * 返回： HAL_OK / HAL_ERROR / HAL_TIMEOUT
 */
HAL_StatusTypeDef AHT20_ReadRawData(AHT20_HandleTypeDef *sensor, uint8_t raw_data[6])
{
  if ((sensor == NULL) || (sensor->hi2c == NULL) || (raw_data == NULL))
  {
    return HAL_ERROR;
  }

  /* 步骤1： 触发测量 */
  if (AHT20_TriggerMeasurement(sensor) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 步骤2： 等待传感器完成测量（典型 75ms 左右） */
  HAL_Delay(AHT20_MEASURE_DELAY_MS);

  /* 步骤3： 等待忙标志清除 */
  if (AHT20_EnsureReady(sensor) != HAL_OK)
  {
    return HAL_TIMEOUT;
  }

  /* 步骤4： 读取 6 字节原始数据 */
  return AHT20_Read(sensor, raw_data, 6U);
}

/*
 * AHT20_ReadData —— 读取温湿度数据并转换为物理值
 *
 * 流程：
 *   1. 调用 AHT20_ReadRawData 获取 6 字节原始数据
 *   2. 解析状态寄存器（raw_data[0]）
 *   3. 调用转换函数得到湿度值（%RH）和温度值（°C）
 *
 * 返回： HAL_OK / HAL_ERROR / HAL_TIMEOUT
 */
HAL_StatusTypeDef AHT20_ReadData(AHT20_HandleTypeDef *sensor, AHT20_Data_t *data)
{
  if ((sensor == NULL) || (data == NULL))
  {
    return HAL_ERROR;
  }

  /* 触发测量并读取 6 字节原始数据 */
  if (AHT20_ReadRawData(sensor, data->raw_data) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 保存状态寄存器字节 */
  data->status = data->raw_data[0];
  /* 转换为湿度（%RH）和温度（°C） */
  data->humidity_rh = AHT20_ConvertHumidity(data->raw_data);
  data->temperature_c = AHT20_ConvertTemperature(data->raw_data);

  return HAL_OK;
}

/*
 * AHT20_ConvertHumidity —— 将原始湿度数据转换为百分比相对湿度
 *
 * 原始数据提取（20 位无符号整数）：
 *   Srh = (raw[1] << 12) | (raw[2] << 4) | (raw[3] >> 4)
 *
 * 转换公式（出自 AHT20 数据手册）：
 *   RH(%RH) = (Srh / 2^20) * 100%
 *
 * 其中 2^20 = 1048576
 * 所以： RH = (Srh * 100.0) / 1048576.0
 *
 * 输出范围： 0% ~ 100% RH
 *
 * 参数：
 *   raw_data —— 6 字节原始数据缓冲区
 *
 * 返回： 相对湿度值（浮点数，单位 %RH）
 */
float AHT20_ConvertHumidity(const uint8_t raw_data[6])
{
  uint32_t raw_humidity;

  /* 从 3 个字节中拼出完整的 20 位湿度原始值 */
  raw_humidity = ((uint32_t)(raw_data[1]) << 12)
               | ((uint32_t)(raw_data[2]) << 4)
               | ((uint32_t)(raw_data[3]) >> 4);

  /* 应用转换公式： RH = (Srh / 2^20) * 100% */
  return ((float)raw_humidity * 100.0f) / 1048576.0f;
}

/*
 * AHT20_ConvertTemperature —— 将原始温度数据转换为摄氏温度
 *
 * 原始数据提取（20 位无符号整数）：
 *   St = ((raw[3] & 0x0F) << 16) | (raw[4] << 8) | raw[5]
 *
 * 转换公式（出自 AHT20 数据手册）：
 *   T(°C) = (St / 2^20) * 200 - 50
 *
 * 其中 2^20 = 1048576
 * 所以： T = (St * 200.0) / 1048576.0 - 50.0
 *
 * 输出范围： -50°C ~ +80°C（典型）
 *
 * 参数：
 *   raw_data —— 6 字节原始数据缓冲区
 *
 * 返回： 温度值（浮点数，单位 °C）
 */
float AHT20_ConvertTemperature(const uint8_t raw_data[6])
{
  uint32_t raw_temperature;

  /* 从 3 个字节中拼出完整的 20 位温度原始值 */
  raw_temperature = (((uint32_t)(raw_data[3]) & 0x0FU) << 16)
                  | ((uint32_t)(raw_data[4]) << 8)
                  | ((uint32_t)(raw_data[5]));

  /* 应用转换公式： T = (St / 2^20) * 200 - 50 */
  return (((float)raw_temperature * 200.0f) / 1048576.0f) - 50.0f;
}
