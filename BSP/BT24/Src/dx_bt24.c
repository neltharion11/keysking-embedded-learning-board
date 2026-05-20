/*
 * @file    dx_bt24.c
 * @brief   DX-BT24 BLE 蓝牙模块驱动程序
 *          基于 DX-BT24 技术手册实现，通信接口为 UART（透明数据传输通道）。
 *          提供可选硬件控制功能：KEY 引脚低脉冲控制、RST 硬件复位、
 *          LINK_STATUS/WORK_STATUS 状态引脚读取。
 * @note    1. KEY 引脚功能（低脉冲宽度决定行为）：
 *             - >=100ms：从机待机时进入配对模式
 *             - >=200ms：断开连接 / 唤醒 / 清空绑定（取决于角色和状态）
 *          2. RST 引脚低电平有效，需保持 >=200ms 再释放。
 *          3. LINK_STATUS 引脚高电平表示已连接，低电平表示未连接。
 *          4. 本驱动将 KEY/RST/STATUS 引脚设计为可选（通过 SetXxxPin 配置），
 *             仅连接 UART 的板子也可正常使用收发功能。
 */

#include "dx_bt24.h"

#include <string.h>

/*
 * 硬件时序宏定义
 * 这些值来自 DX-BT24 数据手册，单位均为毫秒（ms）
 */
#define DX_BT24_RESET_PULSE_MS      220U   /* RST 复位脉冲宽度：低电平保持 >=200ms 才能触发复位 */
#define DX_BT24_KEY_PULSE_LONG_MS   220U   /* KEY 长脉冲宽度：用于断开连接、唤醒模块或清空绑定 */
#define DX_BT24_KEY_PULSE_PAIR_MS   120U   /* KEY 中脉冲宽度：用于从机进入可配对模式（>=100ms） */

/*
 * 内部工具函数声明
 * 检查指定的 GPIO 端口和引脚是否有效（已配置）
 */
static uint8_t DX_BT24_HasPin(GPIO_TypeDef *port, uint16_t pin);

/**
 * @brief  初始化 BT24 模块句柄
 * @param  bt24  BT24 句柄指针（输出参数，函数内部用 memset 清零）
 * @param  huart 已初始化的 STM32 UART 句柄指针
 * @param  role  模块角色（从机或主机）
 * @note   此函数仅初始化软件句柄，不操作硬件引脚。
 *         引脚需通过 SetKeyPin / SetResetPin / SetLinkStatusPin / SetWorkStatusPin 单独配置。
 */
void DX_BT24_Init(DX_BT24_HandleTypeDef *bt24,
                  UART_HandleTypeDef *huart,
                  DX_BT24_Role_t role)
{
  /* 空指针保护：如果句柄为 NULL 则直接返回 */
  if (bt24 == NULL)
  {
    return;
  }

  /* 将整个句柄结构体清零，确保所有字段（引脚、状态等）有确定的初始值 */
  memset(bt24, 0, sizeof(*bt24));
  bt24->huart = huart;  /* 保存 UART 句柄，后续所有收发操作依赖此句柄 */
  bt24->role = role;    /* 保存角色信息，驱动本身不根据角色改变行为，由用户通过 AT 指令配置模块 */
}

/**
 * @brief  设置 KEY 控制引脚
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口（如 GPIOA、GPIOB）
 * @param  pin  GPIO 引脚号（如 GPIO_PIN_0）
 * @note   KEY 引脚为低脉冲触发型，驱动不关心引脚的模式配置（需在 CubeMX 或外部完成）
 */
void DX_BT24_SetKeyPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin)
{
  if (bt24 == NULL)
  {
    return;
  }

  bt24->key_port = port;  /* 保存 KEY 引脚所在的 GPIO 端口 */
  bt24->key_pin = pin;    /* 保存 KEY 引脚号 */
}

/**
 * @brief  设置硬件复位（RST）引脚
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 */
void DX_BT24_SetResetPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin)
{
  if (bt24 == NULL)
  {
    return;
  }

  bt24->rst_port = port;
  bt24->rst_pin = pin;
}

/**
 * @brief  设置连接状态指示（LINK_STATUS）引脚
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 */
void DX_BT24_SetLinkStatusPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin)
{
  if (bt24 == NULL)
  {
    return;
  }

  bt24->link_status_port = port;
  bt24->link_status_pin = pin;
}

/**
 * @brief  设置工作状态指示（WORK_STATUS）引脚
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 */
void DX_BT24_SetWorkStatusPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin)
{
  if (bt24 == NULL)
  {
    return;
  }

  bt24->work_status_port = port;
  bt24->work_status_pin = pin;
}

/**
 * @brief  通过 UART 向 BT24 模块发送原始数据（阻塞模式）
 * @param  bt24    BT24 句柄指针
 * @param  data    待发送数据的缓冲区指针
 * @param  size    待发送的字节数
 * @param  timeout 超时时间（ms），HAL_MAX_DELAY 表示无限等待
 * @return HAL_OK 表示发送成功，否则返回 HAL_ERROR 或 HAL_TIMEOUT
 * @note   实际调用 HAL_UART_Transmit，这是 STM32 HAL 库的阻塞式 UART 发送函数。
 *         函数会在发送完成或超时时返回，期间 CPU 处于忙等待状态。
 */
HAL_StatusTypeDef DX_BT24_Send(DX_BT24_HandleTypeDef *bt24,
                               const uint8_t *data,
                               uint16_t size,
                               uint32_t timeout)
{
  /* 参数校验：句柄、UART 句柄、数据指针均不能为 NULL，数据长度不能为 0 */
  if ((bt24 == NULL) || (bt24->huart == NULL) || (data == NULL) || (size == 0U))
  {
    return HAL_ERROR;
  }

  /*
   * HAL_UART_Transmit 内部通过检查 USART->SR（状态寄存器）的 TXE（发送数据寄存器空）位
   * 和 TC（发送完成）位来判断是否可以发送，每个字节通过轮询方式发送。
   * data 指针需要强制转换为 uint8_t* 因为 HAL 库接口参数类型为 uint8_t*。
   */
  return HAL_UART_Transmit(bt24->huart, (uint8_t *)data, size, timeout);
}

/**
 * @brief  通过 UART 向 BT24 模块发送字符串（自动计算长度）
 * @param  bt24    BT24 句柄指针
 * @param  text    以 '\0' 结尾的字符串
 * @param  timeout 超时时间（ms）
 * @return HAL_OK 表示发送成功
 * @note   内部使用 strlen 自动计算字符串长度，然后调用 DX_BT24_Send。
 *         注意字符串中不能包含 '\0' 否则 strlen 返回的结果会比期望短。
 */
HAL_StatusTypeDef DX_BT24_SendString(DX_BT24_HandleTypeDef *bt24,
                                     const char *text,
                                     uint32_t timeout)
{
  /* 空指针保护 */
  if ((bt24 == NULL) || (text == NULL))
  {
    return HAL_ERROR;
  }

  /*
   * strlen(text) 返回字符串长度（不含结尾的 '\0'），
   * 强制转换为 uint16_t，若字符串超过 65535 字节会截断。
   */
  return DX_BT24_Send(bt24, (const uint8_t *)text, (uint16_t)strlen(text), timeout);
}

/**
 * @brief  从 BT24 模块接收指定字节数的数据（阻塞模式）
 * @param  bt24    BT24 句柄指针
 * @param  data    存放接收数据的缓冲区
 * @param  size    期望接收的字节数
 * @param  timeout 超时时间（ms）
 * @return HAL_OK 表示接收成功，否则返回 HAL_ERROR 或 HAL_TIMEOUT
 * @note   实际调用 HAL_UART_Receive，这是阻塞式接收函数。
 *         如果期望接收 N 个字节，但超时时间内只收到少于 N 个字节，函数返回 HAL_TIMEOUT。
 *         对于不定长数据，建议使用 UART 中断（HAL_UART_Receive_IT）或 DMA 方式的接收。
 */
HAL_StatusTypeDef DX_BT24_Receive(DX_BT24_HandleTypeDef *bt24,
                                  uint8_t *data,
                                  uint16_t size,
                                  uint32_t timeout)
{
  if ((bt24 == NULL) || (bt24->huart == NULL) || (data == NULL) || (size == 0U))
  {
    return HAL_ERROR;
  }

  /*
   * HAL_UART_Receive 内部轮询 USART->DR（数据寄存器）直到收到指定数量的字节，
   * 每次收到一个字节就存入 data 缓冲区，同时检查是否超时。
   */
  return HAL_UART_Receive(bt24->huart, data, size, timeout);
}

/**
 * @brief  硬件复位 BT24 模块
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示复位成功，HAL_ERROR 表示 RST 引脚未配置
 * @note   复位时序：
 *         1. RST 引脚输出低电平（拉低）
 *         2. 保持低电平 220ms（确保模块检测到复位信号）
 *         3. RST 引脚输出高电平（释放）
 *         4. 等待 20ms 让模块完成启动
 */
HAL_StatusTypeDef DX_BT24_Reset(DX_BT24_HandleTypeDef *bt24)
{
  /* 检查句柄和 RST 引脚是否已配置（未配置则无法执行硬件复位） */
  if ((bt24 == NULL) || (DX_BT24_HasPin(bt24->rst_port, bt24->rst_pin) == 0U))
  {
    return HAL_ERROR;
  }

  /*
   * HAL_GPIO_WritePin：STM32 HAL 库的 GPIO 输出控制函数。
   * 第一个参数是 GPIO 端口基地址，第二个是引脚掩码，第三个是电平。
   * GPIO_PIN_RESET = 输出低电平（0），GPIO_PIN_SET = 输出高电平（1）。
   */
  HAL_GPIO_WritePin(bt24->rst_port, bt24->rst_pin, GPIO_PIN_RESET);
  HAL_Delay(DX_BT24_RESET_PULSE_MS);  /* 保持低电平 220ms，确保复位信号被模块识别 */
  HAL_GPIO_WritePin(bt24->rst_port, bt24->rst_pin, GPIO_PIN_SET);
  HAL_Delay(20U);                      /* 释放后等待 20ms，等待模块内部初始化完成 */

  return HAL_OK;
}

/**
 * @brief  向 KEY 引脚发送指定宽度的低脉冲
 * @param  bt24     BT24 句柄指针
 * @param  pulse_ms 低电平持续时间的毫秒数
 * @return HAL_OK 表示操作成功，HAL_ERROR 表示 KEY 引脚未配置
 * @note   时序：KEY 拉低 -> 保持 pulse_ms 时间 -> KEY 释放（拉高）
 */
HAL_StatusTypeDef DX_BT24_KeyPulse(DX_BT24_HandleTypeDef *bt24, uint32_t pulse_ms)
{
  /* 检查句柄和 KEY 引脚是否已配置 */
  if ((bt24 == NULL) || (DX_BT24_HasPin(bt24->key_port, bt24->key_pin) == 0U))
  {
    return HAL_ERROR;
  }

  /*
   * KEY 引脚为低脉冲触发，电平变化：
   * 初始状态为高电平（模块内部上拉或外部上拉），
   * 拉低后模块检测到低电平开始计时，释放后根据脉冲宽度执行不同操作。
   */
  HAL_GPIO_WritePin(bt24->key_port, bt24->key_pin, GPIO_PIN_RESET);  /* KEY 拉低 */
  HAL_Delay(pulse_ms);                                                /* 保持低电平指定时长 */
  HAL_GPIO_WritePin(bt24->key_port, bt24->key_pin, GPIO_PIN_SET);    /* KEY 释放（拉高） */

  return HAL_OK;
}

/**
 * @brief  执行 KEY 长脉冲操作：断开连接或唤醒
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示操作成功
 * @note   发送 220ms 低脉冲，效果取决于模块当前状态：
 *         - 连接状态：断开 BLE 连接
 *         - 休眠状态：唤醒模块
 */
HAL_StatusTypeDef DX_BT24_DisconnectOrWake(DX_BT24_HandleTypeDef *bt24)
{
  return DX_BT24_KeyPulse(bt24, DX_BT24_KEY_PULSE_LONG_MS);
}

/**
 * @brief  执行 KEY 中脉冲操作：使从机进入配对模式
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示操作成功
 * @note   发送 120ms 低脉冲（>=100ms），使从机广播可被扫描配对
 */
HAL_StatusTypeDef DX_BT24_EnterPairMode(DX_BT24_HandleTypeDef *bt24)
{
  return DX_BT24_KeyPulse(bt24, DX_BT24_KEY_PULSE_PAIR_MS);
}

/**
 * @brief  执行 KEY 长脉冲操作：清空绑定信息或断开连接
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示操作成功
 * @note   从机模式下，220ms 低脉冲会清空已绑定的主机信息并断开连接
 */
HAL_StatusTypeDef DX_BT24_ClearBondOrDisconnect(DX_BT24_HandleTypeDef *bt24)
{
  return DX_BT24_KeyPulse(bt24, DX_BT24_KEY_PULSE_LONG_MS);
}

/**
 * @brief  检查 BT24 模块是否已建立 BLE 连接
 * @param  bt24 BT24 句柄指针（const）
 * @return 1 表示已连接，0 表示未连接或引脚未配置
 * @note   LINK_STATUS 引脚高电平表示 BLE 链路已建立，低电平表示断开
 */
uint8_t DX_BT24_IsConnected(const DX_BT24_HandleTypeDef *bt24)
{
  /* 检查句柄和 LINK_STATUS 引脚是否已配置 */
  if ((bt24 == NULL) || (DX_BT24_HasPin(bt24->link_status_port, bt24->link_status_pin) == 0U))
  {
    return 0U;
  }

  /*
   * HAL_GPIO_ReadPin：STM32 HAL 库的 GPIO 输入读取函数。
   * 内部通过读取 GPIO 端口输入数据寄存器（IDR）的对应位来获取引脚电平。
   * 返回 GPIO_PIN_SET（高电平，即 1）或 GPIO_PIN_RESET（低电平，即 0）。
   * 将比较结果转换为 uint8_t：相等返回 1，不等返回 0。
   */
  return (uint8_t)(HAL_GPIO_ReadPin(bt24->link_status_port, bt24->link_status_pin) == GPIO_PIN_SET);
}

/**
 * @brief  读取 WORK_STATUS 引脚电平
 * @param  bt24 BT24 句柄指针（const）
 * @return GPIO_PIN_SET 或 GPIO_PIN_RESET，引脚未配置时返回 GPIO_PIN_RESET
 */
GPIO_PinState DX_BT24_ReadWorkStatusPin(const DX_BT24_HandleTypeDef *bt24)
{
  if ((bt24 == NULL) || (DX_BT24_HasPin(bt24->work_status_port, bt24->work_status_pin) == 0U))
  {
    return GPIO_PIN_RESET;
  }

  return HAL_GPIO_ReadPin(bt24->work_status_port, bt24->work_status_pin);
}

/**
 * @brief  综合推断 BT24 模块的当前工作状态
 * @param  bt24 BT24 句柄指针（const）
 * @return 工作状态枚举值
 * @note   推断优先级：
 *         1. LINK_STATUS 高电平 -> 正常连接（DX_BT24_WORK_NORMAL）
 *         2. WORK_STATUS 低电平 -> 低功耗（DX_BT24_WORK_LOW_POWER）
 *         3. 无法判断 -> 未知（DX_BT24_WORK_UNKNOWN）
 *         两个状态引脚独立判断，互不影响。
 */
DX_BT24_WorkState_t DX_BT24_InferWorkState(const DX_BT24_HandleTypeDef *bt24)
{
  if (bt24 == NULL)
  {
    return DX_BT24_WORK_UNKNOWN;
  }

  /*
   * 优先检查连接状态：如果 LINK_STATUS 引脚已配置且检测到高电平，
   * 说明 BLE 连接已建立，模块处于正常工作状态。
   */
  if (DX_BT24_HasPin(bt24->link_status_port, bt24->link_status_pin) != 0U)
  {
    if (DX_BT24_IsConnected(bt24) != 0U)
    {
      return DX_BT24_WORK_NORMAL;
    }
  }

  /*
   * 若未连接，再检查工作状态引脚：
   * WORK_STATUS 为低电平表示模块处于低功耗模式。
   */
  if (DX_BT24_HasPin(bt24->work_status_port, bt24->work_status_pin) != 0U)
  {
    if (DX_BT24_ReadWorkStatusPin(bt24) == GPIO_PIN_RESET)
    {
      return DX_BT24_WORK_LOW_POWER;
    }
  }

  /*
   * 当没有配置任何状态引脚，或引脚电平无法明确判断时，返回未知状态。
   */
  return DX_BT24_WORK_UNKNOWN;
}

/**
 * @brief  内部工具函数：检查 GPIO 端口和引脚是否有效
 * @param  port GPIO 端口指针
 * @param  pin  GPIO 引脚号
 * @return 1 表示端口和引脚均已配置，0 表示未配置
 * @note   判断逻辑：port != NULL 且 pin != 0
 *         GPIO_PIN_0 的值为 0x0001，因此 pin != 0U 可排除未配置的情况。
 */
static uint8_t DX_BT24_HasPin(GPIO_TypeDef *port, uint16_t pin)
{
  return (uint8_t)((port != NULL) && (pin != 0U));
}
