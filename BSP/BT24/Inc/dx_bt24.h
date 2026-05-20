/*
 * @file    dx_bt24.h
 * @brief   DX-BT24 BLE 蓝牙模块的驱动头文件
 *          该模块通过 UART 接口与 STM32 通信，支持透传模式（透明数据传输）。
 *          可选控制引脚：KEY（低脉冲控制配对/断开）、RST（硬件复位）、
 *          LINK_STATUS（连接状态指示）、WORK_STATUS（工作状态指示）。
 * @note    1. KEY/RST/STATUS 引脚为可选，仅连接 UART 的板子也能正常工作。
 *          2. 驱动使用阻塞式 HAL_UART_Transmit/Receive，超时由调用者指定。
 *          3. 角色（主/从）驱动程序不自动切换，由用户通过 AT 指令配置。
 */

#ifndef DX_BT24_H
#define DX_BT24_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
 * @enum    DX_BT24_Role_t
 * @brief   BT24 模块的角色枚举 —— 从机等待主机连接，主机主动扫描连接
 */
typedef enum
{
  DX_BT24_ROLE_SLAVE  = 0,  /**< 从机（Slave）模式，等待其他 BLE 设备连接 */
  DX_BT24_ROLE_MASTER = 1   /**< 主机（Master）模式，主动扫描并连接从机 */
} DX_BT24_Role_t;

/**
 * @enum    DX_BT24_WorkState_t
 * @brief   BT24 模块的工作状态枚举 —— 通过推断 LINK_STATUS 和 WORK_STATUS 引脚得到
 */
typedef enum
{
  DX_BT24_WORK_UNKNOWN  = 0, /**< 状态未知，无法判断当前工作模式 */
  DX_BT24_WORK_NORMAL,       /**< 正常工作状态（已建立 BLE 连接） */
  DX_BT24_WORK_LOW_POWER,    /**< 低功耗模式（模块休眠或未连接） */
  DX_BT24_WORK_HIBERNATE     /**< 深度休眠模式（待机，功耗最低） */
} DX_BT24_WorkState_t;

/**
 * @struct  DX_BT24_HandleTypeDef
 * @brief   BT24 模块句柄结构体，包含 UART 句柄指针、角色、各控制引脚信息
 *          所有引脚均可在初始化后通过 SetXxxPin() 函数单独配置
 */
typedef struct
{
  UART_HandleTypeDef *huart;          /**< STM32 UART 句柄指针，用于与 BT24 模块通信 */
  DX_BT24_Role_t     role;            /**< 模块角色：从机（默认）或主机 */

  GPIO_TypeDef *key_port;             /**< KEY 引脚所在的 GPIO 端口（如 GPIOA），NULL 表示未使用 */
  uint16_t      key_pin;              /**< KEY 引脚号（如 GPIO_PIN_0），0 表示未使用 */

  GPIO_TypeDef *rst_port;             /**< RST（复位）引脚所在的 GPIO 端口，NULL 表示未使用 */
  uint16_t      rst_pin;              /**< RST 引脚号，0 表示未使用 */

  GPIO_TypeDef *link_status_port;     /**< LINK_STATUS 引脚所在 GPIO 端口，高电平表示 BLE 已连接 */
  uint16_t      link_status_pin;      /**< LINK_STATUS 引脚号 */

  GPIO_TypeDef *work_status_port;     /**< WORK_STATUS 引脚所在 GPIO 端口，低电平表示低功耗状态 */
  uint16_t      work_status_pin;      /**< WORK_STATUS 引脚号 */
} DX_BT24_HandleTypeDef;

/* ---------- 初始化与引脚配置 ---------- */

/**
 * @brief  初始化 BT24 模块句柄
 * @param  bt24  BT24 句柄指针
 * @param  huart 已初始化的 STM32 UART 句柄（连接到 BT24 模块的 UART 接口）
 * @param  role  模块角色（从机或主机）
 */
void DX_BT24_Init(DX_BT24_HandleTypeDef *bt24,
                  UART_HandleTypeDef *huart,
                  DX_BT24_Role_t role);

/**
 * @brief  设置 KEY 控制引脚（可选）
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 * @note   KEY 引脚低脉冲功能：
 *         - 从机待机时，>100ms 脉冲进入配对模式
 *         - 任意状态时，>200ms 脉冲执行断开/唤醒/清空绑定
 */
void DX_BT24_SetKeyPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin);

/**
 * @brief  设置硬件复位（RST）引脚（可选）
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 * @note   RST 引脚低电平有效，需保持低电平 >=200ms 再释放完成复位
 */
void DX_BT24_SetResetPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin);

/**
 * @brief  设置连接状态指示（LINK_STATUS）引脚（可选）
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 * @note   高电平表示模块已建立 BLE 连接，低电平表示断开
 */
void DX_BT24_SetLinkStatusPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin);

/**
 * @brief  设置工作状态指示（WORK_STATUS）引脚（可选）
 * @param  bt24 BT24 句柄指针
 * @param  port GPIO 端口
 * @param  pin  GPIO 引脚号
 */
void DX_BT24_SetWorkStatusPin(DX_BT24_HandleTypeDef *bt24, GPIO_TypeDef *port, uint16_t pin);

/* ---------- 数据收发 ---------- */

/**
 * @brief  通过 UART 向 BT24 模块发送原始数据（阻塞模式）
 * @param  bt24    BT24 句柄指针
 * @param  data    待发送的数据缓冲区
 * @param  size    数据长度（字节）
 * @param  timeout 等待超时时间（单位：ms，HAL_MAX_DELAY 表示无限等待）
 * @return HAL_OK 表示发送成功，否则返回 HAL_ERROR/HAL_TIMEOUT
 */
HAL_StatusTypeDef DX_BT24_Send(DX_BT24_HandleTypeDef *bt24,
                               const uint8_t *data,
                               uint16_t size,
                               uint32_t timeout);

/**
 * @brief  通过 UART 向 BT24 模块发送字符串（自动计算长度，阻塞模式）
 * @param  bt24    BT24 句柄指针
 * @param  text    以 '\\0' 结尾的字符串
 * @param  timeout 等待超时时间（ms）
 * @return HAL_OK 表示发送成功
 */
HAL_StatusTypeDef DX_BT24_SendString(DX_BT24_HandleTypeDef *bt24,
                                     const char *text,
                                     uint32_t timeout);

/**
 * @brief  从 BT24 模块接收指定字节数数据（阻塞模式）
 * @param  bt24    BT24 句柄指针
 * @param  data    存放接收数据的缓冲区
 * @param  size    期望接收的字节数
 * @param  timeout 等待超时时间（ms）
 * @return HAL_OK 表示接收成功
 */
HAL_StatusTypeDef DX_BT24_Receive(DX_BT24_HandleTypeDef *bt24,
                                  uint8_t *data,
                                  uint16_t size,
                                  uint32_t timeout);

/* ---------- 硬件控制 ---------- */

/**
 * @brief  硬件复位 BT24 模块（需已配置 RST 引脚）
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示复位成功，HAL_ERROR 表示未配置 RST 引脚
 */
HAL_StatusTypeDef DX_BT24_Reset(DX_BT24_HandleTypeDef *bt24);

/**
 * @brief  向 KEY 引脚发送指定宽度的低脉冲（需已配置 KEY 引脚）
 * @param  bt24     BT24 句柄指针
 * @param  pulse_ms 低电平持续时间（ms）
 * @return HAL_OK 表示脉冲发送成功
 */
HAL_StatusTypeDef DX_BT24_KeyPulse(DX_BT24_HandleTypeDef *bt24, uint32_t pulse_ms);

/**
 * @brief  KEY 长脉冲：断开当前连接（从机），或唤醒模块（休眠中）
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示操作成功
 * @note   实际发送约 220ms 低电平脉冲
 */
HAL_StatusTypeDef DX_BT24_DisconnectOrWake(DX_BT24_HandleTypeDef *bt24);

/**
 * @brief  KEY 中脉冲：使从机进入可配对模式
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示操作成功
 * @note   实际发送约 120ms 低电平脉冲
 */
HAL_StatusTypeDef DX_BT24_EnterPairMode(DX_BT24_HandleTypeDef *bt24);

/**
 * @brief  KEY 长脉冲：从机模式下清空绑定信息并断开连接
 * @param  bt24 BT24 句柄指针
 * @return HAL_OK 表示操作成功
 */
HAL_StatusTypeDef DX_BT24_ClearBondOrDisconnect(DX_BT24_HandleTypeDef *bt24);

/* ---------- 状态查询 ---------- */

/**
 * @brief  检查 BT24 模块是否已建立 BLE 连接
 * @param  bt24 BT24 句柄指针（const）
 * @return 1 表示已连接，0 表示未连接或引脚未配置
 * @note   读取 LINK_STATUS 引脚电平，高电平 = 已连接
 */
uint8_t DX_BT24_IsConnected(const DX_BT24_HandleTypeDef *bt24);

/**
 * @brief  读取 WORK_STATUS 引脚电平
 * @param  bt24 BT24 句柄指针（const）
 * @return GPIO_PIN_SET 或 GPIO_PIN_RESET，引脚未配置时返回 GPIO_PIN_RESET
 */
GPIO_PinState DX_BT24_ReadWorkStatusPin(const DX_BT24_HandleTypeDef *bt24);

/**
 * @brief  综合推断 BT24 模块的当前工作状态
 * @param  bt24 BT24 句柄指针（const）
 * @return 工作状态枚举值
 * @note   推理逻辑：
 *         - 如果 LINK_STATUS 为高 -> DX_BT24_WORK_NORMAL
 *         - 如果 WORK_STATUS 为低 -> DX_BT24_WORK_LOW_POWER
 *         - 否则 -> DX_BT24_WORK_UNKNOWN
 */
DX_BT24_WorkState_t DX_BT24_InferWorkState(const DX_BT24_HandleTypeDef *bt24);

#ifdef __cplusplus
}
#endif

#endif /* DX_BT24_H */
