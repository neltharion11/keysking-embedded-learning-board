# codex_stm — STM32F103C8T6 多功能开发板学习项目

> 一个基于 STM32F103C8T6 (Blue Pill) 的多功能嵌入式项目，集成了 9 种 BSP 外设驱动，支持蓝牙无线控制与串口调试，适合 STM32 入门学习和原型验证。
>
> 🎉 感谢 [**Keysking**](https://space.bilibili.com/6100925) 制作的优质开发板及配套文档，本项目的硬件平台正是基于 keysking 开发板搭建。
>
> 📚 开发板详细文档请访问：**[docs.keysking.com](https://docs.keysking.com)**

---

## 📋 目录

- [硬件概览](#-硬件概览)
- [技术栈](#-技术栈)
- [引脚分配](#-引脚分配)
- [外设模块详解](#-外设模块详解)
- [通信协议](#-通信协议)
- [功能与使用](#-功能与使用)
- [构建与烧录](#-构建与烧录)
- [移动端 App](#-移动端-app)
- [项目结构](#-项目结构)
- [学习路线建议](#-学习路线建议)

---

## 🧩 硬件概览

| 项目 | 规格 |
|------|------|
| **主控芯片** | STM32F103C8T6 (ARM Cortex-M3, 72MHz) |
| **封装** | LQFP48 |
| **Flash** | 64KB |
| **SRAM** | 20KB |
| **时钟源** | 8MHz 外部晶振 (HSE)，PLL 9 倍频 → 72MHz |
| **调试接口** | SWD (PA13 SWDIO, PA14 SWCLK) |
| **供电** | 3.3V (板载 LDO) |

### 外设总览

本项目为 STM32F103C8T6 连接了以下 9 个外设模块：

| 模块 | 型号 | 通信接口 | 功能 |
|------|------|---------|------|
| 蓝牙 | BT24 (DX-BT24) | UART3 | 无线数据收发、AT 命令配置 |
| 电机驱动 | DRV8833 | PWM (TIM2) | 驱动直流减速电机 |
| 编码器 | — | TIM1 Encoder | 电机转速检测 |
| 舵机 | SG90 | PWM (TIM4) | 0~180° 角度控制 |
| 超声波 | HC-SR04 | GPIO + EXTI 中断 | 2cm~400cm 非接触测距 |
| 温湿度 | AHT20 | I2C1 | 环境温湿度测量 |
| 热敏 | NTC 10KΩ + 10KΩ 上拉 | ADC1 (PA4) | 温度测量（-20°C~80°C） |
| 彩灯 | WS2812 (10颗) | PWM + DMA (TIM3) | 全彩 RGB LED 灯带 |
| 显示屏 | CH1116 OLED 128×64 | I2C1 | 数据显示、状态显示 |
| 继电器 | — | TIM3_CH2 (默认未操作) | 高压电器通断控制 |

### 板载人机交互

- **按键 × 2** (PB12, PB13)：功能切换
- **编码器按键 × 1** (PB15)：急停
- **编码器旋钮** (PA8, PA9, TIM1 Encoder)：电机调速
- **三色 LED × 1** (PB0 R / PA6 G / PA7 B)：流水灯指示

---

## 🛠 技术栈

### 芯片与固件

| 技术 | 说明 |
|------|------|
| **MCU** | STM32F103C8T6, ARM Cortex-M3, 72MHz |
| **HAL 库** | STM32Cube FW_F1 V1.8.7 |
| **实时系统** | 超级循环 (Super Loop)，非 RTOS |
| **代码生成** | STM32CubeMX v6.17.0 |
| **编译器** | ARM GCC (GNU Tools for STM32) |
| **构建系统** | CMake 3.22+ / Ninja |

### 软件层架构

```
┌─────────────────────────────────────┐
│          App_Loop()                 │  ← 超级循环主调度
│  ┌─────────┬──────────┬─────────┐   │
│  │ 传感器  │ 执行器   │ 通信    │   │
│  │ 采样    │ 控制     │ 处理    │   │
│  └────┬────┴────┬────┴────┬────┘   │
│       │         │         │        │
│  ┌────┴─────────┴─────────┴────┐   │
│  │      BSP 驱动层             │   │  ← 各模块独立驱动
│  │  (I2C / UART / PWM / ADC)  │   │
│  └────────────┬───────────────┘   │
│               │                   │
│  ┌────────────┴───────────────┐   │
│  │  HAL 库 + CMSIS            │   │  ← STM32Cube 硬件抽象层
│  └────────────────────────────┘   │
└─────────────────────────────────────┘
```

---

## 🔌 引脚分配

### 完整引脚分配表

| 引脚 | 功能 | 连接模块 | 方向 |
|------|------|---------|------|
| **PD0** | OSC_IN | 8MHz 晶振 | — |
| **PD1** | OSC_OUT | 8MHz 晶振 | — |
| **PA0** | TIM2_CH1 (PWM) | DRV8833 IN1 (电机A) | 输出 |
| **PA1** | TIM2_CH2 (PWM) | DRV8833 IN2 (电机B) | 输出 |
| **PA2** | USART2_TX | 调试串口 (115200) | 输出 |
| **PA3** | USART2_RX | 调试串口 | 输入 |
| **PA4** | ADC1_IN4 | NTC 热敏电阻分压 | 输入 |
| **PA5** | ADC1_IN5 | 空闲（已配置未使用） | 输入 |
| **PA6** | GPIO_Output | RGB LED — G | 输出 |
| **PA7** | GPIO_Output | RGB LED — B | 输出 |
| **PA8** | TIM1_CH1 | 编码器 A 相 | 输入 |
| **PA9** | TIM1_CH2 | 编码器 B 相 | 输入 |
| **PA10** | EXTI10 | HC-SR04 Echo | 输入/中断 |
| **PA11** | GPIO_Output | HC-SR04 Trig | 输出 |
| **PA13** | SWDIO | SWD 调试 | 双向 |
| **PA14** | SWCLK | SWD 调试 | 输入 |
| **PB0** | GPIO_Output | RGB LED — R | 输出 |
| **PB4** | TIM3_CH1 | WS2812 数据线 | 输出 |
| **PB5** | TIM3_CH2 | 继电器 (默认未配置) | 输出 |
| **PB6** | I2C1_SCL | OLED + AHT20 | 输出 |
| **PB7** | I2C1_SDA | OLED + AHT20 | 双向 |
| **PB8** | TIM4_CH3 (PWM) | SG90 舵机 | 输出 |
| **PB9** | GPIO_Output | 指示灯 / 蜂鸣器 | 输出 |
| **PB10** | USART3_TX | BT24 蓝牙 TX | 输出 |
| **PB11** | USART3_RX | BT24 蓝牙 RX | 输入 |
| **PB12** | EXTI12, 下降沿 | 按键 1 (WS2812 模式切换) | 输入 |
| **PB13** | EXTI13, 下降沿 | 按键 2 (OLED 页面切换) | 输入 |
| **PB14** | GPIO_Input, 上拉 | 循迹传感器 / 光电检测 | 输入 |
| **PB15** | EXTI15, 下降沿 | 编码器按键 (急停) | 输入 |

### I²C 总线设备 (PB6 SCL, PB7 SDA)

| 设备 | I²C 地址 (7位) | 功能 |
|------|---------------|------|
| CH1116 OLED | 0x3D | 128×64 单色显示屏 |
| AHT20 | 0x38 | 温湿度传感器 |

### USART 串口

| 串口 | 引脚 | 波特率 | 用途 |
|------|------|--------|------|
| USART2 | PA2(TX) / PA3(RX) | 115200 | 调试日志输出 + 命令交互 |
| USART3 | PB10(TX) / PB11(RX) | 9600 | BT24 蓝牙模块数据通信 (DMA) |

### 定时器用途

| 定时器 | 模式 | 用途 | PSC | ARR |
|--------|------|------|-----|-----|
| TIM1 | Encoder Mode TI12 | 编码器计数 | 0 | 65535 |
| TIM2 | PWM | DRV8833 电机驱动 (72MHz/72=1MHz, 1KHz) | 71 | 999 |
| TIM3 | PWM + DMA | WS2812 灯带 (72MHz, 每 bit=1.25µs) | 0 | 89 |
| TIM4 | PWM | SG90 舵机 (1MHz tick, 50Hz) | 71 | 19999 |

---

## 📦 外设模块详解

### 1. BT24 蓝牙模块 — `BSP/BT24/`

**通信协议：** UART3 (9600 8N1, DMA 接收)

BT24 是一款低功耗 BLE 蓝牙模块，支持主/从模式切换。

**关键特性：**
- 默认从机模式，可通过 AT 命令切换为主机
- 使用 DMA + 空闲中断接收数据，不阻塞 CPU
- AT 命令集：`AT+<cmd>` 格式
- 蓝牙通信服务 UUID: `0000ffe0-0000-1000-8000-00805f9b34fb`
- 特征值 UUID: `0000ffe1-0000-1000-8000-00805f9b34fb`

**API：**
- `DX_BT24_Init()` — 初始化蓝牙，设置角色
- `DX_BT24_Send()` / `DX_BT24_SendString()` — 发送数据
- `DX_BT24_Receive()` — 阻塞接收
- `DX_BT24_Reset()` — 硬件复位
- `DX_BT24_KeyPulse()` — KEY 引脚脉冲（进入 AT 模式）
- `DX_BT24_IsConnected()` — 查询连接状态

---

### 2. DRV8833 电机驱动 — `BSP/DRV8833/`

**通信协议：** 双路 PWM (TIM2_CH1/CH2, 1KHz)

DRV8833 是一款低压直流电机驱动芯片，通过 IN1/IN2 引脚的电平组合控制电机行为。

**IN1/IN2 真值表：**

| IN1 (PA0) | IN2 (PA1) | 电机行为 |
|-----------|-----------|---------|
| PWM | 0 | 正转 (PWM 调速) |
| 0 | PWM | 反转 (PWM 调速) |
| 0 | 0 | 滑行 (Coast) |
| 1 | 1 | 刹车 (Brake) |

**关键特性：**
- 启动力矩：100% PWM 持续 300ms 后降至目标值
- 支持 0~100% 转速调节
- 防抖死区保护

---

### 3. HC-SR04 超声波测距 — `BSP/HCSR04/`

**通信协议：** GPIO 触发 + EXTI 中断捕获

**工作原理：**
1. Trig 引脚发 10µs 高电平脉冲
2. 模块自动发射 8 个 40KHz 超声波
3. Echo 引脚输出高电平，宽度 = 声波往返时间
4. 距离 = 脉宽 × 声速 / 2

**关键时序：**
- Trig 脉冲：≥10µs（代码使用 15µs 确保触发）
- 等待回声超时：30ms（对应约 5m 最大量程）
- 测距间隔：60ms（避免串扰）

---

### 4. SG90 舵机 — `BSP/SG90/`

**通信协议：** PWM (TIM4_CH3, 50Hz, 20ms 周期)

SG90 是一款微型舵机，通过 PWM 脉宽控制角度：

| 脉宽 | 角度 |
|------|------|
| 500µs (CCR=500) | 0° |
| 1500µs (CCR=1500) | 90° (中位) |
| 2500µs (CCR=2500) | 180° |

**角度换算公式：** `pulse = 500 + angle / 180.0 × 2000`

初始化时舵机归中位 (1500µs, 90°)。

---

### 5. AHT20 温湿度传感器 — `BSP/AHT20/`

**通信协议：** I2C (地址 0x38)

AHT20 是一款高精度温湿度传感器，支持 I2C 通信。

**关键命令：**
| 命令 | 功能 |
|------|------|
| `0xBE` + `0x08` + `0x00` | 初始化/校准 |
| `0xAC` + `0x33` + `0x00` | 触发测量 |
| `0xBA` | 软复位 |
| `0x71` | 读状态寄存器 |

**状态寄存器：**
- bit[7]：忙标志 (1=忙)
- bit[3]：校准使能
- bit[0]：校准完成

**数据转换公式：**
- 湿度 (%RH) = `raw_humidity / 2^20 × 100`
- 温度 (°C) = `raw_temperature / 2^20 × 200 - 50`

---

### 6. NTC 热敏电阻 — `BSP/NTC/`

**通信协议：** ADC (PA4, ADC1_IN4)

使用 10KΩ NTC 热敏电阻 + 10KΩ 上拉电阻组成分压电路。

**温度测量原理：**
1. ADC 读取分压值
2. 计算 NTC 当前电阻值：`R_ntc = R_fixed × (4095 / adc_value - 1)`
3. 通过查表 (Steinhart-Hart 方程预计算) + 线性插值得到温度

**关键特性：**
- 支持串联分压和下拉分压两种拓扑
- 内置 NTC 10K B=3950 查表（-20°C~80°C）
- 可配置固定电阻值校准

---

### 7. WS2812 智能彩灯 — `BSP/WS2812/`

**通信协议：** 单线归零码 (PWM + DMA, TIM3_CH1)

WS2812 是单总线 RGB LED，每颗灯内置 IC，可通过 1 根数据线串联控制。

**时序编码（1.25µs/bit, 800Kbps）：**

| 码型 | 高电平 | 低电平 | 含义 |
|------|--------|--------|------|
| 0 码 | 0.40µs (CCR=29) | 0.85µs | 逻辑 0 |
| 1 码 | 0.85µs (CCR=61) | 0.40µs | 逻辑 1 |
| RESET | 低电平 ≥50µs | — | 帧结束 |

**数据格式：** 每颗灯 24bit = G8 + R8 + B8，高位先发

**DMA 传输流程：**
1. 颜色数据 → 转换成 `pwm_buffer[]`（每 bit→1 个 CCR 值）
2. DMA 自动逐个搬运到 TIM3->CCR1
3. TIM3 以 1.25µs 周期输出对应占空比的 PWM
4. 所有数据传输完毕后触发中断回调

**支持的模式：**
- STATIC — 静态颜色
- RAINBOW — 彩虹渐变
- BREATH — 呼吸灯
- CHASE — 追逐
- OFF — 关闭

---

### 8. CH1116 OLED 显示屏 — `BSP/OLED/`

**通信协议：** I2C (地址 0x3D)

CH1116 是一款 128×64 单色 OLED 驱动芯片，支持 I2C 接口。

**显存组织方式（页模式）：**
- 128 列 × 64 行 = 8 页 (0~7) × 128 列
- 每页 8 像素高，1 字节 = 1 列的 8 个像素
- 共 1024 字节显存

**I²C 控制字节：**
| 字节 | 含义 |
|------|------|
| `0x00` | 连续写命令 |
| `0x80` | 单字节命令 |
| `0x40` | 连续写数据 |

**初始化命令序列的关键步骤：**
1. `0xAE` — 关显示
2. `0xA8`, `0x3F` — 设置多路比 (64)
3. `0xD3`, `0x00` — 显示偏移
4. `0x40` — 起始行
5. `0xA0` / `0xA1` — 段重映射（左右镜像）
6. `0xC0` / `0xC8` — COM 扫描方向（上下镜像）
7. `0xDA`, `0x12` — COM 引脚配置
8. `0x81`, `0xCF` — 对比度
9. `0xD5`, `0x80` — 振荡频率
10. `0xD9`, `0xF1` — 预充电周期
11. `0xDB`, `0x40` — VCOMH 电压
12. `0xA4` — 全局显示（不睡眠）
13. `0xA6` — 正常显示（非反色）
14. `0xAF` — 开显示

**绘图函数：**
- `CH1116_SetPixel()` — 设置单个像素
- `CH1116_DrawChar()` — 绘制 6×8 字符
- `CH1116_DrawString()` — 绘制字符串
- `CH1116_Clear()` — 清除显存
- `CH1116_UpdateScreen()` — 刷新到屏幕（逐页发送 128 字节）

---

### 9. RGB 三色 LED + 流水灯

使用 PB0 (R)、PA6 (G)、PA7 (B) 三引脚共阳极 LED。

- 初始化为 GPIO 推挽输出
- 流水灯模式：R → G → B → 循环，每 500ms 切换
- 代码位于 `App/Src/app_main.c` 的 `LedRunningLight()` 函数

---

## 💬 通信协议

### 调试串口 (USART2, 115200 8N1)

上电自动打印状态信息：
```
codex_stm boot ok
USART2 idle interrupt reception enabled
AHT20: ready
BT24: ready on USART3 slave 9600 8N1 DMA
NTC: standalone, Rfixed=10000 ohm
DRV8833 fan mode: coast 0%
HCSR04: ready
WS2812: static on PB4 TIM3+DMA
PB5 relay: OFF
RGB LED (R=PB0 G=PA6 B=PA7): ready
```

### BT24 蓝牙命令协议

通过蓝牙发送文本命令，格式为 `<命令> <参数>`。

**支持的命令列表：**

| 命令 | 参数 | 功能 |
|------|------|------|
| `status` | — | 获取当前状态 (JSON 格式) |
| `fan` | 0~100 | 设置风扇转速百分比 |
| `fanstop` | — | 停止风扇 |
| `servo` | 0~180 | 设置舵机角度 |
| `ws` | static/rainbow/breath/chase/off | 切换 WS2812 模式 |
| `wsnext` | — | 切换到下一个 WS2812 模式 |
| `wsbr` | 0~255 | 设置 WS2812 亮度 |
| `wscolor` | R G B (0~255) | 设置 WS2812 静态颜色 |
| `pagebt` | — | OLED 切换到蓝牙页面 |
| `pagesensor` | — | OLED 切换到传感器页面 |
| `page` | 0/1/2 | OLED 切换到指定页面 |
| `help` | — | 显示帮助信息 |

**状态回复格式：**
```
fan=60 ws=rainbow page=sensor dist=15.2 ntc=26.8 aht=27.3/65.4
```

### 蓝牙协议解析

- 支持多条命令连写（用分隔符自动拆分）
- 自动去重：连续相同的命令只执行一次
- 蓝牙数据通过 DMA 接收，空闲中断判定帧结束

---

## 🎮 功能与使用

### 人机交互

| 操作 | 触发方式 | 功能 |
|------|---------|------|
| 按键 1 (PB12) | 短按 | 切换 WS2812 灯带模式 |
| 按键 2 (PB13) | 短按 | 切换 OLED 显示页面 |
| 编码器按键 (PB15) | 按下 | 急停电机 |
| 编码器旋钮 | 旋转 | 调节电机目标速度 |
| 蓝牙 | 手机 App | 完整远程控制 |

### OLED 显示页面

| 页面 | 显示内容 |
|------|---------|
| **状态页** | 风扇转速、WS2812 模式、舵机角度、编码器值 |
| **传感器页** | AHT20 温湿度、NTC 温度、超声波距离 |
| **蓝牙页** | 蓝牙连接状态、收发字节数、最后接收的数据 |

### WS2812 灯带模式

| 模式 | 效果 |
|------|------|
| `STATIC` | 静态颜色（可设置） |
| `RAINBOW` | 彩虹渐变循环 |
| `BREATH` | 呼吸灯效果 |
| `CHASE` | 追逐流水效果 |
| `OFF` | 关闭 |

---

## 🔧 构建与烧录

### 环境要求

- **Windows**（推荐，工具链预装）
- **CMake** 3.22+
- **ARM GCC 工具链** (GNU Tools for STM32)
- **Ninja** 构建系统
- **STM32CubeProgrammer** 或 **st-flash**（烧录工具）

### 快速开始 (Windows PowerShell)

```powershell
# 一键构建 + 烧录 + 串口监视
.\tools\dev.ps1

# 仅构建
.\tools\dev.ps1 -BuildOnly

# 仅烧录
.\tools\dev.ps1 -FlashOnly

# 仅串口监视
.\tools\dev.ps1 -MonitorOnly -Port COM3

# 指定串口 + 发布模式
.\tools\dev.ps1 -Port COM5 -BuildType Release
```

### 手动构建 (Linux / 通用)

```bash
# 配置
cmake -S . -B build/Debug -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake

# 编译
cmake --build build/Debug

# 烧录 (需要 st-flash)
cmake --build build/Debug --target flash

# 或者直接用 st-flash
st-flash --reset write build/Debug/codex_stm.bin 0x08000000

# 串口监视
screen /dev/ttyUSB0 115200
```

### 构建产物

```
build/Debug/
├── codex_stm.elf      # ELF 可执行文件
├── codex_stm.bin      # 纯二进制（烧录用）
├── codex_stm.hex      # Intel HEX 格式
├── compile_commands.json  # clangd 索引文件
```

### VS Code + clangd 开发

项目已配置 `.clangd` 文件，配合 `.vscode/` 下的 task/launch 配置：
- 编译数据库路径：`build/Debug/compile_commands.json`
- 自动补全、跳转定义、静态检查

---

## 📱 移动端 App

项目附带一个 Flutter 手机 App `bt24_controller`，位于 `MobileApp/bt24_controller/`。

### 技术栈

- Flutter + Dart
- `flutter_reactive_ble` 插件
- Material Design 3

### 功能

- 扫描并连接 BT24 蓝牙设备
- 快速命令按钮：Status、Fan 30/60/Stop、WS 模式切换、页面切换
- 自定义命令输入框
- 实时日志显示
- 状态解析显示 (转速、温度、距离等)

### 构建 App

```bash
cd MobileApp/bt24_controller
flutter pub get
flutter run
```

### 蓝牙服务信息

| 项目 | 值 |
|------|-----|
| 设备名称 | DX-BT24 (可配置) |
| 服务 UUID | `0000ffe0-0000-1000-8000-00805f9b34fb` |
| 特征值 UUID | `0000ffe1-0000-1000-8000-00805f9b34fb` |
| 属性 | 读写 + Notify |
| 波特率 | 9600 8N1 |

---

## 📁 项目结构

```
codex_stm/
├── App/                          # 应用层
│   ├── Inc/
│   │   └── app_main.h            # 应用接口声明
│   └── Src/
│       └── app_main.c            # 主循环 + 所有业务逻辑 (2815行)
├── BSP/                          # 板级支持包 (Board Support Package)
│   ├── AHT20/                    # AHT20 温湿度传感器
│   │   ├── Inc/aht20.h
│   │   └── Src/aht20.c
│   ├── BT24/                     # BT24 蓝牙模块
│   │   ├── Inc/dx_bt24.h
│   │   └── Src/dx_bt24.c
│   ├── DRV8833/                  # DRV8833 电机驱动
│   │   ├── Inc/drv8833.h
│   │   └── Src/drv8833.c
│   ├── HCSR04/                   # HC-SR04 超声波
│   │   ├── Inc/hcsr04.h
│   │   └── Src/hcsr04.c
│   ├── NTC/                      # NTC 热敏电阻
│   │   ├── Inc/ntc.h
│   │   └── Src/ntc.c
│   ├── OLED/                     # CH1116 OLED 显示屏
│   │   ├── Inc/
│   │   │   ├── ch1116.h
│   │   │   ├── font.h
│   │   │   └── oled_font_6x8.h
│   │   └── Src/
│   │       ├── ch1116.c
│   │       └── oled_font_6x8.c
│   ├── SG90/                     # SG90 舵机
│   │   ├── Inc/sg90.h
│   │   └── Src/sg90.c
│   └── WS2812/                   # WS2812 智能彩灯
│       ├── Inc/ws2812.h
│       └── Src/ws2812.c
├── Core/                         # CubeMX 生成的核心代码
│   ├── Inc/                      # 头文件 (main.h, 外设头文件)
│   └── Src/                      # 源文件 (main.c, gpio.c, tim.c, usart.c, i2c.c, adc.c, dma.c)
├── Drivers/                      # STM32 HAL 库 (CubeMX 生成)
│   └── STM32F1xx_HAL_Driver/
├── MobileApp/                    # 手机端 Flutter App
│   └── bt24_controller/
│       └── lib/
│           ├── main.dart
│           └── src/
│               ├── app.dart
│               ├── pages/ble_home_page.dart
│               └── models/
│                   ├── board_status.dart
│                   └── quick_command.dart
├── cmake/                        # CMake 配置
│   ├── gcc-arm-none-eabi.cmake   # ARM GCC 工具链文件
│   └── stm32cubemx/              # CubeMX CMake 集成
├── tools/                        # 开发工具脚本
│   ├── dev.ps1                   # 一键开发 (构建+烧录+监视)
│   └── serial_monitor.ps1        # 串口监视器
├── build/                        # 编译输出 (gitignore)
├── .clangd                       # clangd LSP 配置
├── .gitignore
├── CMakeLists.txt                # 顶层 CMake 构建文件
├── CMakePresets.json             # CMake 预设配置
└── codex_stm.ioc                 # STM32CubeMX 项目文件
```

---

## 📖 学习路线建议

建议按以下顺序阅读代码，从简单到复杂：

| 阶段 | 模块 | 学习重点 |
|------|------|---------|
| ① | `app_main.c` (文件头 + Init) | 系统整体架构、初始化流程 |
| ② | `BSP/SG90/` | PWM 基本原理、定时器配置 |
| ③ | `BSP/HCSR04/` | GPIO 输入输出、外部中断 (EXTI) |
| ④ | `BSP/AHT20/` | I²C 通信协议、HAL 库 I²C API |
| ⑤ | `BSP/OLED/` | I²C 高级应用、显存管理、页模式 |
| ⑥ | `BSP/DRV8833/` | 双路 PWM、电机控制逻辑 |
| ⑦ | `BSP/NTC/` | ADC 模数转换、查表插值算法 |
| ⑧ | `BSP/BT24/` | UART DMA 接收、AT 命令集、蓝牙协议 |
| ⑨ | `BSP/WS2812/` | PWM+DMA 协同、精确时序编码（最难） |
| ⑩ | `app_main.c` (完整) | 综合理解：超级循环、中断回调、协议解析 |

---

## ⚠️ 常见问题

**Q: WS2812 灯带不亮？**
A: 检查 PB4 是否连接正确，确保 TIM3_PWM + DMA 已开启。WS2812 需要 5V 供电，不要用 3.3V。

**Q: 蓝牙搜不到设备？**
A: BT24 默认为从机模式，上电后处于可发现状态。可通过串口 AT 命令检查 `AT+ROLE?` 确认配置。

**Q: 电机不转？**
A: 检查 DRV8833 供电（VS 需要 2.7V~10.8V），确认编码器归零时电机会停止。

**Q: OLED 显示不正常？**
A: 检查 I²C 地址（0x3D），可用 I²C 扫描功能检测总线上设备的地址。

**Q: 构建报错找不到编译器？**
A: CMakeLists.txt 使用 `cmake/gcc-arm-none-eabi.cmake` 工具链文件，确保该文件路径正确。

---

## 📄 许可

本项目仅供学习参考。
