/*
 * =============================================================================
 * 文件名  ： ch1116.c
 * 功 能  ： CH1116 OLED 显示屏 I2C 驱动实现
 *           本驱动兼容 SH1106 控制器，采用页寻址模式（Page Addressing）
 * 硬件接口： I2C（标准 I2C 协议）
 * 设备地址： 0x3D（7 位地址），对应 8 位写地址 0x7A
 *           实际使用 0x3D << 1 = 0x7A
 * 分辨率 ： 128×64 像素
 *
 * I2C 协议 —— 控制字节说明：
 *   I2C 数据包的首字节为 "控制字节"（Co + D/C#），用于指示后续数据的类型：
 *     0x00  —— 连续命令流（Co=0, D/C#=0）：后续所有字节都是命令
 *     0x40  —— 连续数据流（Co=0, D/C#=1）：后续所有字节都是显存数据
 *     0x80  —— 单条命令  （Co=1, D/C#=0）：仅一个命令字节，之后可切换
 *   本驱动使用 0x80 发送单条命令，用 0x40 发送显存数据
 *
 * 显存机制（页模式 Page Addressing）：
 *   128×64 像素的 OLED 屏幕被划分为 8 页（page），每页 8 个像素行（一行 = 一个 bit）：
 *     - Page 0: Y 坐标 0 ~ 7
 *     - Page 1: Y 坐标 8 ~ 15
 *     - ...
 *     - Page 7: Y 坐标 56 ~ 63
 *   每页有 128 个列（X 坐标 0 ~ 127），每个列对应一个字节，
 *   该字节的 bit[0]~bit[7] 分别表示该列从上到下的 8 个像素。
 *
 * 显存缓冲区（buffer）：
 *   大小为 CH1116_BUFFER_SIZE = 128 * 8 = 1024 字节
 *   索引计算： buffer[x + page * CH1116_WIDTH]
 *   其中 x 为列坐标（0~127），page = y / 8，bit = y % 8
 * =============================================================================
 */

#include "ch1116.h"
#include "font.h"
#include <string.h>

/* =============================================================================
 * I2C 控制字节宏定义
 * ============================================================================= */

/*
 * I2C 数据包格式： [控制字节] [数据1] [数据2] ...
 *
 * 控制字节结构（Co 位 | D/C# 位 | X | X | X | X | X | X）：
 *   bit[7] Co 位    —— 1 = 仅一个数据字节，后面跟随 STOP
 *                       0 = 连续多个数据字节
 *   bit[6] D/C# 位  —— 0 = 数据字节是命令（Command）
 *                       1 = 数据字节是显存数据（Data）
 *   bit[5:0] —— 保留，固定为 0
 */
#define CH1116_CONTROL_CMD_SINGLE  0x80U  /* Co=1, D/C#=0: 单条命令 */
#define CH1116_CONTROL_CMD_STREAM  0x00U  /* Co=0, D/C#=0: 连续命令流 */
#define CH1116_CONTROL_DATA_STREAM 0x40U  /* Co=0, D/C#=1: 连续数据流 */

/* =============================================================================
 * CH1116 / SH1106 命令宏定义
 *
 * 说明： CH1116 芯片命令集与 SH1106 完全兼容
 *       每个指令码前须通过控制字节（0x80 或 0x00）发给 OLED
 * =============================================================================
 */

#define CH1116_CMD_SET_CONTRAST    0x81U  /* 设置对比度，后面需跟 1 字节对比度值（0~255） */
#define CH1116_CMD_DISPLAY_OFF     0xAEU  /* 关闭显示（进入省电模式），显存数据保留 */
#define CH1116_CMD_DISPLAY_ON      0xAFU  /* 打开显示（从省电模式恢复），显示当前显存内容 */
#define CH1116_CMD_SET_PAGE_ADDR   0xB0U  /* 设置页地址（0xB0~0xB7），用于页寻址模式 */
#define CH1116_CMD_SET_SEG_REMAP   0xA1U  /* 段重映射（左右翻转）：0xA0=正常，0xA1=镜像 */
#define CH1116_CMD_SET_COM_SCAN    0xC8U  /* COM 扫描方向：0xC0=正常（上到下），0xC8=反向（下到上） */
#define CH1116_CMD_SET_DISPLAY_OFFS_MODE 0xD3U  /* 显示偏移设置，后跟偏移量（0~63） */
#define CH1116_CMD_SET_START_LINE  0x40U  /* 显示起始行（0x40~0x7F），控制垂直滚动 */
#define CH1116_CMD_SET_MUX_RATIO   0xA8U  /* 多路比设置（相当于占空比），后跟 1 字节参数 */
#define CH1116_CMD_SET_DC_DC       0xADU  /* DC-DC 电荷泵控制 */
#define CH1116_CMD_SET_CLOCK       0xD5U  /* 振荡器频率/时钟分频设置 */
#define CH1116_CMD_SET_PRECHARGE   0xD9U  /* 预充电周期设置 */
#define CH1116_CMD_SET_COM_PINS    0xDAU  /* COM 引脚硬件配置 */
#define CH1116_CMD_SET_VCOMH       0xDBU  /* VCOMH（COM 高电平）去电平设置 */
#define CH1116_CMD_SET_NORMAL      0xA6U  /* 正常显示模式：0xA6=正常（1=亮），0xA7=反向（0=亮） */

/* =============================================================================
 * 底层 I2C 写命令函数（静态内部函数）
 * ============================================================================= */

/*
 * CH1116_WriteCommand —— 通过 I2C 向 OLED 发送一条控制命令
 *
 * 数据包格式：
 *   [0x80] [command]
 *
 *   首字节 0x80（控制字节）：Co=1（单字节）, D/C#=0（命令类型）
 *   第二个字节：命令码
 *
 * I2C 写流程：
 *   1. START 信号
 *   2. 发送设备地址（7 位地址左移 1 位，bit[0]=0 写操作）
 *   3. 等待 ACK
 *   4. 发送控制字节 0x80
 *   5. 等待 ACK
 *   6. 发送命令字节 command
 *   7. 等待 ACK
 *   8. STOP 信号
 *
 * 返回： HAL_OK / HAL_ERROR
 */
static HAL_StatusTypeDef CH1116_WriteCommand(CH1116_HandleTypeDef *oled, uint8_t command)
{
  uint8_t packet[2];

  packet[0] = CH1116_CONTROL_CMD_SINGLE;  /* 控制字节：单条命令 */
  packet[1] = command;                      /* 命令码 */

  return HAL_I2C_Master_Transmit(oled->hi2c,
                                 (uint16_t)(oled->address_7bit << 1),
                                 packet,
                                 sizeof(packet),
                                 HAL_MAX_DELAY);
}

/*
 * CH1116_WriteCommandList —— 依次发送多条命令到 OLED
 *
 * 逐个调用 CH1116_WriteCommand 发送命令序列（初始化常用）
 * 一旦中间有命令失败则立刻返回错误
 *
 * 参数：
 *   oled     —— OLED 句柄指针
 *   commands —— 命令数组首地址
 *   length   —— 命令数组长度
 *
 * 返回： HAL_OK（全部成功）/ HAL_ERROR（其中一条失败）
 */
static HAL_StatusTypeDef CH1116_WriteCommandList(CH1116_HandleTypeDef *oled, const uint8_t *commands, uint16_t length)
{
  HAL_StatusTypeDef status;
  uint16_t index;

  for (index = 0; index < length; ++index)
  {
    status = CH1116_WriteCommand(oled, commands[index]);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  return HAL_OK;
}

/*
 * CH1116_SetPageAddress —— 设置当前写入的页地址和列地址（页寻址模式）
 *
 * 页寻址模式下，向 OLED 发送数据之前必须先设置：
 *   1. 页地址（Page）：通过 0xB0 | page 选择 8 页中的一页
 *   2. 列地址低 4 位（Column Low）：通过 0x00 | (column & 0x0F)
 *   3. 列地址高 4 位（Column High）：通过 0x10 | ((column >> 4) & 0x0F)
 *
 * 设置后，OLED 内部指针指向 (page, column) 位置，
 * 后续每写入一个数据字节，列指针自动 +1（跨页不会自动换页）
 *
 * 参数：
 *   oled —— OLED 句柄指针
 *   page —— 目标页（0~7），对应行范围 page*8 ~ page*8+7
 */
static HAL_StatusTypeDef CH1116_SetPageAddress(CH1116_HandleTypeDef *oled, uint8_t page)
{
  HAL_StatusTypeDef status;
  uint8_t column = oled->column_offset;  /* 列偏移量，默认 2（CH1116 特性） */

  /* 设置页地址： 0xB0 | page（page 只取低 4 位，0~7） */
  status = CH1116_WriteCommand(oled, (uint8_t)(CH1116_CMD_SET_PAGE_ADDR | (page & 0x0FU)));
  if (status != HAL_OK)
  {
    return status;
  }

  /* 设置列地址低 4 位： 0x00 | (column & 0x0F) */
  status = CH1116_WriteCommand(oled, (uint8_t)(0x00U | (column & 0x0FU)));
  if (status != HAL_OK)
  {
    return status;
  }

  /* 设置列地址高 4 位： 0x10 | ((column >> 4) & 0x0F) */
  return CH1116_WriteCommand(oled, (uint8_t)(0x10U | ((column >> 4) & 0x0FU)));
}

/* =============================================================================
 * 初始化函数
 * ============================================================================= */

/*
 * CH1116_Init —— 初始化 CH1116 OLED 显示屏
 *
 * 初始化命令序列详解（按发送顺序）：
 *
 *   0xAE  —— DISPLAY_OFF：关闭显示
 *           进入初始化状态前必须先关显示，防止中间状态闪烁
 *
 *   0x02  —— 低列地址（column low nibble = 2）
 *   0x10  —— 高列地址（column high nibble = 1）=> 列起始地址为 0x12（= 18）
 *           设置显示 RAM 的起始列，配合 column_offset=2 时实际内部列地址偏移
 *
 *   0x40  —— START_LINE：显示起始行 = 0
 *           设置从上往下的第 0 行作为显示 RAM 的起始行
 *
 *   0x81  —— SET_CONTRAST：设置对比度
 *   0xFF  —— 对比度值 = 255（最大），数值越大屏幕越亮
 *
 *   0xA1  —— SEG_REMAP：段重映射（左右翻转）
 *           0xA0=正常排列，0xA1=镜像排列（通常设为 0xA1）
 *
 *   0xC8  —— COM_SCAN：COM 扫描方向（上下翻转）
 *           0xC0=从上到下扫描，0xC8=从下到上扫描
 *           配合 0xA1 可决定屏幕的正向显示方向
 *
 *   0xA6  —— NORMAL：正常显示模式（非反白）
 *           0xA6=1 点亮像素，0xA6=0 关闭像素
 *
 *   0xA8  —— SET_MUX_RATIO：设置多路比（占空比）
 *   0x3F  —— 多路比 = 63（对应 64 行，即 1/64 占空比）
 *           对于 64 行像素的屏幕，多路比设为 63（行数 - 1）
 *
 *   0xD3  —— SET_DISPLAY_OFFSET：显示偏移
 *   0x00  —— 偏移量 = 0（无偏移）
 *           将显示 RAM 内容整体垂直偏移若干行
 *
 *   0xD5  —— SET_CLOCK：振荡器频率/分频设置
 *   0x80  —— [3:0] 时钟分频 = 0，[7:4] 振荡器频率 = 8
 *           默认值即可正常工作
 *
 *   0xD9  —— SET_PRECHARGE：预充电周期
 *   0x1F  —— [3:0] 相位 1 周期 = 15，[7:4] 相位 2 周期 = 1
 *           预充电时间会影响显示亮度和均匀性
 *
 *   0xDA  —— SET_COM_PINS：COM 引脚硬件配置
 *   0x12  —— bit[5]=1 交替 COM 配置，bit[4]=0 禁用 COM 左右重映射
 *           0x02 用于 64 行屏幕的默认配置，0x12 常用
 *
 *   0xDB  —— SET_VCOMH：VCOMH 去电平设置
 *   0x40  —— VCOMH = 0.83 × VCC（典型值）
 *           影响显示对比度和功耗
 *
 *   0xAD  —— DC-DC：电荷泵控制
 *   0x8B  —— 0x8B = 使能 DC-DC 电荷泵（bit[3]=1）
 *           电荷泵为 OLED 驱动提供高电压
 *
 *   0x33  —— 设置电荷泵电压倍率（33h = 7.5V 左右）
 *
 *   0xAF  —— DISPLAY_ON：打开显示
 *           初始化完成后开显示，此时 OLED 亮起
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef CH1116_Init(CH1116_HandleTypeDef *oled,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t address_7bit)
{
  static const uint8_t init_sequence[] =
  {
    CH1116_CMD_DISPLAY_OFF,                      /* 0xAE：关闭显示（进入配置态） */
    0x02U,                                       /* 列地址低字节 = 2 */
    0x10U,                                       /* 列地址高字节 = 1（总起始列=0x12=18） */
    CH1116_CMD_SET_START_LINE | 0x00U,           /* 0x40：显示起始行 = 第 0 行 */
    CH1116_CMD_SET_CONTRAST, 0xFFU,              /* 0x81 0xFF：对比度最大 */
    CH1116_CMD_SET_SEG_REMAP,                    /* 0xA1：段重映射（左右翻转） */
    CH1116_CMD_SET_COM_SCAN,                     /* 0xC8：COM 反向扫描（上下翻转） */
    CH1116_CMD_SET_NORMAL,                       /* 0xA6：正常显示模式 */
    CH1116_CMD_SET_MUX_RATIO, 0x3FU,             /* 0xA8 0x3F：多路比 = 63 = 64 行 */
    CH1116_CMD_SET_DISPLAY_OFFS_MODE, 0x00U,     /* 0xD3 0x00：显示无偏移 */
    CH1116_CMD_SET_CLOCK, 0x80U,                 /* 0xD5 0x80：时钟分频/频率 */
    CH1116_CMD_SET_PRECHARGE, 0x1FU,             /* 0xD9 0x1F：预充电周期 */
    CH1116_CMD_SET_COM_PINS, 0x12U,              /* 0xDA 0x12：COM 引脚配置 */
    CH1116_CMD_SET_VCOMH, 0x40U,                 /* 0xDB 0x40：VCOMH 电平 */
    CH1116_CMD_SET_DC_DC, 0x8BU,                 /* 0xAD 0x8B：使能电荷泵 */
    0x33U,                                       /* 电荷泵电压设置 */
    CH1116_CMD_DISPLAY_ON                        /* 0xAF：打开显示 */
  };

  if ((oled == NULL) || (hi2c == NULL))
  {
    return HAL_ERROR;
  }

  /* 保存句柄参数 */
  oled->hi2c = hi2c;
  oled->address_7bit = address_7bit;
  oled->column_offset = CH1116_DEFAULT_COL_OFFSET;  /* CH1116 默认列偏移 2 */
  oled->width = CH1116_WIDTH;
  oled->height = CH1116_HEIGHT;
  oled->initialized = 0U;

  /* 初始化前清空显存缓冲区 */
  CH1116_Clear(oled);

  /* 等待 OLED 上电稳定 */
  HAL_Delay(20);

  /* 发送初始化命令序列 */
  if (CH1116_WriteCommandList(oled, init_sequence, sizeof(init_sequence)) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 初始化完成后，将清空的显存刷新到 OLED */
  if (CH1116_UpdateScreen(oled) != HAL_OK)
  {
    return HAL_ERROR;
  }

  oled->initialized = 1U;
  HAL_Delay(100);  /* 等待 OLED 完全稳定 */
  return HAL_OK;
}

/* =============================================================================
 * 显存刷新函数
 * ============================================================================= */

/*
 * CH1116_UpdateScreen —— 将 RAM 中的显存缓冲区写入 OLED 进行刷新
 *
 * 流程：
 *   对每一页（page 0~7）：
 *     1. 设置当前页地址和列地址（CH1116_SetPageAddress）
 *     2. 通过 I2C 发送数据包：[0x40] [128 字节显存数据]
 *        - 首字节 0x40（控制字节：Co=0, D/C#=1）= 连续数据流
 *        - 后续 128 字节：该页从 column 0~127 的像素数据
 *     3. 每字节的每个 bit 对应一行的像素（bit[0]=最上行, bit[7]=最下行）
 *
 * 此函数必须在所有绘图操作（SetPixel/DrawChar/DrawString）之后调用，
 * 否则更改不会显示在屏幕上。
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef CH1116_UpdateScreen(CH1116_HandleTypeDef *oled)
{
  HAL_StatusTypeDef status;
  uint8_t page;
  /*
   * tx 缓冲区： 1 字节控制字节 + CH1116_WIDTH（128）字节显存数据 = 129 字节
   * 首字节： 0x40（连续数据流控制字节）
   * 后续： 一页 128 列的像素数据
   */
  uint8_t tx[1U + CH1116_WIDTH];

  if ((oled == NULL) || (oled->hi2c == NULL))
  {
    return HAL_ERROR;
  }

  tx[0] = CH1116_CONTROL_DATA_STREAM;  /* 控制字节：连续数据流 */

  /* 逐页刷新（共 8 页） */
  for (page = 0; page < CH1116_PAGES; ++page)
  {
    /* 设置页地址和列地址 */
    status = CH1116_SetPageAddress(oled, page);
    if (status != HAL_OK)
    {
      return status;
    }

    /* 将显存缓冲区中该页的数据拷贝到发送缓冲区 */
    memcpy(&tx[1], &oled->buffer[page * CH1116_WIDTH], CH1116_WIDTH);

    /* 通过 I2C 发送数据（控制字节 + 128 字节像素数据） */
    status = HAL_I2C_Master_Transmit(oled->hi2c,
                                     (uint16_t)(oled->address_7bit << 1),
                                     tx,
                                     sizeof(tx),
                                     HAL_MAX_DELAY);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  return HAL_OK;
}

/* =============================================================================
 * 显示控制函数
 * ============================================================================= */

/*
 * CH1116_SetContrast —— 设置 OLED 对比度
 *
 * 参数 contrast 范围： 0~255
 *   - 0： 最暗（几乎看不见）
 *   - 255： 最亮（默认值）
 *
 * 命令序列： 0x81 [contrast]
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef CH1116_SetContrast(CH1116_HandleTypeDef *oled, uint8_t contrast)
{
  HAL_StatusTypeDef status;

  /* 发送对比度命令 0x81 */
  status = CH1116_WriteCommand(oled, CH1116_CMD_SET_CONTRAST);
  if (status != HAL_OK)
  {
    return status;
  }

  /* 发送对比度值（0~255） */
  return CH1116_WriteCommand(oled, contrast);
}

/*
 * CH1116_SetDisplayOn —— 控制 OLED 显示开关
 *
 * on = true  ： 发送 0xAF（打开显示，从省电模式恢复）
 * on = false ： 发送 0xAE（关闭显示，进入省电模式）
 *
 * 关闭显示时显存内容不会丢失，重新打开后显示之前的内容
 *
 * 返回： HAL_OK / HAL_ERROR
 */
HAL_StatusTypeDef CH1116_SetDisplayOn(CH1116_HandleTypeDef *oled, bool on)
{
  return CH1116_WriteCommand(oled, on ? CH1116_CMD_DISPLAY_ON : CH1116_CMD_DISPLAY_OFF);
}

/* =============================================================================
 * 基本绘图函数
 * ============================================================================= */

/*
 * CH1116_Clear —— 清空显存缓冲区（全部设为黑色/熄灭）
 */
void CH1116_Clear(CH1116_HandleTypeDef *oled)
{
  CH1116_Fill(oled, CH1116_COLOR_BLACK);
}

/*
 * CH1116_Fill —— 用指定颜色填充整个显存缓冲区
 *
 * color = CH1116_COLOR_WHITE： 全亮（0xFF）
 * color = CH1116_COLOR_BLACK： 全灭（0x00）
 */
void CH1116_Fill(CH1116_HandleTypeDef *oled, CH1116_Color_t color)
{
  if (oled == NULL)
  {
    return;
  }

  memset(oled->buffer, (color == CH1116_COLOR_WHITE) ? 0xFF : 0x00, sizeof(oled->buffer));
}

/*
 * CH1116_SetPixel —— 在显存缓冲区中设置单个像素
 *
 * 显存索引计算（页模式）：
 *   页号 page = y / 8
 *   位偏移 bit = y % 8（bit[0] = 最上方像素，bit[7] = 最下方像素）
 *   缓冲区索引 = x + page * CH1116_WIDTH
 *
 * 例如在坐标 (10, 15) 设置白点：
 *   page = 15/8 = 1
 *   bit  = 15%8 = 7
 *   索引 = 10 + 1 * 128 = 138
 *   buffer[138] |= (1 << 7)
 *
 * 注意： 此函数只修改 RAM 中的缓冲区，必须调用
 *        CH1116_UpdateScreen() 才能反映到 OLED 屏幕
 *
 * 参数：
 *   oled  —— OLED 句柄指针
 *   x     —— X 坐标（0 ~ width-1）
 *   y     —— Y 坐标（0 ~ height-1）
 *   color —— 像素颜色（BLACK=灭，WHITE=亮）
 */
void CH1116_SetPixel(CH1116_HandleTypeDef *oled, uint8_t x, uint8_t y, CH1116_Color_t color)
{
  uint16_t index;
  uint8_t bit;

  /* 边界检查：超出屏幕范围的坐标直接忽略 */
  if ((oled == NULL) || (x >= oled->width) || (y >= oled->height))
  {
    return;
  }

  /* 计算缓冲区索引： index = x + (y / 8) * width */
  index = x + ((uint16_t)(y / 8U) * oled->width);
  /* 计算该像素在位域中的位置： bit = y % 8 */
  bit = (uint8_t)(1U << (y & 0x07U));

  if (color == CH1116_COLOR_WHITE)
  {
    oled->buffer[index] |= bit;     /* 置位：点亮像素 */
  }
  else
  {
    oled->buffer[index] &= (uint8_t)(~bit);  /* 清零：熄灭像素 */
  }
}

/* =============================================================================
 * 字符 / 字符串绘制函数
 * ============================================================================= */

/*
 * CH1116_DrawChar —— 在显存缓冲区中绘制一个 ASCII 字符
 *
 * 使用 6×8 点阵字库（详见 oled_font_6x8.c）：
 *   - 每个字符占 6 像素宽 × 8 像素高
 *   - 字符编码范围： 0x20（空格）~ 0x7E（~）
 *   - 超出范围的字符自动替换为 '?'
 *
 * 绘制方式：
 *   遍历字库中该字符的 6 个字节，对每个字节的 8 个 bit，
 *   逐像素调用 SetPixel 设置到显存缓冲区
 *
 * 参数：
 *   oled  —— OLED 句柄指针
 *   x     —— 字符左上角 X 坐标
 *   y     —— 字符左上角 Y 坐标
 *   ch    —— 待绘制的 ASCII 字符
 *   color —— 字符颜色（BLACK/WHITE）
 */
void CH1116_DrawChar(CH1116_HandleTypeDef *oled, uint8_t x, uint8_t y, char ch, CH1116_Color_t color)
{
  uint8_t row;
  uint8_t column;
  const uint8_t *glyph;

  /* 检查字符是否在字库范围内（0x20~0x7E），范围外替换为 '?' */
  if ((uint8_t)ch < OLED_FONT_6X8_FIRST || (uint8_t)ch > OLED_FONT_6X8_LAST)
  {
    ch = '?';
  }

  /* 获取该字符在字库中的字形数据地址 */
  glyph = oled_font_6x8[(uint8_t)ch - OLED_FONT_6X8_FIRST];

  /* 逐列扫描（6 列） */
  for (column = 0; column < OLED_FONT_6X8_WIDTH; ++column)
  {
    /* 逐行扫描（8 行），检查该列字节的对应 bit */
    for (row = 0; row < OLED_FONT_6X8_HEIGHT; ++row)
    {
      /* bit=1 则用指定颜色绘制，bit=0 则为黑色（透明背景） */
      CH1116_SetPixel(oled,
                      (uint8_t)(x + column),
                      (uint8_t)(y + row),
                      ((glyph[column] >> row) & 0x01U) ? color : CH1116_COLOR_BLACK);
    }
  }
}

/*
 * CH1116_DrawString —— 在显存缓冲区中绘制 ASCII 字符串
 *
 * 从左到右依次绘制每个字符，字符间距 = 0
 * 若字符串超出屏幕宽度则自动截断
 *
 * 参数：
 *   oled  —— OLED 句柄指针
 *   x     —— 字符串起始 X 坐标（第一个字符左上角）
 *   y     —— 字符串起始 Y 坐标
 *   text  —— 待绘制的以 '\0' 结尾的 ASCII 字符串
 *   color —— 字符颜色（BLACK/WHITE）
 */
void CH1116_DrawString(CH1116_HandleTypeDef *oled, uint8_t x, uint8_t y, const char *text, CH1116_Color_t color)
{
  uint8_t cursor_x = x;

  if ((oled == NULL) || (text == NULL))
  {
    return;
  }

  /* 循环处理字符串中的每个字符，直到遇到 '\0' 结束符 */
  while (*text != '\0')
  {
    /* 如果当前字符超出屏幕宽度则停止绘制 */
    if ((cursor_x + OLED_FONT_6X8_WIDTH) > oled->width)
    {
      break;
    }

    /* 绘制单个字符 */
    CH1116_DrawChar(oled, cursor_x, y, *text, color);

    /* 光标右移一个字宽（6 像素） */
    cursor_x = (uint8_t)(cursor_x + OLED_FONT_6X8_WIDTH);
    ++text;
  }
}

/* =============================================================================
 * 位图绘制函数
 * ============================================================================= */

/*
 * CH1116_DrawBitmap —— 在显存缓冲区中绘制位图
 *
 * 位图编码方式（与 OLED 显存格式一致，页模式）：
 *   位图数据按列→行排列，每 8 行组成一个"页"（byte）
 *   字节索引 = x + (y / 8) * width
 *   位偏移  = y % 8
 *
 * 注意： 此函数只处理单色位图（每个像素 1bit），
 *        不进行缩放——位图大小就是 width × height 像素
 *
 * 参数：
 *   oled   —— OLED 句柄指针
 *   x      —— 位图左上角 X 坐标
 *   y      —— 位图左上角 Y 坐标
 *   width  —— 位图宽度（像素）
 *   height —— 位图高度（像素）
 *   bitmap —— 位图数据数组（页模式编码）
 *   color  —— 前景色（位图 1 像素的颜色）
 */
void CH1116_DrawBitmap(CH1116_HandleTypeDef *oled,
                       uint8_t x,
                       uint8_t y,
                       uint8_t width,
                       uint8_t height,
                       const uint8_t *bitmap,
                       CH1116_Color_t color)
{
  uint16_t byte_index;
  uint8_t bit_index;
  uint8_t pixel_x;
  uint8_t pixel_y;

  if ((oled == NULL) || (bitmap == NULL))
  {
    return;
  }

  /* 逐行扫描位图 */
  for (pixel_y = 0; pixel_y < height; ++pixel_y)
  {
    /* 逐列扫描位图 */
    for (pixel_x = 0; pixel_x < width; ++pixel_x)
    {
      /* 计算位图数据中的字节索引和位偏移（页模式） */
      byte_index = pixel_x + ((uint16_t)(pixel_y / 8U) * width);
      bit_index = (uint8_t)(pixel_y & 0x07U);

      /* 如果该像素在位图中为 1，则用指定颜色绘制到 OLED 显存 */
      if (((bitmap[byte_index] >> bit_index) & 0x01U) != 0U)
      {
        CH1116_SetPixel(oled, (uint8_t)(x + pixel_x), (uint8_t)(y + pixel_y), color);
      }
    }
  }
}
