/*
 * =============================================================================
 * 文件名  ： ch1116.h
 * 功 能  ： CH1116 OLED 显示屏 I2C 驱动接口定义（头文件）
 *           本驱动兼容 SH1106 控制器，采用页寻址模式（Page Addressing）
 * 硬件接口： I2C（标准 I2C 协议）
 * 设备地址： 0x3D（7 位地址）
 *           写操作： (0x3D << 1) = 0x7A
 * 分辨率 ： 128 × 64 像素
 * 驱动芯片： CH1116 / SH1106
 *
 * I2C 控制字节说明（数据包首字节）：
 *   0x00 —— 连续命令流（Co=0, D/C#=0）
 *   0x40 —— 连续数据流（Co=0, D/C#=1）
 *   0x80 —— 单条命令  （Co=1, D/C#=0）
 *
 * 显存组织方式（页模式）：
 *   屏幕被划分为 8 页（page 0~7），每页 128 字节（对应 128 列）
 *   每字节的 bit[0]~bit[7] 对应 8 行像素
 *   缓冲区大小 = 128 列 × 8 页 = 1024 字节
 *
 * 使用示例：
 *   CH1116_HandleTypeDef oled;
 *   CH1116_Init(&oled, &hi2c1, CH1116_I2C_ADDR_7BIT);
 *   CH1116_DrawString(&oled, 0, 0, "Hello World!", CH1116_COLOR_WHITE);
 *   CH1116_UpdateScreen(&oled);
 * =============================================================================
 */

#ifndef CH1116_H
#define CH1116_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* =============================================================================
 * 屏幕参数宏定义
 * ============================================================================= */

#define CH1116_WIDTH                128U   /* 屏幕宽度（像素列数） */
#define CH1116_HEIGHT               64U    /* 屏幕高度（像素行数） */
#define CH1116_PAGES                (CH1116_HEIGHT / 8U)  /* 总页数 = 64/8 = 8 */
#define CH1116_BUFFER_SIZE          (CH1116_WIDTH * CH1116_PAGES)  /* 显存缓冲区大小 = 1024 字节 */

#define CH1116_I2C_ADDR_7BIT        0x3DU  /* CH1116 默认 7 位 I2C 地址 */
#define CH1116_DEFAULT_COL_OFFSET   2U     /* 默认列偏移量（CH1116 特性需要偏移 2 列） */

/* =============================================================================
 * 颜色枚举类型
 * ============================================================================= */

/*
 * CH1116_Color_t —— 像素颜色枚举
 *
 * CH1116_COLOR_BLACK = 0 —— 像素熄灭（黑色）
 * CH1116_COLOR_WHITE = 1 —— 像素点亮（白色）
 *
 * 单色 OLED 只有亮/灭两种状态
 */
typedef enum
{
  CH1116_COLOR_BLACK = 0U,   /* 黑色/熄灭 */
  CH1116_COLOR_WHITE = 1U    /* 白色/点亮 */
} CH1116_Color_t;

/* =============================================================================
 * 结构体类型定义
 * ============================================================================= */

/*
 * CH1116_HandleTypeDef —— CH1116 OLED 句柄
 *
 * 成员说明：
 *   hi2c          —— HAL I2C 句柄指针，指向已初始化的 I2C 外设
 *   address_7bit  —— OLED 的 7 位 I2C 从机地址（默认 0x3D）
 *   column_offset —— 列偏移量（CH1116 需要 2，SH1106 通常为 0）
 *   width         —— 屏幕宽度（像素），默认 128
 *   height        —— 屏幕高度（像素），默认 64
 *   initialized   —— 初始化标志（0=未初始化，1=已初始化）
 *   buffer[]      —— 显存缓冲区（1024 字节），所有绘图操作在此修改
 *                    必须调用 CH1116_UpdateScreen() 将 buffer 刷到 OLED
 *
 * buffer 索引计算：
 *   index = x + (y / 8) * CH1116_WIDTH
 *   其中 x=0~127（列），y=0~63（行）
 */
typedef struct
{
  I2C_HandleTypeDef *hi2c;           /* I2C 外设句柄 */
  uint8_t address_7bit;              /* OLED I2C 地址（7 位） */
  uint8_t column_offset;             /* 列偏移量 */
  uint8_t width;                     /* 屏幕宽度 */
  uint8_t height;                    /* 屏幕高度 */
  uint8_t initialized;               /* 初始化标志 */
  uint8_t buffer[CH1116_BUFFER_SIZE]; /* 显存缓冲区（1024 字节） */
} CH1116_HandleTypeDef;

/* =============================================================================
 * 函数声明
 * ============================================================================= */

/* OLED 初始化：发送初始化命令序列 */
HAL_StatusTypeDef CH1116_Init(CH1116_HandleTypeDef *oled,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t address_7bit);

/* 刷新显存：将 buffer 中的内容写入 OLED 显示 */
HAL_StatusTypeDef CH1116_UpdateScreen(CH1116_HandleTypeDef *oled);

/* 设置对比度（0~255） */
HAL_StatusTypeDef CH1116_SetContrast(CH1116_HandleTypeDef *oled, uint8_t contrast);

/* 控制显示开关（亮/灭） */
HAL_StatusTypeDef CH1116_SetDisplayOn(CH1116_HandleTypeDef *oled, bool on);

/* 清空显存缓冲区（全黑） */
void CH1116_Clear(CH1116_HandleTypeDef *oled);

/* 填充显存缓冲区（全黑或全白） */
void CH1116_Fill(CH1116_HandleTypeDef *oled, CH1116_Color_t color);

/* 在缓冲区中设置单个像素 */
void CH1116_SetPixel(CH1116_HandleTypeDef *oled, uint8_t x, uint8_t y, CH1116_Color_t color);

/* 在缓冲区中绘制 ASCII 字符（6×8 点阵） */
void CH1116_DrawChar(CH1116_HandleTypeDef *oled, uint8_t x, uint8_t y, char ch, CH1116_Color_t color);

/* 在缓冲区中绘制 ASCII 字符串 */
void CH1116_DrawString(CH1116_HandleTypeDef *oled, uint8_t x, uint8_t y, const char *text, CH1116_Color_t color);

/* 在缓冲区中绘制位图（页模式编码） */
void CH1116_DrawBitmap(CH1116_HandleTypeDef *oled,
                       uint8_t x,
                       uint8_t y,
                       uint8_t width,
                       uint8_t height,
                       const uint8_t *bitmap,
                       CH1116_Color_t color);

#ifdef __cplusplus
}
#endif

#endif /* CH1116_H */
