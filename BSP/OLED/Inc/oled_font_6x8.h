/*
 * =============================================================================
 * 文件名  ： oled_font_6x8.h
 * 功 能  ： 6×8 点阵 ASCII 字库接口定义（头文件）
 *
 * 字库格式说明：
 *   oled_font_6x8[char_index][6] —— 每个字符由 6 字节表示
 *   每个字节对应一列（column），共 6 列 = 6 像素宽
 *   每字节的 bit[0]~bit[7] 对应 8 行像素 = 8 像素高
 *
 * 编码方式：列排列（Column-major）
 *   第 0 字节 = 最左列
 *   第 5 字节 = 最右列
 *   bit[0] = 最上行，bit[7] = 最下行
 *
 * 宏定义：
 *   OLED_FONT_6X8_WIDTH  = 6   —— 每个字符占据的像素宽度
 *   OLED_FONT_6X8_HEIGHT = 8   —— 每个字符占据的像素高度
 *   OLED_FONT_6X8_FIRST  = 32  —— 字库起始 ASCII 码（0x20 = 空格）
 *   OLED_FONT_6X8_LAST   = 126 —— 字库结束 ASCII 码（0x7E = ~）
 * =============================================================================
 */

#ifndef OLED_FONT_6X8_H
#define OLED_FONT_6X8_H

#include <stdint.h>

/* 每个字符在屏幕上的宽度（像素），用于计算字符间距和换行 */
#define OLED_FONT_6X8_WIDTH   6U

/* 每个字符在屏幕上的高度（像素） */
#define OLED_FONT_6X8_HEIGHT  8U

/* 字库覆盖的第一个 ASCII 码（0x20 = 空格） */
#define OLED_FONT_6X8_FIRST   32U

/* 字库覆盖的最后一个 ASCII 码（0x7E = 波浪号 ~） */
#define OLED_FONT_6X8_LAST    126U

/*
 * 6×8 点阵字库外部声明
 * 定义见 oled_font_6x8.c
 * 第一维：字符索引 = ASCII 值 - OLED_FONT_6X8_FIRST
 * 第二维：6 字节（每字节一列，共 6 列 = 6 像素宽）
 */
extern const uint8_t oled_font_6x8[][OLED_FONT_6X8_WIDTH];

#endif /* OLED_FONT_6X8_H */
