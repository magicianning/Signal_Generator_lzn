#ifndef __OLED_H__
#define __OLED_H__

#include "stm32f1xx_hal.h"

extern I2C_HandleTypeDef hi2c1;

void OLED_Init(void);
void OLED_Clear(void);
void OLED_FillScreen(uint8_t pattern);

/* 字符显示
 *   x   : 起始列像素 0-127
 *   row : 字符行号 0-3 （字符高 16 像素，每行占 2 个 page）
 */
void OLED_ShowChar(uint8_t x, uint8_t row, char ch);
void OLED_ShowString(uint8_t x, uint8_t row, const char *str);

/* 显示一个 16×16 汉字（按字库索引）
 *   x   : 起始列像素 0-112（汉字宽 16 像素）
 *   row : 字符行号 0-3
 *   idx : 字库索引（用 OLED_CN_* 宏，见下）
 */
void OLED_ShowChinese(uint8_t x, uint8_t row, uint8_t idx);

/* 16x16 汉字字库索引 — 顺序与 oled.c 中的 font_16x16 数组对应 */

/* 南开大学（电光学院 3 字"电光院"待补） */
#define OLED_CN_NAN     0   /* 南 */
#define OLED_CN_KAI     1   /* 开 */
#define OLED_CN_DA      2   /* 大 */
#define OLED_CN_XUE     3   /* 学 */

/* 三个作者名字 */
#define OLED_CN_LI      4   /* 李 */
#define OLED_CN_ZI      5   /* 子 */
#define OLED_CN_NING    6   /* 宁 */
#define OLED_CN_MA      7   /* 马 */
#define OLED_CN_RUI     8   /* 睿 */
#define OLED_CN_JIE     9   /* 杰 */
#define OLED_CN_HOU     10  /* 侯 */
#define OLED_CN_JIA     11  /* 佳 */
#define OLED_CN_QI      12  /* 圻 */

/* 测量界面标签 */
#define OLED_CN_ZHI     13  /* 直 */
#define OLED_CN_LIU     14  /* 流 */
#define OLED_CN_FENG    15  /* 峰 */
#define OLED_CN_VAL     16  /* 值 */
#define OLED_CN_PIN     17  /* 频 */
#define OLED_CN_LV      18  /* 率 */
#define OLED_CN_AN      19  /* 按 */
#define OLED_CN_JIAN    20  /* 键 */

/* 作品名 */
#define OLED_CN_XIN     21  /* 信 */
#define OLED_CN_HAO     22  /* 号 */
#define OLED_CN_FA      23  /* 发 */
#define OLED_CN_SHENG   24  /* 生 */
#define OLED_CN_QI2     25  /* 器（与圻同音区分） */

/* 进入测量 */
#define OLED_CN_JIN     26  /* 进 */
#define OLED_CN_RU      27  /* 入 */
#define OLED_CN_CE      28  /* 测 */
#define OLED_CN_LIANG   29  /* 量 */

/* 显示无符号整数（高位补零，固定长度） */
void OLED_ShowNum(uint8_t x, uint8_t row, uint32_t num, uint8_t len);

/* 显示浮点数（1位整数 + 小数点 + decLen位小数） */
void OLED_ShowFloat(uint8_t x, uint8_t row, float num, uint8_t intLen, uint8_t decLen);

#endif
