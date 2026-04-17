#ifndef OLED_H
#define OLED_H

#include "main.h"
#include <stdint.h>

void OLED_Init(void);
void OLED_Init_NoRTOS(void);
void OLED_Clear(void);
void OLED_ShowString(uint8_t x, uint8_t row, const char *str);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t on);
void OLED_DrawLine(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1);
void OLED_ClearFB(void);
void OLED_Flush(void);

#endif
