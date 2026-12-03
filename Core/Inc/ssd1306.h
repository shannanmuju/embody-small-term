#ifndef SSD1306_H
#define SSD1306_H

#include "main.h"

/* SSD1306 128x64 OLED, shared hardware I2C3 bus on PA8/PC9. */

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowString(uint8_t x, uint8_t page, const char *str);
/* Replace a complete 128-column page, clearing any previous trailing text. */
void OLED_ShowLine(uint8_t page, const char *str);
uint8_t OLED_IsOnline(void);

#endif /* SSD1306_H */
