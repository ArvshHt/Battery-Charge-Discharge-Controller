#ifndef LCD_HD44780_H
#define LCD_HD44780_H

#include "main.h"
#include <stdint.h>

#define LCD_RS_PORT   GPIOB
#define LCD_RS_PIN    GPIO_PIN_0

#define LCD_E_PORT    GPIOB
#define LCD_E_PIN     GPIO_PIN_1

#define LCD_D4_PORT   GPIOB
#define LCD_D4_PIN    GPIO_PIN_2
#define LCD_D5_PORT   GPIOB
#define LCD_D5_PIN    GPIO_PIN_10
#define LCD_D6_PORT   GPIOB
#define LCD_D6_PIN    GPIO_PIN_12
#define LCD_D7_PORT   GPIOB
#define LCD_D7_PIN    GPIO_PIN_13

#define LCD_COLS 16
#define LCD_ROWS 2

#define LCD_CMD_CLEAR           0x01
#define LCD_CMD_HOME            0x02
#define LCD_CMD_ENTRY_MODE      0x04
#define LCD_CMD_DISPLAY_CTRL    0x08
#define LCD_CMD_SHIFT           0x10
#define LCD_CMD_FUNCTION_SET    0x20
#define LCD_CMD_SET_CGRAM       0x40
#define LCD_CMD_SET_DDRAM       0x80

/* ?????? */
#define LCD_ENTRY_INC           0x02
#define LCD_ENTRY_SHIFT         0x01
#define LCD_DISPLAY_ON          0x04
#define LCD_CURSOR_ON           0x02
#define LCD_BLINK_ON            0x01
#define LCD_8BIT                0x10
#define LCD_2LINE               0x08
#define LCD_5x10DOTS            0x04

void LCD_Init(void);
void LCD_Clear(void);
void LCD_Home(void);
void LCD_SetCursor(uint8_t col, uint8_t row);
void LCD_Print(const char *s);
void LCD_PutChar(char c);
void LCD_CreateChar(uint8_t idx, const uint8_t map[8]);

#endif
