#include "lcd_hd44780.h"

static void delay_us(uint32_t us) {
    static uint8_t dwt_init = 0;
    if (!dwt_init) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        dwt_init = 1;
    }
    uint32_t cycles = (SystemCoreClock / 1000000L) * us;
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles) { __NOP(); }
}

static void LCD_PinWrite(GPIO_TypeDef *port, uint16_t pin, uint8_t val) {
    HAL_GPIO_WritePin(port, pin, val ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void LCD_EnablePulse(void) {
    LCD_PinWrite(LCD_E_PORT, LCD_E_PIN, 1);
    delay_us(1);                
    LCD_PinWrite(LCD_E_PORT, LCD_E_PIN, 0);
    delay_us(50);             
}

static void LCD_SendNibble(uint8_t nib) {
    LCD_PinWrite(LCD_D4_PORT, LCD_D4_PIN, (nib >> 0) & 0x1);
    LCD_PinWrite(LCD_D5_PORT, LCD_D5_PIN, (nib >> 1) & 0x1);
    LCD_PinWrite(LCD_D6_PORT, LCD_D6_PIN, (nib >> 2) & 0x1);
    LCD_PinWrite(LCD_D7_PORT, LCD_D7_PIN, (nib >> 3) & 0x1);
    LCD_EnablePulse();
}

static void LCD_SendByte(uint8_t data, uint8_t rs) {
    LCD_PinWrite(LCD_RS_PORT, LCD_RS_PIN, rs);
    LCD_SendNibble((data >> 4) & 0x0F);
    LCD_SendNibble(data & 0x0F);
}

static void LCD_Command(uint8_t cmd) {
    LCD_SendByte(cmd, 0);
    if (cmd == LCD_CMD_CLEAR || cmd == LCD_CMD_HOME) {
        HAL_Delay(2); 
    }
}

void LCD_Init(void) {
    HAL_Delay(40);  

    LCD_PinWrite(LCD_RS_PORT, LCD_RS_PIN, 0);
    LCD_SendNibble(0x03); HAL_Delay(5);
    LCD_SendNibble(0x03); HAL_Delay(5);
    LCD_SendNibble(0x03); HAL_Delay(1);
    LCD_SendNibble(0x02); HAL_Delay(1);

    LCD_Command(LCD_CMD_FUNCTION_SET | /*4bit*/0x00 | LCD_2LINE /*0x08*/);

    LCD_Command(LCD_CMD_DISPLAY_CTRL | LCD_DISPLAY_ON);

    LCD_Command(LCD_CMD_CLEAR);

    LCD_Command(LCD_CMD_ENTRY_MODE | LCD_ENTRY_INC);
}

void LCD_Clear(void) {
    LCD_Command(LCD_CMD_CLEAR);
}

void LCD_Home(void) {
    LCD_Command(LCD_CMD_HOME);
}

void LCD_SetCursor(uint8_t col, uint8_t row) {
    static const uint8_t row_addr[] = {0x00, 0x40, 0x14, 0x54}; 
    if (row >= LCD_ROWS) row = LCD_ROWS - 1;
    LCD_Command(LCD_CMD_SET_DDRAM | (row_addr[row] + col));
}

void LCD_PutChar(char c) {
    LCD_SendByte((uint8_t)c, 1);
}

void LCD_Print(const char *s) {
    while (*s) LCD_PutChar(*s++);
}

void LCD_CreateChar(uint8_t idx, const uint8_t map[8]) {
    idx &= 0x7; 
    LCD_Command(LCD_CMD_SET_CGRAM | (idx << 3));
    for (int i = 0; i < 8; i++) {
        LCD_SendByte(map[i] & 0x1F, 1);
    }
}
