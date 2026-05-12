/*
 * lcd.h — 16x2 LCD driver (4-bit mode)
 * Interface: PD0=RS, PD1=EN, PD4-PD7=D4-D7
 */
#ifndef LCD_H
#define LCD_H

#include <avr/io.h>
#include <util/delay.h>
#include <string.h>

/* Port and pin definitions */
#define LCD_PORT  PORTD
#define LCD_DDR   DDRD
#define LCD_RS    PD0
#define LCD_EN    PD1
#define LCD_D4    PD4
#define LCD_D5    PD5
#define LCD_D6    PD6
#define LCD_D7    PD7

/* ---- Low-level pulse ---- */
static inline void lcd_pulse_enable(void)
{
    LCD_PORT |=  (1<<LCD_EN);
    _delay_us(1);
    LCD_PORT &= ~(1<<LCD_EN);
    _delay_us(50);
}

/* ---- Send 4-bit nibble ---- */
static inline void lcd_send_nibble(uint8_t nibble)
{
    /* Clear data lines */
    LCD_PORT &= ~((1<<LCD_D4)|(1<<LCD_D5)|(1<<LCD_D6)|(1<<LCD_D7));
    if (nibble & 0x01) LCD_PORT |= (1<<LCD_D4);
    if (nibble & 0x02) LCD_PORT |= (1<<LCD_D5);
    if (nibble & 0x04) LCD_PORT |= (1<<LCD_D6);
    if (nibble & 0x08) LCD_PORT |= (1<<LCD_D7);
    lcd_pulse_enable();
}

/* ---- Send full byte as command or data ---- */
static inline void lcd_send_byte(uint8_t byte, uint8_t is_data)
{
    if (is_data)
        LCD_PORT |=  (1<<LCD_RS);
    else
        LCD_PORT &= ~(1<<LCD_RS);

    lcd_send_nibble(byte >> 4);   /* high nibble first */
    lcd_send_nibble(byte & 0x0F); /* low nibble        */
    _delay_us(100);
}

/* ---- Public API ---- */
static inline void lcd_command(uint8_t cmd)  { lcd_send_byte(cmd, 0); }
static inline void lcd_data(uint8_t data)    { lcd_send_byte(data, 1); }

static inline void lcd_init(void)
{
    LCD_DDR = 0xFF;
    _delay_ms(50);

    /* 4-bit init sequence */
    LCD_PORT &= ~(1<<LCD_RS);
    lcd_send_nibble(0x03); _delay_ms(5);
    lcd_send_nibble(0x03); _delay_us(150);
    lcd_send_nibble(0x03); _delay_us(150);
    lcd_send_nibble(0x02); _delay_us(150);   /* switch to 4-bit */

    lcd_command(0x28);  /* 4-bit, 2-line, 5x8 font  */
    lcd_command(0x0C);  /* display on, cursor off    */
    lcd_command(0x06);  /* entry mode: auto-increment*/
    lcd_command(0x01);  /* clear display             */
    _delay_ms(2);
}

static inline void lcd_clear(void)
{
    lcd_command(0x01);
    _delay_ms(2);
}

static inline void lcd_set_cursor(uint8_t row, uint8_t col)
{
    uint8_t addr = (row == 0) ? (0x80 + col) : (0xC0 + col);
    lcd_command(addr);
}

static inline void lcd_print(const char *str)
{
    while (*str)
        lcd_data((uint8_t)(*str++));
}

#endif /* LCD_H */
