/*
 * ============================================================
 *  Smart Automotive Airbag Deployment System
 *  Target: ATmega32 @ 8MHz
 *  Compiler: Microchip Studio (AVR-GCC)
 *  Author:  Embedded Systems Project
 * ============================================================
 *
 *  PIN MAPPING SUMMARY
 *  -------------------
 *  LCD (4-bit mode):
 *    RS  -> PD0
 *    EN  -> PD1
 *    D4  -> PD4
 *    D5  -> PD5
 *    D6  -> PD6
 *    D7  -> PD7
 *
 *  INPUTS:
 *    Collision Button (primary)  -> PB0 (INT0 capable via software poll)
 *    Seatbelt Switch             -> PB1
 *    Mild-crash Button           -> PB2
 *
 *  OUTPUTS:
 *    Servo Motor (PWM)           -> PB3 (OC0)
 *    Buzzer                      -> PC0
 *    LED Green  (Driving Safe)   -> PC1
 *    LED Yellow (Warning)        -> PC2
 *    LED Red    (Airbag)         -> PC3
 *
 *  INTERRUPT:
 *    INT0 (PD2) -> Severe Crash interrupt line
 *      (wire collision button ALSO to PD2 for interrupt path)
 */

#define F_CPU 8000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <string.h>

#include "lcd.h"
#include "servo.h"
#include "airbag.h"

/* ============================================================
 *  Global state flags (volatile = modified in ISR)
 * ============================================================ */
volatile uint8_t g_crash_detected   = 0;   /* set by INT0 ISR        */
volatile uint8_t g_crash_count      = 0;   /* debounce pulse counter  */
volatile uint8_t g_airbag_deployed  = 0;   /* latching flag           */
volatile uint8_t g_mild_flag        = 0;   /* mild crash flag         */


/* ============================================================
 *  INT0 Interrupt Service Routine
 *  Fires on FALLING edge of PD2 (severe collision signal)
 * ============================================================ */
volatile uint8_t g_crash_detected = 0;
volatile uint8_t g_crash_count    = 0;

/* NEW: timer variables */
volatile uint16_t g_timer_ms = 0;
volatile uint8_t g_crash_timer_active = 0;


volatile uint8_t g_crash_detected = 0;
volatile uint8_t g_crash_count    = 0;

/* NEW: timer variables */
volatile uint16_t g_timer_ms = 0;
volatile uint8_t g_crash_timer_active = 0;


ISR(INT0_vect)
{
    /* Count pulses within rapid succession (debounce / false-positive guard) */
    g_crash_count++;

    /* Require at least 3 rapid pulses before treating as real crash */
    if (g_crash_count >= 3)
    {
        g_crash_detected = 1;
        g_crash_count    = 0;   /* reset for next event */
    }

    /* NEW: start 3-second timer window */
    g_crash_timer_active = 1;
    g_timer_ms = 0;
}


/* NEW: Timer ISR (configure it to 1ms tick) */
ISR(TIMER0_COMP_vect)
{
    if (g_crash_timer_active)
    {
        g_timer_ms++;

        if (g_timer_ms >= 3000)   /* 3 seconds */
        {
            /* finalize crash detection after 3 seconds window */
            if (g_crash_count >= 3)
            {
                g_crash_detected = 1;
            }

            /* reset everything */
            g_crash_count = 0;
            g_crash_timer_active = 0;
            g_timer_ms = 0;
        }
    }
}

/* NEW: Timer ISR (configure it to 1ms tick) */
ISR(TIMER0_COMP_vect)
{
    if (g_crash_timer_active)
    {
        g_timer_ms++;

        if (g_timer_ms >= 3000)   /* 3 seconds */
        {
            /* finalize crash detection after 3 seconds window */
            if (g_crash_count >= 3)
            {
                g_crash_detected = 1;
            }

            /* reset everything */
            g_crash_count = 0;
            g_crash_timer_active = 0;
            g_timer_ms = 0;
        }
    }
}

/* ============================================================
 *  Hardware initialisation
 * ============================================================ */
static void hardware_init(void)
{
    /* --- Port directions ----------------------------------- */

    /* LCD data bus on PD4-PD7, control on PD0-PD1 */
    DDRD  = 0xFF;   /* all PD outputs */
    PORTD = 0x00;

    /* PC0-PC3: outputs (Buzzer, LEDs) */
    DDRC  |= (1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3);
    PORTC &= ~((1<<PC0)|(1<<PC1)|(1<<PC2)|(1<<PC3));

    /* PB0 (collision poll), PB1 (seatbelt), PB2 (mild crash): inputs with pull-up */
    DDRB  &= ~((1<<PB0)|(1<<PB1)|(1<<PB2));
    PORTB |=  (1<<PB0)|(1<<PB1)|(1<<PB2);

    /* PB3 (OC0 servo PWM): output */
    DDRB  |= (1<<PB3);

    /* PD2 = INT0 input with pull-up */
    DDRD  &= ~(1<<PD2);
    PORTD |=  (1<<PD2);

    /* --- External Interrupt INT0 (PD2) falling edge ------- */
    MCUCR |=  (1<<ISC01);   /* falling edge triggers INT0    */
    MCUCR &= ~(1<<ISC00);
    GICR  |=  (1<<INT0);    /* enable INT0                   */

    /* --- Timer1 CTC mode, ~50 ms period @ 8 MHz, /1024 --- */
    /* Period = (OCR1A+1) * 1024 / 8000000
       OCR1A = 390 -> ~50 ms                                 */
    TCCR1B |= (1<<WGM12);              /* CTC mode            */
    OCR1A   = 390;
    TIMSK  |= (1<<OCIE1A);             /* enable compare ISR  */
    TCCR1B |= (1<<CS12)|(1<<CS10);    /* prescaler /1024      */

    sei();   /* global interrupt enable */
}

/* ============================================================
 *  LED helpers
 * ============================================================ */
#define LED_GREEN_ON()   (PORTC |=  (1<<PC1))
#define LED_GREEN_OFF()  (PORTC &= ~(1<<PC1))
#define LED_YELLOW_ON()  (PORTC |=  (1<<PC2))
#define LED_YELLOW_OFF() (PORTC &= ~(1<<PC2))
#define LED_RED_ON()     (PORTC |=  (1<<PC3))
#define LED_RED_OFF()    (PORTC &= ~(1<<PC3))
#define ALL_LEDS_OFF()   (PORTC &= ~((1<<PC1)|(1<<PC2)|(1<<PC3)))

/* ============================================================
 *  Buzzer helpers
 * ============================================================ */
static void buzzer_beep(uint8_t times, uint16_t on_ms, uint16_t off_ms)
{
    for (uint8_t i = 0; i < times; i++)
    {
        PORTC |=  (1<<PC0);
        for (uint16_t d = 0; d < on_ms;  d++) _delay_ms(1);
        PORTC &= ~(1<<PC0);
        for (uint16_t d = 0; d < off_ms; d++) _delay_ms(1);
    }
}

static void buzzer_continuous(void) { PORTC |=  (1<<PC0); }
static void buzzer_off(void)        { PORTC &= ~(1<<PC0); }

/* ============================================================
 *  Seatbelt check
 *  Returns 1 if seatbelt is fastened (PB1 LOW = switch closed)
 * ============================================================ */
static uint8_t seatbelt_is_on(void)
{
    return (!(PINB & (1<<PB1)));   /* active-low switch */
}

/* ============================================================
 *  Mild crash handler  (software-polled PB2)
 * ============================================================ */
static void handle_mild_crash(void)
{
    ALL_LEDS_OFF();
    LED_YELLOW_ON();

    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("!! Minor Impact !!");
    lcd_set_cursor(1, 0);
    lcd_print("No Deployment");

    buzzer_beep(3, 150, 150);   /* 3 short beeps */

    _delay_ms(3000);

    /* Return to safe state */
    LED_YELLOW_OFF();
    LED_GREEN_ON();
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("  Driving Safe  ");
}

/* ============================================================
 *  Severe crash handler — must be <100 ms from detection
 * ============================================================ */
static void handle_severe_crash(void)
{
    if (g_airbag_deployed) return;   /* already deployed, ignore */

    /* --- Seatbelt interlock -------------------------------- */
    if (!seatbelt_is_on())
    {
        ALL_LEDS_OFF();
        LED_YELLOW_ON();

        lcd_clear();
        lcd_set_cursor(0, 0);
        lcd_print(" SEATBELT OFF!! ");
        lcd_set_cursor(1, 0);
        lcd_print("Airbag Blocked  ");

        buzzer_beep(5, 100, 100);
        _delay_ms(2000);

        LED_YELLOW_OFF();
        LED_GREEN_ON();
        lcd_clear();
        lcd_set_cursor(0, 0);
        lcd_print("  Driving Safe  ");
        return;
    }

    /* --- Deploy airbag ------------------------------------- */
    g_airbag_deployed = 1;

    ALL_LEDS_OFF();
    LED_RED_ON();

    /* LCD — collision detected (first 50ms) */
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("Collision Detect");
    lcd_set_cursor(1, 0);
    lcd_print("  DEPLOYING...  ");

    buzzer_continuous();

    /* Servo deploy (< 100 ms from this point)              */
    servo_deploy();   /* rotates servo to 90 deg = deployed */

    /* Update LCD to final state */
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print(" AIRBAG DEPLOYED");
    lcd_set_cursor(1, 0);
    lcd_print("  CALL FOR HELP ");

    /* Buzzer stays on for 5 seconds */
    _delay_ms(5000);
    buzzer_off();

    /* System latches — operator must reset MCU */
}

/* ============================================================
 *  System reset to safe/idle state
 * ============================================================ */
static void system_reset_display(void)
{
    ALL_LEDS_OFF();
    LED_GREEN_ON();
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print("  Driving Safe  ");
    lcd_set_cursor(1, 1);
    lcd_print("System Ready");
}

/* ============================================================
 *  M A I N
 * ============================================================ */
int main(void)
{
    hardware_init();
    lcd_init();
    servo_init();

    system_reset_display();

    while (1)
    {
        /* ---- Check seatbelt status continuously ---------- */
        if (!seatbelt_is_on() && !g_airbag_deployed)
        {
            LED_GREEN_OFF();
            LED_YELLOW_ON();
            lcd_set_cursor(1, 0);
            lcd_print(" Seatbelt OFF!  ");
        }
        else if (!g_airbag_deployed)
        {
            LED_YELLOW_OFF();
            LED_GREEN_ON();
            lcd_set_cursor(1, 0);
            lcd_print("System Ready    ");
        }

        /* ---- Severe crash flag set by INT0 ISR ----------- */
        if (g_crash_detected)
        {
            g_crash_detected = 0;
            handle_severe_crash();
        }

        /* ---- Mild crash: poll PB2 (active-low) ----------- */
        if (!(PINB & (1<<PB2)) && !g_airbag_deployed)
        {
            _delay_ms(20);  /* software debounce */
            if (!(PINB & (1<<PB2)))
            {
                handle_mild_crash();
            }
        }

        _delay_ms(10);  /* main loop tick */
    }
}
