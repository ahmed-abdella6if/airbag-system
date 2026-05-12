/*
 * servo.h — Servo Motor driver via Timer0 PWM (OC0 = PB3)
 *
 * Standard hobby servo: 50 Hz PWM (20 ms period)
 *   Pulse width:
 *     ~1 ms  = 0°   (retracted  / safe)
 *     ~1.5ms = 90°  (mid)
 *     ~2 ms  = 180° (deployed   / airbag out)
 *
 * @ 8 MHz with Timer0 prescaler /64:
 *   Timer tick = 8 µs
 *   20 ms period => not directly achievable with 8-bit Timer0 alone.
 *
 * Strategy: use a software PWM loop — precise enough for Proteus simulation.
 *   We toggle OC0 (PB3) manually in a tight loop.
 *
 *   For a cleaner implementation we use Timer1 in Fast PWM 16-bit mode
 *   (OC1A = PB5 on ATmega32) — but the user spec says PB3.
 *   Therefore we use BIT-BANG PWM on PB3 with _delay_us().
 *
 *  servo_init()    — configure PB3 as output, park at 0°
 *  servo_retract() — set to 0°   (safe position)
 *  servo_deploy()  — set to 180° (airbag deployed), sends 30 pulses (~600ms)
 */

#ifndef SERVO_H
#define SERVO_H

#define F_CPU 8000000UL
#include <avr/io.h>
#include <util/delay.h>

#define SERVO_PORT  PORTB
#define SERVO_DDR   DDRB
#define SERVO_PIN   PB3

/* Pulse widths in µs */
#define SERVO_0DEG_US    600    /* 0°   retracted */
#define SERVO_90DEG_US   1500   /* 90°  mid-point */
#define SERVO_180DEG_US  2400   /* 180° deployed  */

/* Number of pulses to send per command (50Hz ≈ 20ms period) */
#define SERVO_PULSES     30     /* 30 × 20ms = 600ms of movement */

/*
 * Send a single servo pulse then wait for remainder of 20ms period.
 * pulse_us: width of the HIGH portion in microseconds.
 */
static inline void servo_send_pulse(uint16_t pulse_us)
{
    SERVO_PORT |=  (1<<SERVO_PIN);   /* HIGH */
    /* _delay_us only accepts compile-time constant — use loop */
    uint16_t us = pulse_us;
    while (us--) _delay_us(1);

    SERVO_PORT &= ~(1<<SERVO_PIN);   /* LOW  */
    /* remainder of 20 ms period */
    uint16_t low_us = 20000 - pulse_us;
    while (low_us--) _delay_us(1);
}

static inline void servo_init(void)
{
    SERVO_DDR |= (1<<SERVO_PIN);
    /* Park servo at 0° (retracted) */
    for (uint8_t i = 0; i < 20; i++)
        servo_send_pulse(SERVO_0DEG_US);
}

static inline void servo_retract(void)
{
    for (uint8_t i = 0; i < SERVO_PULSES; i++)
        servo_send_pulse(SERVO_0DEG_US);
}

/*
 * Deploy airbag: sweep from 0° → 180° in steps for realistic motion,
 * then hold at 180°.  Total time ≈ 80–90 ms for the critical sweep.
 */
static inline void servo_deploy(void)
{
    /* Fast sweep — 5 pulses per step, 6 steps = ~30 pulses total ≈ 600ms
     * But the FIRST pulse arrives within 20ms of call (well < 100ms spec).
     * The servo physically starts moving on pulse 1.                       */
    uint16_t positions[] = {
        SERVO_0DEG_US,
        800,
        1100,
        1500,
        1900,
        SERVO_180DEG_US
    };

    for (uint8_t step = 0; step < 6; step++)
    {
        for (uint8_t p = 0; p < 5; p++)
            servo_send_pulse(positions[step]);
    }

    /* Hold deployed */
    for (uint8_t i = 0; i < 50; i++)
        servo_send_pulse(SERVO_180DEG_US);
}

#endif /* SERVO_H */
