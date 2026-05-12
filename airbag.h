/*
 * airbag.h — System-wide constants and type definitions
 *            Smart Automotive Airbag Deployment System
 */

#ifndef AIRBAG_H
#define AIRBAG_H

#include <avr/io.h>

/* ============================================================
 *  System timing constants
 * ============================================================ */
#define DEBOUNCE_MS         20      /* button debounce time         */
#define CRASH_PULSE_WINDOW  50      /* ms window for counting pulses*/
#define MIN_CRASH_PULSES    3       /* pulses needed for real crash  */
#define BUZZER_BEEPS_MILD   3       /* beeps for mild crash          */
#define BUZZER_BEEPS_WARN   5       /* beeps for seatbelt warning    */
#define AIRBAG_HOLD_MS      5000    /* buzzer hold after deployment  */

/* ============================================================
 *  System states (for future FSM expansion)
 * ============================================================ */
typedef enum {
    STATE_IDLE       = 0,   /* Normal driving                  */
    STATE_MILD_CRASH = 1,   /* Minor impact detected           */
    STATE_DEPLOYING  = 2,   /* Severe crash — deploying airbag */
    STATE_DEPLOYED   = 3,   /* Airbag out — system locked      */
    STATE_NO_SEATBELT= 4    /* Seatbelt interlock active       */
} SystemState_t;

/* ============================================================
 *  Crash severity levels
 * ============================================================ */
typedef enum {
    CRASH_NONE   = 0,
    CRASH_MILD   = 1,
    CRASH_SEVERE = 2
} CrashLevel_t;

#endif /* AIRBAG_H */
