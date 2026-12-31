/* Clean servo firmware for the EFM8BB1. Written from scratch, no AGFRC code.
 *
 * EXPERIMENTAL, tested in an emulator only. Never flash this to a servo.
 */
#include <stdint.h>
#include <EFM8BB1.h>
#include "board_v42.h"
#include "config.h"

#define ALL_SWITCHED   0x7F         /* P1SKIP: PWM reaches no pin */
#define HOLD_BOTH      (PIN_HOLD_A | PIN_HOLD_B)
#define TICKS(us)      ((uint16_t)((us) * 49L / 8))     /* timer 0 runs at 6.125 MHz */
#define TIMER3_1MS     (65536 - 2042)                   /* 24.5 MHz / 12 */

enum { COAST, BRAKE, FORWARD, BACKWARD };

static volatile uint16_t pulse;     /* last pulse in timer ticks */
static volatile __bit pulse_ready;

static uint8_t bridge = 0xFF;       /* what the bridge is doing, FF = not set yet */
static __bit fault;

void on_pulse_end(void) __interrupt(0)
{
    TR0 = 0;
    if (!TF0) {
        pulse = (uint16_t)TH0 << 8 | TL0;
        pulse_ready = 1;
    }
    TF0 = 0;
    TH0 = 0;
    TL0 = 0;
    TR0 = 1;
}

/* Only one transistor is switched for speed and the one opposite it stays off, so
 * no timing error can short the supply. Every change goes through "all off". */
static void set_bridge(uint8_t mode, uint8_t power)
{
    uint8_t n;

    if (mode != bridge) {
        P1SKIP = ALL_SWITCHED;
        P1 = 0;
        for (n = 200; n; n--)       /* about 25 us for the transistors to turn off */
            ;
    }
    PCA0CPH0 = 255 - power;
    if (mode == bridge)
        return;
    bridge = mode;
    if (mode == BRAKE) {
        P1 = HOLD_BOTH;
    } else if (mode == FORWARD) {
        P1 = PIN_HOLD_B;
        P1SKIP = ALL_SWITCHED & ~PIN_SWITCH_A;
    } else if (mode == BACKWARD) {
        P1 = PIN_HOLD_A;
        P1SKIP = ALL_SWITCHED & ~PIN_SWITCH_B;
    }
}

static uint16_t read_position(void)
{
    ADC0MX = ADC_POSITION;
    ADINT = 0;
    ADBUSY = 1;
    while (!ADINT)
        ;
    return (uint16_t)ADC0H << 8 | ADC0L;
}

static uint16_t pulse_to_position(uint16_t ticks)
{
    return SENSOR_MID + ((int32_t)ticks - TICKS(1500)) * (SENSOR_PER_US * 8) / 49;
}

static void init(void)
{
    VDM0CN = 0x80;                  /* reset when the supply is too low */
    RSTSRC = 0x06;
    CLKSEL = 0x00;                  /* 24.5 MHz */

    P0MDIN = SETUP_P0MDIN;
    P0MDOUT = 0x00;
    P0SKIP = 0xFF;
    P0 = 0xFF;
    P1 = 0;                         /* motor off before the pins become outputs */
    P1SKIP = ALL_SWITCHED;
    P1MDIN = SETUP_P1MDIN;
    P1MDOUT = SETUP_P1MDOUT;
    XBR0 = 0x00;
    XBR1 = 0x01;                    /* CEX0 */
    XBR2 = 0x40;                    /* outputs on */

    CKCON0 = 0x01;                  /* timer 0: clock / 4 */
    TMOD = 0x09;                    /* timer 0 counts while the signal is high */
    IT01CF = SETUP_IT01CF;
    TCON = 0x01;                    /* interrupt when the pulse ends */

    TMR3RLL = TIMER3_1MS & 0xFF;
    TMR3RLH = TIMER3_1MS >> 8;
    TMR3L = 0xFF;
    TMR3H = 0xFF;
    TMR3CN0 = 0x04;

    PCA0MD = 0x08;                  /* PWM: 24.5 MHz / 256 = 95.7 kHz, on one pin */
    PCA0PWM = 0x00;
    PCA0CENT = 0x00;
    PCA0POL = 0x00;
    PCA0CPH0 = 0xFF;
    PCA0CPM0 = 0x42;
    PCA0CN0 = 0x40;

    REF0CN = 0x08;                  /* sensor measured against the supply */
    ADC0CF = 0x1B;
    ADC0AC = 0xC5;                  /* add up samples, full scale about 65535 */
    ADC0PWR = 0x45;
    ADC0TK = 0x1E;
    ADC0CN1 = 0x01;
    ADC0CN0 = 0xC0;

    TR0 = 1;
    IE = 0x81;
}

void main(void)
{
    uint16_t target = 0, position, last, best = 0, stall_from = 0, stall_ms = 0, now;
    uint8_t quiet_ms = 0, limit;
    __bit have_target = 0, lost = 0;
    int32_t error, power;

    init();
    set_bridge(COAST, 0);
    last = read_position();

    for (;;) {
        while (!(TMR3CN0 & 0x80))
            ;
        TMR3CN0 = 0x04;
        WDTCN = 0xA5;               /* starts and feeds the watchdog */

        position = read_position();

        if (pulse_ready) {
            EX0 = 0;
            now = pulse;
            pulse_ready = 0;
            EX0 = 1;
            if (now >= TICKS(PULSE_MIN_US) && now <= TICKS(PULSE_MAX_US)) {
                now = pulse_to_position(now);
                if (!have_target || lost || now != target)
                    best = 0xFFFF;
                target = now;
                have_target = 1;
                lost = 0;
                quiet_ms = 0;
            }
        }
        if (quiet_ms < LOST_AFTER_MS) {
            quiet_ms++;
        } else if (!lost) {
            lost = 1;
#if ON_LOST_SIGNAL == LOST_NEUTRAL
            target = SENSOR_MID;
            best = 0xFFFF;
#endif
        }

        if (!have_target || fault) {
            now = position > last ? position - last : last - position;
            set_bridge(fault && now > 8 ? BRAKE : COAST, 0);    /* stop, then let go */
            last = position;
            continue;
        }
#if ON_LOST_SIGNAL == LOST_COAST || ON_LOST_SIGNAL == LOST_BRAKE
        if (lost) {
            set_bridge(ON_LOST_SIGNAL == LOST_COAST ? COAST : BRAKE, 0);
            last = position;
            stall_ms = 0;
            continue;
        }
#endif

        error = (int32_t)target - position;
        now = error < 0 ? -error : error;           /* distance */

        if (now < best)
            best = now;
        else if (now - best > RUNAWAY_DISTANCE && bridge >= FORWARD) {
            fault = 1;                              /* until the power is cycled */
            continue;
        }

        if (now <= DEAD_BAND) {
            set_bridge(BRAKE, 0);
            stall_ms = 0;
            last = position;
            continue;
        }

        power = (error >> GAIN_SHIFT) - ((int32_t)position - last) * DAMPING;
        last = position;
        if (error > 0)
            power += POWER_MIN;
        else
            power -= POWER_MIN;

        now = position > stall_from ? position - stall_from : stall_from - position;
        if (now > STALL_MOVE || (power < STALL_POWER && power > -STALL_POWER && !stall_ms)) {
            stall_from = position;
            stall_ms = 0;
        } else if (stall_ms < STALL_2_MS) {
            stall_ms++;
        }
        limit = stall_ms >= STALL_2_MS ? STALL_2_POWER :
                stall_ms >= STALL_1_MS ? STALL_1_POWER : POWER_MAX;

        if (power >= 0) {
            set_bridge(MOTOR_REVERSED ? BACKWARD : FORWARD, power > limit ? limit : (uint8_t)power);
        } else {
            power = -power;
            set_bridge(MOTOR_REVERSED ? FORWARD : BACKWARD, power > limit ? limit : (uint8_t)power);
        }
    }
}

/* Runs before variables are set up: stop the watchdog and the motor first. */
unsigned char __sdcc_external_startup(void)
{
    WDTCN = 0xDE;
    WDTCN = 0xAD;
    P1 = 0;
    return 0;
}
