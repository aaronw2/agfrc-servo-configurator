/* Wiring of the A73CHLW2 V42 (851 series), read out of AGFRC's firmware.
 *
 * NOT CHECKED ON A BOARD, and NOT known to match the 2022 A73CHLW2 (850 series,
 * ID 03 01 01 11), whose wiring is unknown. With a wrong pin the motor transistors
 * can short the supply. For another board, copy this file and change it.
 *
 *   P0.1  high-side gate-driver charge pump (toggled in a tight loop)
 *   P0.2  position sensor, analog (ADC mux 0x02)
 *   P0.5  signal wire, input (INT0)
 *   P0.4  signal wire, output (unused)
 *   P1.0  bridge leg A, high side (PWM, steered in)
 *   P1.1  bridge leg B, high side (PWM, steered in)
 *   P1.3  supply voltage, analog (ADC mux 0x0B)   -- NOT motor current
 *   P1.4  bridge leg A, low side (held / brake)
 *   P1.5  bridge leg B, low side (held / brake)
 *   P2.0  high at boot, toggled a few times -- probably a status LED
 *
 * Brushed H-bridge: forward drives leg A, reverse drives leg B; P1 = 0x30 (both
 * low sides) brakes, P1 = 0x00 coasts. P1.0 with P1.4, or P1.1 with P1.5, shorts
 * the supply -- those same-leg pairs must never be on together; all are active
 * high. The firmware reads NO motor current (ADC mux is only ever 0x02 or 0x0B,
 * and no comparator is set up); overload must be stall/time-based. P1.2, P1.6
 * are configured push-pull but never driven, and P1.7 is analog but never
 * sampled -- all unused/reserved.
 */
#define BOARD_NAME        "A73CHLW2 V42"
#define PIN_SWITCH_A      0x01       /* P1.0, leg A high side */
#define PIN_SWITCH_B      0x02       /* P1.1, leg B high side */
#define PIN_HOLD_A        0x10       /* P1.4, leg A low side  */
#define PIN_HOLD_B        0x20       /* P1.5, leg B low side  */
#define ADC_POSITION      0x02       /* P0.2 */
#define ADC_SUPPLY        0x0B       /* P1.3 (informational; no current channel) */
#define SETUP_P0MDIN      0xFB
#define SETUP_P1MDIN      0x77
#define SETUP_P1MDOUT     0x77
#define SETUP_IT01CF      0x05      /* INT0 on P0.5 */
