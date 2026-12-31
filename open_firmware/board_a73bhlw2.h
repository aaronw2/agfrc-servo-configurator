/* Wiring of the A73BHLW2 (40 kg BRUSHLESS servo), read out of AGFRC's firmware.
 *
 * REFERENCE ONLY. open_firmware/servo.c drives a brushed H-bridge (see
 * board_v42.h); this is a 3-phase brushless servo and would need different
 * drive code, so this header documents the pinout but is NOT a build target.
 * NOT checked on a board. Same-phase high+low on together shorts the supply.
 *
 * Chip 0201 (EFM8BB1 variant). The V2 firmware pack holds two generations:
 *
 *  --- V32 (851 series, 2024): PWM + direct-port commutation, no ROM table ---
 *    P0.1  high-side gate-driver charge pump
 *    P0.2  position sensor, analog (ADC mux 0x02)
 *    P0.4  signal-wire output / reply driver
 *    P0.5  signal wire, input (INT0, IT01CF = 0x05)
 *    P1.0 / P1.4   phase A (high / low)
 *    P1.1 / P1.5   phase B (high / low)
 *    P1.2 / P1.6   phase C (high / low)    <- all 3 legs used (cf. brushed V42)
 *    P1.3  supply voltage, analog (ADC mux 0x0B)
 *    P1.7  analog, never sampled (unused)
 *    P2.0  status LED
 *    1 PCA PWM channel (XBR1 = 0x01); commutation writes patterns to P1.
 *
 *  --- 850 series (2023): classic trapezoidal 6-step commutation ---
 *    Differs from V32: signal input is P0.4 (IT01CF = 0x04, not P0.5); all 8
 *    P1 pins are push-pull (P1MDOUT = 0xFF, not 0x77); commutation uses the
 *    6-step table rather than computed port patterns; config is the 95-byte
 *    850 map (vs the 43-byte 851 map). Sensors and the charge pump are as above.
 *
 * Commutation style differs between the generations: the 850 uses classic
 * trapezoidal 6-step drive on phase lines P1.3/P1.6/P1.7; the V32 derives the
 * commutation step from the position sensor and selects per-step, per-direction
 * drive patterns on P1.4/P1.5/P1.6 (a smoother, sensor-driven scheme).
 *
 * Same firmware family as SA73BLWP V32. Contrast with the brushed A73CHLW2 V42
 * (board_v42.h): that one uses only P1.0/1/4/5 as a 2-leg H-bridge with 2 PCA
 * channels steered by P1SKIP; this brushless part uses all six P1 outputs.
 */
#define BOARD_NAME            "A73BHLW2 V32 (brushless, reference)"
#define ADC_POSITION          0x02      /* P0.2 */
#define ADC_SUPPLY            0x0B      /* P1.3 */
#define SETUP_IT01CF_V32      0x05      /* INT0 on P0.5 (851/V32) */
#define SETUP_IT01CF_850      0x04      /* INT0 on P0.4 (850) */
#define SETUP_P1MDOUT_V32     0x77      /* 6 phase outputs */
#define SETUP_P1MDOUT_850     0xFF      /* 8 outputs, 6-step table drive */
