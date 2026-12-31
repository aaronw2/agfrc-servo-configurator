/* Behaviour. There are no settings in flash yet: change these and rebuild. */
#define LOST_COAST    0             /* motor off, turns freely */
#define LOST_BRAKE    1             /* what AGFRC calls "Release" */
#define LOST_KEEP     2
#define LOST_NEUTRAL  3
#ifndef ON_LOST_SIGNAL
#define ON_LOST_SIGNAL   LOST_COAST
#endif

#define PULSE_MIN_US     500
#define PULSE_MAX_US     2500
#define LOST_AFTER_MS    66         /* as AGFRC's 851 firmware */

/* PLACEHOLDERS: the sensor's real range and direction must be measured. */
#define SENSOR_MID       32768L     /* reading at 1500 us, full scale 65535 */
#define SENSOR_PER_US    16         /* change in the reading per us of pulse */
#ifndef MOTOR_REVERSED
#define MOTOR_REVERSED   0          /* 1 if "forward" lowers the reading */
#endif

#define DEAD_BAND        64         /* sensor counts */
#define GAIN_SHIFT       4          /* power = error >> 4 */
#define DAMPING          2          /* times the movement per ms */
#define POWER_MIN        12         /* of 255, to overcome friction */
#define POWER_MAX        230

/* Overload: still pushing hard without moving. Time in ms, then power limit. */
#define STALL_POWER      100
#define STALL_MOVE       256        /* movement that counts as not stalled */
#define STALL_1_MS       1200
#define STALL_1_POWER    120
#define STALL_2_MS       3000
#define STALL_2_POWER    60

/* Moving away from the target under power: wrong motor or sensor direction. */
#define RUNAWAY_DISTANCE 4096
