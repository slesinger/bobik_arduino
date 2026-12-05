#ifndef robot_defines_h
#define robot_defines_h

#include <math.h>

#define FPS 20

// Drive commands are a stream: the robot drives only while they keep coming.
// Stop after CMD_MAX_MISSED consecutive messages are missing (half a period of jitter margin).
#define CMD_PERIOD_MS 50UL     // expected period of cmd_vel (20 Hz, same as Nav2 controller_frequency)
#define CMD_MAX_MISSED 2UL
#define CMD_TIMEOUT_MS (CMD_PERIOD_MS * CMD_MAX_MISSED + CMD_PERIOD_MS / 2)

// Caster steering (units: AS5048A, 16384 per revolution = 45.5 per degree)
// A caster that stands still close to its target is left alone (no PWM) instead of humming
// against floor friction with a PWM too low to move it. Released by a new target or if pushed off.
#define ROTATION_HOLD_ERR 70        // about 1.5 deg: closer than this and not moving ...
#define ROTATION_HOLD_FRAMES 4      // ... for this many frames (200 ms) -> hold, PWM 0
#define ROTATION_RELEASE_ERR 140    // about 3 deg: error that ends the hold

// Wheel speed regulation (units: encoder ticks, 50 ms frames)
#define DRIVE_DEBT_MAX_M 0.03          // max missed distance per wheel that is caught up [m]
#define DRIVE_KP 2.0                   // PWM per tick/frame of speed error
#define DRIVE_KI 3.0                   // PWM per tick of missed distance
#define DRIVE_KB 0.15                  // slow load compensation: PWM per frame per tick of missed distance
#define DRIVE_BIAS_MAX 100.0           // [PWM]
#define DRIVE_OVERSPEED 1.25           // while catching up, do not push above this multiple of the setpoint
#define DRIVE_KICK_FRAMES 2            // after this many frames without a tick ...
#define DRIVE_KICK_MIN_TICKS 5.0       // ... while being this many ticks behind, apply start_pwm
#define DRIVE_KICK_STEP 5              // and raise it by this much per further frame
#define DRIVE_STALL_FRAMES 10          // 0.5 s without a tick ...
#define DRIVE_STALL_MIN_TICKS 5.0      // ... while at least this many were expected = fault
#define DRIVE_START_STEP 0.2           // common start ramp per frame (full speed after 5 frames)
#define DRIVE_SLOWDOWN 0.95            // common slow down per frame while a wheel cannot keep up
#define DRIVE_SPEEDUP 0.02             // common recovery per frame
#define DRIVE_SCALE_MIN 0.3

// Operating mode, stored in EEPROM so it survives power cycles.
// Operations (default, also for a blank EEPROM): lidar spins. Development: lidar stopped to keep the bench quiet.
#define MODE_EEPROM_ADDR 0
#define MODE_DEVELOPMENT_MAGIC 0xD5

// Base
#define LEN_AB 0.457 // distance between twa caster axis
#define LEN_AB_HALF LEN_AB / 2.0
#define LEN_Cc LEN_AB * 1.732051 / 2.0 // height of same-side triangle, distance between point C and center of line c (AB)
#define LEN_SC 2.0 / 3.0 * LEN_Cc  //distance between robot center (S - stred) and rear caster axis C
#define LEN_Sc 1.0 / 3.0 * LEN_Cc  //distance between robot center (S - stred) and center of line c (AB)
#define POS_A_x LEN_Sc
#define POS_A_y -LEN_AB_HALF
#define POS_B_x LEN_Sc
#define POS_B_y LEN_AB_HALF
#define POS_C_x -LEN_SC
#define POS_C_y 0.0
#define DEG_A M_PI / 3.0
#define DEG_B M_PI / -3.0
#define DEG_C M_PI

#define CASTER_RAD2UNITS -8192.0 / M_PI
#define CASTER_UNITS2RAD M_PI / -8192.0
#define STOP_DUE_ROTATION_DIFF 0.5   // [rad]   >28deg difference in rotation requires to stop driving and wait for rotation to complete
#define CASTER_DRIVE_MIN_SPEED 0.03
#define CASTER_DRIVE_MAX_SPEED 0.4
#define CASTER_METERS2TICKS (2*120) / (0.123 * M_PI)   // (falling + raising edge) * 120 holes / (D * PI)
#define CASTER_TICKS2METERS (0.123 * M_PI) / (2*120)

#endif
