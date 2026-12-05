#ifndef caster_h
#define caster_h

#include <AS5048A.h> //absolute rotation encoder
#include "robot_config_types.h"
#include "robot_defines.h"

class Caster // : public Component
{
public:
    Caster(Caster_t caster_cfg);

    /**
     * @brief Get the current rotation in units (-8191; 8191)
     *
     * @return int16_t
     */
    int16_t getRotation();

    /**
     * @brief Set the Rotation Target value
     *
     * @param rotation_units value from -8191 to 8191. Negative values rotating left. Ex. 4196 rotates 90deg right. 0 is center pointing forward.
     */
    void setRotationTarget(int16_t rotation_units);

    /**
     * @brief To show that rotation motor is alive, rotate 200ms right and back. Should be safe. for debugging purpose.
     *
     */
    void pingRotationMotor();

    /**
     * @brief To show that drive motor is alive, rotate 200ms right and back. Should be safe. for debugging purpose.
     *
     */
    void pingDriveMotor();

    /**
     * @brief Get number of drive ticks. It only counts when it is suppose to be driven by the motor at that moment.
     * Gets number interrupts generated on IR sensor on edge for last frame. Codewheel has 120 holes => 240 edges. !Run preemptive logic once a loop
     * @return number of ticks. 1 tick ~ 2 deg
     */
    int16_t getDriveTicksRealized();

    /**
     * @brief Set wheel speed setpoint. The speed is held until changed.
     *
     * @param ticks_per_frame positive: forward, negative: backward
     */
    void setDriveTarget(float ticks_per_frame, bool stoppedFlag);

    float getDriveCoef() { return cfg.drive_coef; }
    bool isDriveRequested() { return drive_target != 0; }
    /** @brief Wheel stays behind its setpoint, the other wheels should slow down. */
    bool isStruggling();
    /** @brief Wheel is driven but gives no ticks (blocked, motor power off, sensor lost). */
    bool isStalled();
    /** @brief Brake drive motor and forget all regulator state (incl. missed distance). */
    void stopDrive();

    /**
     * Do things at beginning of loop.
     */
    void loop_start();

    /**
     * @brief Runs all caster logic for current frame. !Read getDriveTicksRealized() before calling execute()
     *
     * @param drive_scale common speed multiplier of all wheels, 0..1; 0 stops the drive
     */
    void execute(float drive_scale);

    /**
     * @brief Reset all values set by message handlers received from driver. This ensures that missing next frame message will not reuse old values.
     * 
     */

    /**
     * @brief Stop rotation and drive motors on this caster.
     * 
     */
    void stopMotors();

    /**
     * @brief This is called from HW Timer IRQ 1 from bobik.cpp because timer IRQ handling routine (ISR) can only be one.
     * 
     */
    void drive_sensor_tick();

    int16_t debug_int;

private:
    void driveControl(float drive_scale);

    /**
     * @brief Pointer to Bobik, the root object. This can be used for referencing.
     * 
     */
    Caster_t cfg;
    AS5048A *rotation_sensor;

    int16_t rotation_target;
    int16_t pid_prev_rotation;
    int16_t pid_i_rotation;
    int16_t rotation_prev_reading;  // for the hold logic (pid_prev_rotation is reset in the dead band)
    int16_t rotation_hold_target;
    uint8_t rotation_still_frames;
    bool rotation_hold;
    bool driveStoppedDueToRotation;
    /**
     * Counter increased by interrupt.
     */
    uint16_t drive_sensor_ticks_current_counter;
    int16_t drive_sensor_ticks_last_frame;
    int last_drive_sensor_val;
    int8_t last_frame_ticks_dir;
    // drive regulator
    float drive_target;          // [ticks/frame], signed
    float drive_prev_setpoint;   // [ticks/frame], unsigned, applied in the last frame
    float drive_debt;            // missed distance [ticks]
    float drive_bias;            // slow load compensation [PWM]
    float drive_speed;           // filtered measured speed [ticks/frame]
    float stall_expected;
    uint8_t stall_frames;
    uint8_t struggle_frames;
    uint16_t frame_ticks;        // ticks of the last frame, unsigned
    int16_t drive_pwm;

};

#endif
