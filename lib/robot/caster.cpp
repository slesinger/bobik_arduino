// #include <unity.h>
#include "caster.h"
#include "robot_utils.h"

#define AVG_SIZE 10 // how many sensor readings to average
#define ROTATION_TOLERANCE 5
#define PWM_MAX 255

Caster::Caster(Caster_t caster_cfg)
{
    // initialize class variables
    rotation_target = 0;
    pid_prev_rotation = 0;
    pid_i_rotation = 0;
    rotation_prev_reading = 0;
    rotation_hold_target = 0;
    rotation_still_frames = 0;
    rotation_hold = false;
    driveStoppedDueToRotation = false;
    drive_sensor_ticks_current_counter = 0;
    last_drive_sensor_val = 0;
    last_frame_ticks_dir = 0;
    drive_sensor_ticks_last_frame = 0;
    frame_ticks = 0;
    drive_target = 0;
    drive_prev_setpoint = 0;
    drive_debt = 0;
    drive_bias = 0;
    drive_speed = 0;
    stall_expected = 0;
    stall_frames = 0;
    struggle_frames = 0;
    drive_pwm = 0;

    cfg = caster_cfg;
    rotation_sensor = new AS5048A(cfg.rotation_sensor.spi_cs_pin, cfg.rotation_sensor.zero_position); // SPI cable select pin, zero angle value
    rotation_sensor->init();

    // read first values which are inaccurate
    for (int i = 0; i < 20; i++)
    {
        getRotation();
    }

    // Rotation motor
    pinMode(cfg.rotation_motor.in1, OUTPUT);
    pinMode(cfg.rotation_motor.in2, OUTPUT);
    pinMode(cfg.rotation_motor.ena, OUTPUT);

    // Drive motor
    pinMode(cfg.drive_motor.in1, OUTPUT);
    pinMode(cfg.drive_motor.in2, OUTPUT);
    pinMode(cfg.drive_motor.ena, OUTPUT);

    pinMode(cfg.drive_sensor_pin, INPUT);
    digitalWrite(cfg.drive_sensor_pin, HIGH); // set pullup resistor
}

int16_t Caster::getRotation()
{
    long sum = 0;
    for (int i = 0; i < AVG_SIZE; i++)
    {
        uint16_t raw = rotation_sensor->getRawRotation();
        int16_t rotation = raw - cfg.rotation_sensor.zero_position;
        if (rotation > 8191)
            rotation = -((0x3FFF) - rotation); // more than -180
        sum += rotation;
    }
    return (int16_t)(sum / (float)AVG_SIZE);
}

void Caster::setRotationTarget(int16_t rotation_units)
{
    // TODO impose limits
    rotation_target = rotation_units;
}

void Caster::pingRotationMotor()
{
    int time_to_rotate = 200;
    int pwm = PWM_MAX;
    digitalWrite(cfg.rotation_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.rotation_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.rotation_motor.ena, abs(pwm));
    delay(time_to_rotate);
    pwm = 0;
    digitalWrite(cfg.rotation_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.rotation_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.rotation_motor.ena, abs(pwm));
    delay(1000);
    pwm = -PWM_MAX;
    digitalWrite(cfg.rotation_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.rotation_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.rotation_motor.ena, abs(pwm));
    delay(time_to_rotate);
    pwm = 0;
    digitalWrite(cfg.rotation_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.rotation_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.rotation_motor.ena, abs(pwm));
    delay(1000);
}

// This is executed at beginning of loop.
// Account for ticks realised and tickes in debt
int16_t Caster::getDriveTicksRealized()
{
    return drive_sensor_ticks_last_frame;
}

void Caster::drive_sensor_tick()
{
    int val = digitalRead(cfg.drive_sensor_pin);
    if (val != last_drive_sensor_val)
    {
        drive_sensor_ticks_current_counter++;
        last_drive_sensor_val = val;
    }
}

void Caster::setDriveTarget(float ticks_per_frame, bool stoppedFlag)
{
    driveStoppedDueToRotation = stoppedFlag;
    // missed distance is not valid after a direction change
    if (ticks_per_frame * drive_target < 0)
    {
        drive_debt = 0;
        drive_bias = 0;
        drive_prev_setpoint = 0;
    }
    drive_target = ticks_per_frame;
}

bool Caster::isStruggling()
{
    return struggle_frames >= DRIVE_STALL_FRAMES / 2;
}

bool Caster::isStalled()
{
    return stall_frames >= DRIVE_STALL_FRAMES && stall_expected >= DRIVE_STALL_MIN_TICKS;
}

void Caster::stopDrive()
{
    drive_prev_setpoint = 0;
    drive_debt = 0;
    drive_bias = 0;
    drive_speed = 0;
    stall_expected = 0;
    stall_frames = 0;
    struggle_frames = 0;
    drive_pwm = 0;
    last_frame_ticks_dir = 0;
    digitalWrite(cfg.drive_motor.in1, LOW); // brake
    digitalWrite(cfg.drive_motor.in2, LOW);
    analogWrite(cfg.drive_motor.ena, 200);
}

void Caster::pingDriveMotor()
{
    // TEST_MESSAGE("DRIVE");
    int time_to_rotate = 2000;
    int pwm = PWM_MAX;
    digitalWrite(cfg.drive_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.drive_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.drive_motor.ena, abs(pwm));
    delay(time_to_rotate);
    pwm = 0;
    digitalWrite(cfg.drive_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.drive_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.drive_motor.ena, abs(pwm));
    delay(1000);
    pwm = -PWM_MAX;
    digitalWrite(cfg.drive_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.drive_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.drive_motor.ena, abs(pwm));
    delay(time_to_rotate);
    pwm = 0;
    digitalWrite(cfg.drive_motor.in1, RobotUtils::sign1(pwm));
    digitalWrite(cfg.drive_motor.in2, RobotUtils::sign2(pwm));
    analogWrite(cfg.drive_motor.ena, abs(pwm));
    delay(1000);
}

void Caster::loop_start()
{
    noInterrupts();
    frame_ticks = drive_sensor_ticks_current_counter;
    drive_sensor_ticks_current_counter = 0; // make clear cut for cummulated ticks for past frame. Start new frame since now
    interrupts();
    drive_sensor_ticks_last_frame = last_frame_ticks_dir * (int16_t)frame_ticks;
}

void Caster::execute(float drive_scale)
{
    // char buffer [128];
    // Rtotation PID controller
    int16_t current = this->getRotation();
    int16_t p = rotation_target - current;
    long effort = p + (pid_i_rotation / 4);
    // Full speed rotation changes 145 rotation unit per 50ms
    int pwm_rotation = RobotUtils::map_cut(abs(effort),
                                           0,   // ROTATION_TOLERANCE, // do not move if close enough to target [rot units]
                                           600, // if higher than that full thrust
                                           60,  // do not use lower PWM as motor will not move anyway
                                           PWM_MAX);

    // snprintf(buffer, sizeof(buffer), "%d;%d;%d", p, pid_i_rotation, pwm);
    // TEST_MESSAGE(buffer);

    if (abs(current - pid_prev_rotation) < ROTATION_TOLERANCE)
    {
        pid_i_rotation += p; // no move since last frame
    }
    else
    {
        pid_i_rotation = 0;
    }
    pid_prev_rotation = current;

    // Hold: standing still within ROTATION_HOLD_ERR for ROTATION_HOLD_FRAMES -> stop pushing
    bool rotation_moved = abs(current - rotation_prev_reading) >= ROTATION_TOLERANCE;
    rotation_prev_reading = current;
    if (rotation_hold && (abs(rotation_target - rotation_hold_target) > ROTATION_TOLERANCE || abs(p) > ROTATION_RELEASE_ERR))
        rotation_hold = false; // new target or pushed off
    if (!rotation_hold)
    {
        if (abs(p) < ROTATION_HOLD_ERR && !rotation_moved)
        {
            if (rotation_still_frames < 255)
                rotation_still_frames++;
        }
        else
            rotation_still_frames = 0;
        if (rotation_still_frames >= ROTATION_HOLD_FRAMES)
        {
            rotation_hold = true;
            rotation_hold_target = rotation_target;
            rotation_still_frames = 0;
        }
    }

    if (rotation_hold || abs(p) < ROTATION_TOLERANCE + 15)
    {
        pwm_rotation = 0;
        pid_prev_rotation = 0;
        pid_i_rotation = 0;
    }
    // set Rotation Motor
    digitalWrite(cfg.rotation_motor.in1, RobotUtils::sign1(effort));
    digitalWrite(cfg.rotation_motor.in2, RobotUtils::sign2(effort));
    analogWrite(cfg.rotation_motor.ena, pwm_rotation);

    driveControl(drive_scale);
}

/*
 * Wheel speed regulator. The setpoint is a speed; the integrated speed error is the missed distance,
 * which is caught up only up to DRIVE_DEBT_MAX_M.
 */
void Caster::driveControl(float drive_scale)
{
    float setpoint = fabs(drive_target) * drive_scale;
    if (setpoint <= 0)
    {
        stopDrive();
        return;
    }

    const float debt_max = DRIVE_DEBT_MAX_M * CASTER_METERS2TICKS;
    if (drive_prev_setpoint > 0) // last frame was driven, evaluate it
    {
        drive_debt = constrain(drive_debt + drive_prev_setpoint - frame_ticks, -debt_max, debt_max);
        drive_speed = 0.5 * drive_speed + 0.5 * frame_ticks;
        if (frame_ticks == 0 && drive_debt > 0) // no tick although behind
        {
            if (stall_frames < 255)
                stall_frames++;
            stall_expected += drive_prev_setpoint;
        }
        else if (frame_ticks > 0)
        {
            stall_frames = 0;
            stall_expected = 0;
        }
    }
    else
    {
        drive_speed = setpoint; // no P kick on the first frame
    }

    drive_bias = constrain(drive_bias + DRIVE_KB * drive_debt, -DRIVE_BIAS_MAX, DRIVE_BIAS_MAX);
    float feed_forward = cfg.ff_pwm0 + cfg.ff_pwm_per_tick * setpoint;
    float pwm = feed_forward + drive_bias + DRIVE_KI * drive_debt + DRIVE_KP * (setpoint - drive_speed);
    if (drive_speed > DRIVE_OVERSPEED * setpoint + 1.0 && pwm > feed_forward)
        pwm = feed_forward; // catching up fast enough already
    if (stall_frames >= DRIVE_KICK_FRAMES && drive_debt >= DRIVE_KICK_MIN_TICKS) // static friction, only while behind
        pwm = max(pwm, (float)(cfg.start_pwm + DRIVE_KICK_STEP * (stall_frames - DRIVE_KICK_FRAMES)));
    drive_pwm = constrain((int)(pwm + 0.5), 0, PWM_MAX); // never reverses to brake: single channel sensor has no direction

    bool behind = (drive_pwm == PWM_MAX && drive_debt > debt_max / 2) || drive_debt >= debt_max - 1;
    struggle_frames = behind ? min(struggle_frames + 1, 200) : 0;

    int16_t effort = (drive_target > 0) ? drive_pwm : -drive_pwm;
    if (drive_pwm == 0)
    {
        digitalWrite(cfg.drive_motor.in1, LOW);
        digitalWrite(cfg.drive_motor.in2, LOW);
        analogWrite(cfg.drive_motor.ena, 200);
    }
    else
    {
        digitalWrite(cfg.drive_motor.in1, RobotUtils::sign1(effort));
        digitalWrite(cfg.drive_motor.in2, RobotUtils::sign2(effort));
        analogWrite(cfg.drive_motor.ena, drive_pwm);
    }
    drive_prev_setpoint = setpoint;
    last_frame_ticks_dir = (drive_target > 0) ? 1 : -1; // gives the ticks of the next frame a sign
}

void Caster::stopMotors()
{
    drive_target = 0;
    stopDrive();
    digitalWrite(cfg.drive_motor.in1, LOW);
    digitalWrite(cfg.drive_motor.in2, LOW);
    analogWrite(cfg.drive_motor.ena, 255);

    digitalWrite(cfg.rotation_motor.in1, LOW);
    digitalWrite(cfg.rotation_motor.in2, LOW);
    analogWrite(cfg.rotation_motor.ena, 255);
}
