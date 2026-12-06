#ifndef robot_config_h
#define robot_config_h

/**
 * @brief Define configuration values for robot here. See robot_config_types.h for structure definition.
 * This code is #included to Bobik::read_config
 */

// Note on ROS coordinate system (https://www.ros.org/reps/rep-0103.html)
// X forward, Y right*, Z up
// yaw (axis Z) zero position is pointing forward*, positive turning left
//   * opposed to specification in REP103. I am not sure for the reason already. It is translated 
//     to REP103 in BobikBridge::cmd_vel_torobot (receive cmd_vel) and in BobikBridge::calculate_odom

    // Casters
    cfg.caster_fl.id = 0;
    cfg.caster_fl.rotation_sensor.spi_cs_pin = 10;
    cfg.caster_fl.rotation_sensor.zero_position = 275;  //305,275  //higher number means rotation to right; 1deg=45.5
    cfg.caster_fl.rotation_motor = {32, 34, 44};
    cfg.caster_fl.drive_motor = {28, 30, 4};
    cfg.caster_fl.drive_sensor_pin = 24;
    cfg.caster_fl.drive_coef = 1.03;     // real distance = ticks * CASTER_TICKS2METERS * coef (floor sideways runs 2026-12-06; unloaded 1.022/1.068/0.996 made the wheels fight)
    cfg.caster_fl.ff_pwm0 = 25.0;        // feed forward: PWM = ff_pwm0 + ff_pwm_per_tick * ticks_per_frame (sweep 2026-12-05, no load)
    cfg.caster_fl.ff_pwm_per_tick = 6.3;
    cfg.caster_fl.start_pwm = 95;          // kick for a wheel that does not break loose
    cfg.caster_fr.id = 1;
    cfg.caster_fr.rotation_sensor.spi_cs_pin = 11;
    cfg.caster_fr.rotation_sensor.zero_position = 355;  //higher number means rotation to right; 1deg=45.5
    cfg.caster_fr.rotation_motor = {40, 42, 45};
    cfg.caster_fr.drive_motor = {36, 38, 5};
    cfg.caster_fr.drive_sensor_pin = 26;
    cfg.caster_fr.drive_coef = 1.03;
    cfg.caster_fr.ff_pwm0 = 21.0;
    cfg.caster_fr.ff_pwm_per_tick = 7.1;
    cfg.caster_fr.start_pwm = 70;
    cfg.caster_r.id = 2;
    cfg.caster_r.rotation_sensor.spi_cs_pin =  12;
    cfg.caster_r.rotation_sensor.zero_position = 350;  //higher number means rotation to right; 1deg=45.5
    cfg.caster_r.rotation_motor = {41, 43, 46};
    cfg.caster_r.drive_motor = {37, 39, 6};
    cfg.caster_r.drive_sensor_pin = 22;
    cfg.caster_r.drive_coef = 1.03;
    cfg.caster_r.ff_pwm0 = 20.0;
    cfg.caster_r.ff_pwm_per_tick = 5.8;
    cfg.caster_r.start_pwm = 80;

    // Lidar
    cfg.lidar.motor_pwm_pin = 9;

    // Head

    // Arm


#endif
