#include "lidar.h"
#include <Arduino.h>

Lidar::Lidar(Lidar_t lidar_cfg)
{
    pin = lidar_cfg.motor_pwm_pin;
    pinMode(pin, OUTPUT);
}

Lidar::~Lidar()
{
}

void Lidar::run(bool spin)
{
    analogWrite(pin, spin ? LIDAR_PWM : 0);
}
