#ifndef lidar_h
#define lidar_h

#include "robot_config_types.h"

#define LIDAR_PWM 165

/**
 * @brief Lidar motor. Spins all the time in operations mode, stopped in development mode.
 */
class Lidar
{
private:
    uint8_t pin;

public:
    Lidar(Lidar_t lidar_cfg);
    ~Lidar();
    void run(bool spin);
};

#endif
