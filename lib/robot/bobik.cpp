#include <math.h>
#include <Arduino.h>
#include "robot_utils.h"
#include "bobik.h"
#include "lidar.h"
// #include <unity.h>

Caster *Bobik::caster_fl;  //must be here because it is static
Caster *Bobik::caster_fr;
Caster *Bobik::caster_r;

Bobik::Bobik()
{
    driveStoppedDueToRotation = false;
    read_config();

    // Casters
    caster_fl = new Caster(cfg.caster_fl);
    caster_fr = new Caster(cfg.caster_fr);
    caster_r  = new Caster(cfg.caster_r);

    // Caster IR ticks reading from drive wheels. Set timer1 interrupt at 1.125kHz. AttachInterrupt on pins does give good results. Equichrono sampling works fine.
    cli(); //stop interrupts
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1  = 0;
    OCR1A = 200; // 200~1250Hz; 124 = (16*10^6) / (2000*64) - 1 (must be <256)
    TCCR1B |= (1 << WGM12); // turn on CTC mode
    // Set CS01 and CS00 bits for 64 prescaler
    TCCR1B |= (1 << CS01) | (1 << CS00);
    TIMSK1 |= (1 << OCIE1A); // enable timer compare interrupt
    sei(); //allow interrupts

    // Lidar
    lidar = new Lidar(cfg.lidar);

}

#include "base_move.h"

void Bobik::loop_start()
{
    caster_fl->loop_start();
    caster_fr->loop_start();
    caster_r->loop_start();
}

void Bobik::execute() {
    Caster *casters[3] = {caster_fl, caster_fr, caster_r};

    if (millis() - last_cmd_ms > CMD_TIMEOUT_MS)
    {  // command stream stopped
        for (uint8_t i = 0; i < 3; i++)
            casters[i]->setDriveTarget(0, false);
        driveStoppedDueToRotation = false;
    }

    bool requested = false;
    bool struggling = false;
    uint8_t stalled = 0;
    for (uint8_t i = 0; i < 3; i++)
    {
        requested |= casters[i]->isDriveRequested();
        struggling |= casters[i]->isStruggling();
        if (casters[i]->isStalled())
            stalled |= (1 << i);
    }

    if (!requested)
    {
        drive_scale = 0;
        drive_start_ms = millis(); // next start ramps up again
        if (!driveStoppedDueToRotation)
            drive_fault = false;   // commands stopped or ask for zero speed: next command retries
    }
    else if (stalled && !drive_fault)
    {
        drive_fault = true;
        fault_wheels = stalled;
        fault_seq++;
        fault_reports = 3;
    }

    if (drive_fault)
        drive_scale = 0;
    else if (requested)
    {
        if (struggling)
            drive_scale = max(drive_scale * DRIVE_SLOWDOWN, DRIVE_SCALE_MIN);
        else
            drive_scale = min(drive_scale + ((millis() - drive_start_ms < 300) ? DRIVE_START_STEP : DRIVE_SPEEDUP), 1.0);
    }

    for (uint8_t i = 0; i < 3; i++)
        casters[i]->execute(drive_scale);
}
