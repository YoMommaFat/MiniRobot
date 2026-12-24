#ifndef MOTOR_H
#define MOTOR_H

// Drive: DRV8801 motor drivers and wheel encoders
#include <Arduino.h>
#include "hal.h"

void motorInit(); // set up the motor pins
#define MOTOR_MV 6000 // motor rated voltage: the PWM duty is scaled to the battery so the motor never gets more
#define MOTOR_FREE_MMS 315 // wheel speed gain: mm/s per MOTOR_MV above the dead band (open-loop test, unloaded, real time)
#define MOTOR_DEAD_MV 200  // dead band compensation, mV (smallest measured; friction varies, the integral adds the rest)
#define ENC_TICKS_REV 2772 // encoder ticks per wheel revolution: 7 PPR x 4 edges x 99.002 gear ratio
#define WHEEL_DIAM_MM 40

void setMotorPwm(int motor_no, int duty); // -255..255: sign = direction
int motorDutyMax(int ubatAdc); // duty (0..255) that gives MOTOR_MV on the motor at this U_BAT reading; 0 if implausible

void motorSleep(); // PWM 0, drivers to sleep
void motorWake(); // PWM 0, drivers awake

void slowDecayLow(); // decay mode of both drivers (M1 HIGH, M2 LOW): PWM 0 brakes, current stays in the bridge

// Encoders: two classes with fixed pins, because an ISR must be a static function
class RotEnc_L {
  public:
    void begin(); // pins and interrupt
    long getCnt(); // counter, read atomically
  private:
    static void ISRread();
    static volatile long cntr;
    static volatile byte state; // last A/B levels for the quadrature decoding
};

class RotEnc_R {
  public:
    void begin(); // pins and interrupt
    long getCnt(); // counter, read atomically (sign flipped: the right motor is mirrored)
  private:
    static void ISRread();
    static volatile long cntr;
    static volatile byte state;
};

#endif // MOTOR_H