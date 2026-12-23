#ifndef MOTOR_H
#define MOTOR_H

// Drive: DRV8801 motor drivers and wheel encoders
#include <Arduino.h>
#include "hal.h"

void motorInit(); // set up the motor pins
#define MOTOR_MV 6000 // motor rated voltage: the PWM duty is scaled to the battery so the motor never gets more

void setMotorPwm(int motor_no, int duty); // -255..255: sign = direction
int motorDutyMax(int ubatAdc); // duty (0..255) that gives MOTOR_MV on the motor at this U_BAT reading; 0 if implausible

void motorSleep(); // PWM 0, drivers to sleep
void motorWake(); // PWM 0, drivers awake

// Decay mode of both drivers (M1, M2)
void fastDecay();
void slowDecayHigh();
void slowDecayLow();

// Encoders: two classes with fixed pins, because an ISR must be a static function
class RotEnc_L {
  public:
    void begin(); // pins and interrupt
    long getCnt(); // counter, read atomically
  private:
    static void ISRread();
    static volatile long cntr;
};

class RotEnc_R {
  public:
    void begin(); // pins and interrupt
    long getCnt(); // counter, read atomically (sign flipped: the right motor is mirrored)
  private:
    static void ISRread();
    static volatile long cntr;
};

#endif // MOTOR_H