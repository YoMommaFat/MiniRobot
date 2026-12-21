#ifndef MOTOR_H
#define MOTOR_H

// Drive: DRV8801 motor drivers and wheel encoders
#include <Arduino.h>
#include "hal.h"

void motorInit(); // set up the motor pins
void setMotorPwm(int motor_no, int phase_pwm); // -100..100: sign = direction, PWM = 2 x value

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