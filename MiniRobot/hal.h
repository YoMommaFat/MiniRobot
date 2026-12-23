#ifndef HAL_H
#define HAL_H

#include <Arduino.h>

// RGB LED strip (WS2812, GRB): index 0-1 onboard LEDs, 2-13 ring
#define L_DAT 3           // strip data
#define LED_COUNT 14      // total number of LEDs on the strip
#define LED_RIGHT 0       // right onboard LED index
#define LED_LEFT 1        // left onboard LED index
#define LED_RING_FIRST 2  // index of the first ring LED
#define LED_RING 12       // number of ring LEDs

// Yellow LEDs
#define LED1 57     // PJ5, scheduler heartbeat
#define LED2 58     // PJ6, Pi command activity

// Encoders (A: interrupt, B: direction)
#define EL_A 6      // PE6, left
#define EL_B 7      // PE7, left
#define ER_A 5      // PE5, right
#define ER_B 4      // PE4, right

// Power
#define PAR_BTN 50  // power button
#define PAR_HLD 51  // self power hold
#define P_RPI 26    // Raspberry Pi power

// Cliff sensors (power: active low)
#define CF_PW 61    // front cliff sensors power
#define CR_PW 27    // rear cliff sensors power
#define CF_L 70     // A1  - left-front
#define CF_M 77     // A8  - middle-front
#define CF_R 80     // A11 - right-front
#define CR_L 83     // A13 - left-rear (swapped on the schematic)
#define CR_M 84     // A15 - middle-rear
#define CR_R 82     // A14 - right-rear (swapped on the schematic)

// Bumpers (power: active low)
#define BP_PW 62    // bumper sensors power
#define BP_L 2      // left bumper
#define BP_R 85     // right bumper

// Distance sensors (power: active low)
#define D_PW 63     // distance sensors power
#define DF_L 78     // A9  - left-front
#define DF_M 79     // A10 - middle-front
#define DF_R 71     // A2  - right-front
#define DB_M 72     // A3  - middle-rear

// Voltage and current sensors
#define ML_VP 69    // A0  - left motor current
#define MR_VP 81    // A12 - right motor current
#define U_BAT 76    // A7  - battery voltage
#define RS_OP 73    // A4  - external voltage
#define I_ARD 75    // A6  - Arduino current
#define I_RPI 74    // A5  - Raspberry Pi current
#define UBAT_FULL_MV 15360  // U_BAT at ADC 1023 (2.56 V reference, 1/6 divider)

// Motor drivers (DRV8801)
#define MOTOR_L 0   // left motor index for setMotorPwm()
#define MOTOR_R 1   // right motor index for setMotorPwm()
#define ML_PH 19    // left motor direction
#define ML_EN 14    // left motor speed (PWM)
#define ML_M1 22    // left motor decay mode 1
#define ML_M2 20    // left motor decay mode 2
#define ML_SL 21    // left motor sleep (HIGH = running)
#define ML_FT 23    // left motor fault (LOW = fault)
#define MR_PH 12    // right motor direction
#define MR_EN 13    // right motor speed (PWM)
#define MR_M1 66    // right motor decay mode 1
#define MR_M2 64    // right motor decay mode 2
#define MR_SL 65    // right motor sleep (HIGH = running)
#define MR_FT 67    // right motor fault (LOW = fault)

#define PI_SERIAL Serial2 // UART to the Raspberry Pi (Serial = debug console)
#define BUMP_ACTIVE LOW   // level of a pressed bumper

// Onboard LEDs (LED1, LED2)
class Led {
  public:
    Led(byte pin) : pin(pin) {}
    void begin(); // pin as output, LED off
    void on();
    void off();
    void toggle();
  private:
    byte pin;
};

void halBegin();            // power hold, Pi power, ADC reference, sensor power
void pause(int ms);         // sleep in FreeRTOS ticks (rounded down, at least 1 tick)
void mainPowerOn();         // self power hold on
void mainPowerOff();        // self power hold off: the robot switches off
void auxPowerOn();          // Raspberry Pi power on
void auxPowerOff();         // Raspberry Pi power off

#endif // HAL_H
