#include "motor.h"
#include <util/atomic.h>

volatile long RotEnc_L::cntr = 0; // static members must be defined once in a .cpp
volatile long RotEnc_R::cntr = 0;
volatile byte RotEnc_L::state = 0;
volatile byte RotEnc_R::state = 0;

// quadrature decoding, index = old state x 4 + new state (state = A x 2 + B): count change, 0 = no move or invalid
static const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static const byte enable[] = {ML_EN, MR_EN}; // indexed by MOTOR_L / MOTOR_R
static const byte phase[] = {ML_PH, MR_PH};

void motorInit() {
  pinMode(ML_PH, OUTPUT);
  pinMode(ML_EN, OUTPUT);
  pinMode(ML_M1, OUTPUT);
  pinMode(ML_M2, OUTPUT);
  pinMode(ML_SL, OUTPUT);
  pinMode(ML_FT, INPUT_PULLUP); // DRV8801 nFAULT: open drain, no pull-up on the PCB; LOW = fault

  pinMode(MR_PH, OUTPUT);
  pinMode(MR_EN, OUTPUT);
  pinMode(MR_M1, OUTPUT);
  pinMode(MR_M2, OUTPUT);
  pinMode(MR_SL, OUTPUT);
  pinMode(MR_FT, INPUT_PULLUP); // DRV8801 nFAULT: open drain, no pull-up on the PCB; LOW = fault

  TCCR2B = (TCCR2B & 0xF8) | 0x01; // Timer2 (ML_EN) prescaler 1: 31.4 kHz PWM
  TCCR4B = (TCCR4B & 0xF8) | 0x01; // Timer4 (MR_EN) prescaler 1: 31.4 kHz PWM
  motorSleep(); // motors disabled, PWM at stop
}

void setMotorPwm(int motor_no, int duty) {
  duty = (motor_no == MOTOR_R) ? duty : -duty; // the motors are mounted mirrored: invert the left one
  if (duty < 0) { digitalWrite(phase[motor_no], HIGH); }
  else { digitalWrite(phase[motor_no], LOW); }
  analogWrite(enable[motor_no], min(abs(duty), 255)); // 31.4 kHz, set in motorInit()
}

int motorDutyMax(int ubatAdc) {
  long ubat = (long)ubatAdc * UBAT_FULL_MV / 1023; // battery voltage in mV
  if (ubat < MOTOR_MV) { return 0; } // implausible reading (sensor fault): motors stop
  return 255L * MOTOR_MV / ubat;
}

void motorSleep() {
  setMotorPwm(MOTOR_L, 0);
  setMotorPwm(MOTOR_R, 0);
  digitalWrite(ML_SL, LOW);
  digitalWrite(MR_SL, LOW);
}

void motorWake() {
  setMotorPwm(MOTOR_L, 0);
  setMotorPwm(MOTOR_R, 0);
  digitalWrite(ML_SL, HIGH);
  digitalWrite(MR_SL, HIGH);
  pause(15); // 1 tick: the DRV8801 charge pump needs ~1 ms after wake before PWM
}

void fastDecay() {
  digitalWrite(ML_M1, LOW);
  digitalWrite(ML_M2, LOW);
  digitalWrite(MR_M1, LOW);
  digitalWrite(MR_M2, LOW);
}

void slowDecayHigh() {
  digitalWrite(ML_M1, HIGH);
  digitalWrite(ML_M2, HIGH);
  digitalWrite(MR_M1, HIGH);
  digitalWrite(MR_M2, HIGH);
}

void slowDecayLow() {
  digitalWrite(ML_M1, HIGH);
  digitalWrite(ML_M2, LOW);
  digitalWrite(MR_M1, HIGH);
  digitalWrite(MR_M2, LOW);
}

// Encoders: both edges of A and B (4x); the state change gives the direction
void RotEnc_L::ISRread() {
  byte now = (digitalRead(EL_A) << 1) | digitalRead(EL_B);
  cntr += QDEC[(state << 2) | now];
  state = now;
}

void RotEnc_L::begin() {
  pinMode(EL_A, INPUT_PULLUP);
  pinMode(EL_B, INPUT_PULLUP);
  state = (digitalRead(EL_A) << 1) | digitalRead(EL_B);
  attachInterrupt(digitalPinToInterrupt(EL_A), ISRread, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EL_B), ISRread, CHANGE);
}

long RotEnc_L::getCnt() { // atomic: the 8-bit AVR reads the 32-bit counter in several steps
  long value;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { value = cntr; }
  return value;
}

void RotEnc_R::ISRread() {
  byte now = (digitalRead(ER_A) << 1) | digitalRead(ER_B);
  cntr += QDEC[(state << 2) | now];
  state = now;
}

void RotEnc_R::begin() {
  pinMode(ER_A, INPUT_PULLUP);
  pinMode(ER_B, INPUT_PULLUP);
  state = (digitalRead(ER_A) << 1) | digitalRead(ER_B);
  attachInterrupt(digitalPinToInterrupt(ER_A), ISRread, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ER_B), ISRread, CHANGE);
}

long RotEnc_R::getCnt() {
  long value;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { value = cntr; }
  return -value; // the encoders are mounted mirrored: invert the right one
}
