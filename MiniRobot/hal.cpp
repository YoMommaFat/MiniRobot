#include "hal.h"
#include <Arduino_FreeRTOS.h>
#include <util/delay.h>

void Led::begin() {
  pinMode(pin, OUTPUT);
  off();
}

void Led::on() {
  digitalWrite(pin, HIGH);
}

void Led::off() {
  digitalWrite(pin, LOW);
}

void Led::toggle() {
  digitalWrite(pin, !digitalRead(pin));
}

void halBegin() {
  mainPowerOn(); // self power hold (if JP1 is not fitted)
  auxPowerOn(); // Raspberry Pi power
  analogReference(INTERNAL2V56); // ADC full scale 2.56 V
  digitalWrite(CF_PW, LOW); pinMode(CF_PW, OUTPUT);   // sensor power on (active low)
  digitalWrite(CR_PW, LOW); pinMode(CR_PW, OUTPUT);
  digitalWrite(BP_PW, LOW); pinMode(BP_PW, OUTPUT);
  digitalWrite(D_PW,  LOW); pinMode(D_PW,  OUTPUT);
}

void pause(int ms) {
  TickType_t ticks = ms / portTICK_PERIOD_MS;
  vTaskDelay(ticks ? ticks : 1);
}

int adcRead(uint8_t pin) { // analogRead with the scheduler suspended: no other task can change the channel
  vTaskSuspendAll();
  int value = analogRead(pin);
  xTaskResumeAll();
  return value;
}

void mainPowerOn() {
  digitalWrite(PAR_HLD, HIGH);
  pinMode(PAR_HLD, OUTPUT);
}

void mainPowerOff() {
  digitalWrite(PAR_HLD, LOW);
}

void auxPowerOn() {
  digitalWrite(P_RPI, HIGH);
  pinMode(P_RPI, OUTPUT);
}

void auxPowerOff() {
  digitalWrite(P_RPI, LOW);
}

// FreeRTOS error hooks (the library defaults toggle PB7, which is the left motor M1 here)
static void haltOnError(const char *msg, const char *taskName, int blinkMs) {
  analogWrite(ML_EN, 0); // stop the motors: the hardware PWM would keep running
  analogWrite(MR_EN, 0);
  digitalWrite(ML_SL, LOW); // DRV8801 sleep
  digitalWrite(MR_SL, LOW);
  Serial.print(msg);
  Serial.println(taskName);
  Serial.flush();
  pinMode(LED1, OUTPUT);
  while (1) {
    digitalWrite(LED1, !digitalRead(LED1));
    for (int i = 0; i < blinkMs; i += 10) { _delay_ms(10); } // _delay_ms accepts constants only
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) { // a task ran out of stack
  (void) xTask;
  haltOnError("FATAL: stack overflow in task ", pcTaskName, 100);   // fast blink
}

void vApplicationMallocFailedHook(void) { // out of heap (when creating a task)
  haltOnError("FATAL: out of memory", "", 1000); // slow blink
}
