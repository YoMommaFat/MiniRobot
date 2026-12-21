#include "hal.h"
#include "motor.h"
#include <ArduinoJson.h>        // Arduino IDE library: "ArduinoJson by Benoit Blanchon"
#include <Arduino_FreeRTOS.h>   // Arduino IDE library: "FreeRTOS by Richard Barry"
#include <Adafruit_NeoPixel.h>  // Arduino IDE library: "Adafruit NeoPixel by Adafruit"

// Periods in ms, whole multiples of the 16 ms tick (pause() rounds down to ticks)
#define PAUSE_RCV 16            // 1 tick: as often as possible because of the 64-byte RX buffer
#define PAUSE_SAFETY 96         // 6 ticks, ~10 Hz
#define PAUSE_TELEMETRY 96      // 6 ticks, ~10 Hz
#define PAUSE_BLINK 496         // 31 ticks
#define PAUSE_POWER 192         // 12 ticks; 12 steps = 2.3 s button hold to power off
#define CLIFF_THR 32            // cliff sensor ADC value below this = edge

volatile bool shutDown = false; // set by the pdn command, starts the power-down countdown in TaskPower
volatile int motorCmdL = 0;     // motor command from the Pi; accessed only via set/getMotorCmd (critical section)
volatile int motorCmdR = 0;
bool motorAssist = true;        // Motor Assist (cliff and bumper) enabled
volatile int safetyVal[8];      // TaskSafety readings for telemetry: CFL, CFM, CFR, CRL, CRM, CRR, BPL, BPR
Led led1(LED1);
Led led2(LED2);                 // unused, only drives the LED2 pin low
RotEnc_L encL;
RotEnc_R encR;
Adafruit_NeoPixel strip(LED_COUNT, L_DAT, NEO_GRB + NEO_KHZ800);

void setMotorCmd(int left, int right) { // store the motor command from the Pi (both motors at once)
  taskENTER_CRITICAL();
  motorCmdL = left;
  motorCmdR = right;
  taskEXIT_CRITICAL();
}

void getMotorCmd(int &left, int &right) { // read the stored motor command (both motors at once)
  taskENTER_CRITICAL();
  left = motorCmdL;
  right = motorCmdR;
  taskEXIT_CRITICAL();
}

void setup() {
  halBegin(); // power hold, Pi power, ADC reference, sensor power
  PI_SERIAL.begin(115200);
  Serial.begin(115200);
  motorInit(); // drivers asleep, PWM 0
  slowDecayLow();
  led1.begin();
  led2.begin();
  encL.begin();
  encR.begin();
  strip.begin();
  strip.setBrightness(255);
  strip.clear();
  for(int i = 0; i <= 255; i++) { // up to full brightness in about 1 s
    strip.setPixelColor(LED_LEFT, i, i, i);
    strip.setPixelColor(LED_RIGHT, i, i, i);
    strip.show(); delay(4);
  }
  for(int i = 255; i >= 64; i--) { // down to quarter brightness in about 0.5 s
    strip.setPixelColor(LED_LEFT, i, i, i);
    strip.setPixelColor(LED_RIGHT, i, i, i);
    strip.show(); delay(4);
  }
  // stack in bytes (estimated, with margin); priority 1..3 only: feilipu FreeRTOS silently caps higher values to 3
  xTaskCreate(TaskSafety, "safety", 512, NULL, 3, NULL);      // cliff + bumpers, Motor Assist, motor PWM output
  xTaskCreate(TaskReceive,"receive",512, NULL, 3, NULL);      // receives the JSON commands
  xTaskCreate(TaskTelemetry,"telemetry",512, NULL, 2, NULL);  // sends all telemetry (the only writer of PI_SERIAL)
  xTaskCreate(TaskPower,  "power",  512, NULL, 1, NULL);      // ring startup effect, power button / pdn countdown, power off
  xTaskCreate(TaskBlink,  "blink",  192, NULL, 1, NULL);      // blinks LED1 (debug)
  vTaskStartScheduler(); // from here on the RTOS is in charge
}

void loop() {
}

void TaskReceive(void *pvParameters) { // TASK: receives the JSON commands
  (void) pvParameters;
  long color;
  int pwmL, pwmR, time;
  String command;
  StaticJsonDocument<100> doc;
  static char line[80]; // one command line (the longest command is about 40 characters)
  byte len = 0;
  bool tooLong = false; // the line did not fit: drop it up to the next line end
  Serial.println("Receive task: running.");

  while (1) {
    while (PI_SERIAL.available()) { // reads only bytes that have already arrived, never waits
      char c = PI_SERIAL.read();
      if (c != '\n') { // collect the line up to the line end
        if (len < sizeof(line) - 1) { line[len++] = c; } else { tooLong = true; }
        continue;
      }
      line[len] = '\0';         // line complete
      bool skip = tooLong || (len == 0);
      if (tooLong) { Serial.println("Command too long, dropped."); }
      len = 0;
      tooLong = false;
      if (skip) { continue; }

      DeserializationError err = deserializeJson(doc, line);
      if (err == DeserializationError::Ok) {
        command = doc["cmd"].as<String>();
        Serial.print("cmd = ");
        Serial.print(command);
        Serial.print(", ");
        if (command == "mot") {
          pwmL = doc["val"][0].as<int>();
          pwmR = doc["val"][1].as<int>();
          Serial.print("val = "); Serial.print(pwmL);
          Serial.print(", "); Serial.println(pwmR);
          pwmL = constrain(pwmL, -100, 100); // the Pi sends ±100 too; 100 = PWM 200 (78%)
          pwmR = constrain(pwmR, -100, 100);
          setMotorCmd(pwmL, pwmR);
        }
        else if (command == "ledL") {
          color = doc["val"].as<long>();
          Serial.print("val = "); Serial.println(color);
          strip.setPixelColor(LED_LEFT, color); strip.show();
        }
        else if (command == "ledR") {
          color = doc["val"].as<long>();
          Serial.print("val = "); Serial.println(color);
          strip.setPixelColor(LED_RIGHT, color); strip.show();
        }
        else if (command == "pdn") {
          time = doc["val"].as<int>();
          Serial.print("val = "); Serial.println(time);
          Serial.println("Power down command received.");
          Serial.println("Turning off motors.");
          motorSleep();
          Serial.print("Powering down in "); Serial.print(time); Serial.println(" milliseconds.");
          delay(time); // = vTaskDelay with this FreeRTOS port, other tasks keep running
          shutDown = true;
        }
        else {
          Serial.println("Unknown command received!");
        }
      }
      else {
        Serial.print("deserializeJson() returned ");
        Serial.println(err.c_str());
      }
    }
    pause(PAUSE_RCV);
  }
}

void TaskSafety(void *pvParameters) { // TASK: cliff sensors and bumpers, Motor Assist, motor PWM output
  (void) pvParameters;
  int CFL, CFM, CFR;
  int CRL, CRM, CRR;
  int BPL, BPR;
  int L, R; // values sent to the motors (the stored command is not overwritten)
  Serial.println("Safety task: running.");
  motorWake();

  while(1) {
    CFL = adcRead(CF_L);
    CFM = adcRead(CF_M);
    CFR = adcRead(CF_R);
    CRL = adcRead(CR_L);
    CRM = adcRead(CR_M);
    CRR = adcRead(CR_R);
    BPL = digitalRead(BP_L);
    BPR = digitalRead(BP_R);

    getMotorCmd(L, R);
    if (motorAssist) {
      // bumper (front): no forward travel, rotation kept (round body): subtract the rounded-up average
      if (((BPL == BUMP_ACTIVE) || (BPR == BUMP_ACTIVE)) && (L + R > 0)) {
        int s = (L + R + 1) / 2;
        L -= s;
        R -= s;
      }
      // cliff, per wheel: the wheels are outside the sensors, so a wheel may not move toward the edge
      if ((L > 0) && ((CFL < CLIFF_THR) || (CFM < CLIFF_THR))) { L = 0; }
      if ((R > 0) && ((CFR < CLIFF_THR) || (CFM < CLIFF_THR))) { R = 0; }
      if ((L < 0) && ((CRL < CLIFF_THR) || (CRM < CLIFF_THR))) { L = 0; }
      if ((R < 0) && ((CRR < CLIFF_THR) || (CRM < CLIFF_THR))) { R = 0; }
    }
    setMotorPwm(MOTOR_L, L);
    setMotorPwm(MOTOR_R, R);

    // only stored here; TaskTelemetry sends it, so this task never waits for the serial port
    safetyVal[0] = CFL; safetyVal[1] = CFM; safetyVal[2] = CFR;
    safetyVal[3] = CRL; safetyVal[4] = CRM; safetyVal[5] = CRR;
    safetyVal[6] = BPL; safetyVal[7] = BPR;
    pause(PAUSE_SAFETY);
  }
}

void TaskTelemetry(void *pvParameters) { // TASK: sends all telemetry; the only writer of PI_SERIAL
  (void) pvParameters;
  static char buf[100];
  int v[8];
  long left, right;
  int DFL, DFM, DFR, DRM;
  int aML_VP, aMR_VP, aU_BAT, aRS_OP, aI_ARD, aI_RPI;
  Serial.print("Time constant: "); Serial.print(portTICK_PERIOD_MS); Serial.println(".");
  Serial.println("Telemetry task: running.");

  while(1) {
    left = encL.getCnt();
    right = encR.getCnt();
    sprintf(buf, "{\"cmd\":\"enc\",\"val\":[%ld,%ld]}", left, right);
    PI_SERIAL.println(buf);

    taskENTER_CRITICAL(); // TaskSafety must not overwrite it while copying
    for (byte i = 0; i < 8; i++) { v[i] = safetyVal[i]; }
    taskEXIT_CRITICAL();
    sprintf(buf, "{\"cmd\":\"cliff\",\"val\":[%d,%d,%d,%d,%d,%d]}", v[0], v[1], v[2], v[3], v[4], v[5]);
    PI_SERIAL.println(buf);
    sprintf(buf, "{\"cmd\":\"bump\",\"val\":[%d,%d]}", v[6], v[7]);
    PI_SERIAL.println(buf);

    DFL = adcRead(DF_L);
    DFM = adcRead(DF_M);
    DFR = adcRead(DF_R);
    DRM = adcRead(DB_M);
    sprintf(buf, "{\"cmd\":\"dist\",\"val\":[%d,%d,%d,%d]}", DFL, DFM, DFR, DRM);
    PI_SERIAL.println(buf);

    aML_VP = adcRead(ML_VP);
    aMR_VP = adcRead(MR_VP);
    aU_BAT = adcRead(U_BAT);
    aRS_OP = adcRead(RS_OP);
    aI_ARD = adcRead(I_ARD);
    aI_RPI = adcRead(I_RPI);
    sprintf(buf, "{\"cmd\":\"pwr\",\"val\":[%d,%d,%d,%d,%d,%d]}", aU_BAT, aRS_OP, aI_ARD, aI_RPI, aML_VP, aMR_VP);
    PI_SERIAL.println(buf);

    pause(PAUSE_TELEMETRY);
  }
}

void TaskBlink(void *pvParameters) { // TASK: blinks LED1 (debug: if it blinks, the scheduler runs)
  (void) pvParameters;
  Serial.println("Blink task: running.");

  while(1) {
    led1.toggle();
    pause(PAUSE_BLINK);
  }
}

void TaskPower(void *pvParameters) { // TASK: ring startup effect, power button / pdn countdown, power off
  (void) pvParameters;
  int countdown = 0;
  Serial.println("Power task: running.");
  for(int i = 0; i <= 100; i++) { // startup effect: ring fades in and out in blue
    for(int j = 0; j < LED_RING; j++) { strip.setPixelColor(LED_RING_FIRST + j, 0, 0, i); }
    strip.show(); delay(5);
  }
  for(int i = 100; i >= 0; i--) {
    for(int j = 0; j < LED_RING; j++) { strip.setPixelColor(LED_RING_FIRST + j, 0, 0, i); }
    strip.show(); delay(5);
  }

  while(1) {
    if(digitalRead(PAR_BTN) || shutDown) {  // button held or pdn: one more red ring LED per step
      strip.setPixelColor(LED_RING_FIRST + countdown, 255, 0, 0);
      strip.show();
      countdown++;
      if(countdown >= LED_RING) {
        Serial.println("Powering down now.");
        for(int i = 255; i >= 0; i--) {
          strip.setBrightness(i);
          strip.show();
          delay(4);
        }
        mainPowerOff();
        while(1); // wait for the power to drop (stays here if JP1 is fitted)
      }
    }
    else {
      if(countdown != 0) { // button released before the end: cancel
        for(int i = 0; i < LED_RING; i++) { strip.setPixelColor(LED_RING_FIRST + i, 0, 0, 0); }
        strip.show();
        countdown = 0;
      }
    }
    pause(PAUSE_POWER);
  }
}
