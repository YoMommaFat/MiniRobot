#include "hal.h"
#include "motor.h"
#include <ArduinoJson.h>        // Arduino IDE library: "ArduinoJson by Benoit Blanchon"
#include <Arduino_FreeRTOS.h>   // Arduino IDE library: "FreeRTOS by Richard Barry"
#include <Adafruit_NeoPixel.h>  // Arduino IDE library: "Adafruit NeoPixel by Adafruit"
#include <util/atomic.h>        // ATOMIC_BLOCK (taskENTER_CRITICAL keeps SREG on the stack and breaks if the compiler moves SP inside)

// Periods in ms, whole multiples of the 16 ms tick (pause() rounds down to ticks)
#define PAUSE_RCV 16            // 1 tick: as often as possible because of the 64-byte RX buffer
#define PAUSE_SENSORS 96        // 6 ticks, ~10 Hz
#define PAUSE_MOTOR 16          // 1 tick: ramp and speed control period
#define PAUSE_TELEMETRY 96      // 6 ticks, ~10 Hz
#define PAUSE_BLINK 496         // 31 ticks
#define PAUSE_POWER 192         // 12 ticks; 12 steps = 2.3 s button hold to power off
#define LED2_FLASH 3            // LED2 flash length in ticks (48 ms)
#define MOT_MAX_MMS 250         // wheel speed command limit, mm/s (headroom below MOTOR_FREE_MMS for the controller)
#define RAMP_STEP 12            // target speed change per PAUSE_MOTOR, mm/s: 0 -> 250 in 336 ms
#define SPEED_WINDOW 4          // wheel speed measured over the last 4 periods (64 ms)
#define PI_KP 0.5               // speed controller gains, duty per mm/s (to be tuned)
#define PI_KI 5.0
#define MOT_TIMEOUT 500         // ms without a mot command: motors stop (the bridge resends every 200 ms)
#define CLIFF_THR 32            // cliff sensor ADC value below this = edge
#define ASSIST_BUMP 1           // assistMode bits (assist command: 0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL)
#define ASSIST_CLIFF 2

volatile bool shutDown = false; // set by the pdn command, starts the power-down countdown in TaskPower
volatile bool startupDone = false; // set by TaskPower after the startup effect; TaskReceive reads commands only then
volatile int motorCmdL = 0;     // motor command from the Pi; accessed only via set/getMotorCmd
volatile int motorCmdR = 0;
volatile TickType_t motorCmdTick = 0; // tick of the last motor command
volatile byte assistMode = 0;   // Motor Assist mode, ASSIST_* bits; OFF after power-on
// sensor value indices; the ADC channels first, in the order of adcPin[] in TaskSensors
enum { CFL, CFM, CFR, CRL, CRM, CRR, DFL, DFM, DFR, DBM, UBAT, RSOP, IARD, IRPI, MLVP, MRVP, BPL, BPR, FAULT, SENS_COUNT };
volatile int sensorVal[SENS_COUNT]; // latest TaskSensors readings; copied in ATOMIC_BLOCK
Led led1(LED1);                 // blinks at ~1 Hz while the scheduler runs (TaskBlink)
Led led2(LED2);                 // flashes on every valid command from the Pi
RotEnc_L encL;
RotEnc_R encR;
Adafruit_NeoPixel strip(LED_COUNT, L_DAT, NEO_GRB + NEO_KHZ800);

void setMotorCmd(int left, int right) { // store the motor command from the Pi (both motors at once)
  TickType_t now = xTaskGetTickCount();
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    motorCmdL = left;
    motorCmdR = right;
    motorCmdTick = now;
  }
}

void getMotorCmd(int &left, int &right) { // read the stored motor command; 0 after MOT_TIMEOUT without a new one
  TickType_t now = xTaskGetTickCount();
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    // signed: a command stored after "now" was taken gives a negative age, i.e. fresh
    if ((int16_t)(now - motorCmdTick) >= MOT_TIMEOUT / portTICK_PERIOD_MS) {
      motorCmdL = 0; // cleared, so the tick counter wrap cannot bring back an old command
      motorCmdR = 0;
    }
    left = motorCmdL;
    right = motorCmdR;
  }
}

void applyAssist(int &L, int &R, int &duty) { // TaskMotor: Motor Assist on the command, battery duty; from the latest sensor values
  int s[SENS_COUNT];
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { // TaskSensors must not overwrite it while copying
    for (byte i = 0; i < SENS_COUNT; i++) { s[i] = sensorVal[i]; }
  }
  byte mode = assistMode;
  // bumper (front): no forward travel, rotation kept (round body): subtract the rounded-up average
  if ((mode & ASSIST_BUMP) && ((s[BPL] == BUMP_ACTIVE) || (s[BPR] == BUMP_ACTIVE)) && (L + R > 0)) {
    int a = (L + R + 1) / 2;
    L -= a;
    R -= a;
  }
  // cliff, per wheel: the wheels are outside the sensors, so a wheel may not move toward the edge
  if (mode & ASSIST_CLIFF) {
    if ((L > 0) && ((s[CFL] < CLIFF_THR) || (s[CFM] < CLIFF_THR))) { L = 0; }
    if ((R > 0) && ((s[CFR] < CLIFF_THR) || (s[CFM] < CLIFF_THR))) { R = 0; }
    if ((L < 0) && ((s[CRL] < CLIFF_THR) || (s[CRM] < CLIFF_THR))) { L = 0; }
    if ((R < 0) && ((s[CRR] < CLIFF_THR) || (s[CRM] < CLIFF_THR))) { R = 0; }
  }
  duty = motorDutyMax(s[UBAT]);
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
  xTaskCreate(TaskSensors,"sensors",512, NULL, 3, NULL);      // 10.4 Hz: all sensors (only ADC user)
  xTaskCreate(TaskMotor,  "motor",  448, NULL, 3, NULL);      // 62.5 Hz: Motor Assist, ramp, wheel speed control, PWM output
  xTaskCreate(TaskReceive,"receive",512, NULL, 3, NULL);      // 62.5 Hz: receives the JSON commands
  xTaskCreate(TaskTelemetry,"telemetry",512, NULL, 2, NULL);  // 10.4 Hz: sends all telemetry (the only writer of PI_SERIAL)
  xTaskCreate(TaskPower,  "power",  512, NULL, 1, NULL);      // 5.2 Hz: ring startup effect, power button / pdn countdown, power off
  xTaskCreate(TaskBlink,  "blink",  192, NULL, 1, NULL);      // 2 Hz: toggles LED1, so it blinks at 1 Hz (debug)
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
  TickType_t flashStart = 0;
  Serial.println("Receive task: running.");
  while (!startupDone) { pause(PAUSE_RCV); } // the LED updates of the startup effect corrupt the incoming bytes
  char last = '\n';
  while (PI_SERIAL.available()) { last = PI_SERIAL.read(); } // drop what arrived meanwhile
  while (last != '\n') { // the flush cut a line: drop its rest, it arrives within a few ms
    if (PI_SERIAL.available()) { last = PI_SERIAL.read(); } else { pause(PAUSE_RCV); }
  }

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
        led2.on();
        flashStart = xTaskGetTickCount();
        command = doc["cmd"].as<String>();
        if (command != "mot") { // mot is not printed: it comes up to 20 times per second
          Serial.print("cmd = ");
          Serial.print(command);
          Serial.print(", ");
        }
        if (command == "mot") {
          pwmL = doc["val"][0].as<int>();
          pwmR = doc["val"][1].as<int>();
          pwmL = constrain(pwmL, -MOT_MAX_MMS, MOT_MAX_MMS); // wheel speeds in mm/s
          pwmR = constrain(pwmR, -MOT_MAX_MMS, MOT_MAX_MMS);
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
        else if (command == "assist") {
          assistMode = constrain(doc["val"].as<int>(), 0, 3);
          Serial.print("val = "); Serial.println(assistMode);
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
    if ((TickType_t)(xTaskGetTickCount() - flashStart) >= LED2_FLASH) { led2.off(); }
    pause(PAUSE_RCV);
  }
}

void TaskSensors(void *pvParameters) { // TASK: reads all sensors (the only ADC user)
  (void) pvParameters;
  static const byte adcPin[] = {CF_L, CF_M, CF_R, CR_L, CR_M, CR_R, DF_L, DF_M, DF_R, DB_M, U_BAT, RS_OP, I_ARD, I_RPI, ML_VP, MR_VP};
  int s[SENS_COUNT];
  Serial.println("Sensors task: running.");

  while(1) {
    for (byte i = 0; i < sizeof(adcPin); i++) { s[i] = analogRead(adcPin[i]); } // 16 x ~0.1 ms
    s[BPL] = digitalRead(BP_L);
    s[BPR] = digitalRead(BP_R);
    s[FAULT] = (digitalRead(ML_FT) == LOW) | ((digitalRead(MR_FT) == LOW) << 1); // bit 0 = left, bit 1 = right driver fault

    // only stored here; TaskMotor and TaskTelemetry use it, so this task never waits for the serial port
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      for (byte i = 0; i < SENS_COUNT; i++) { sensorVal[i] = s[i]; }
    }
    pause(PAUSE_SENSORS);
  }
}

void TaskMotor(void *pvParameters) { // TASK: Motor Assist, ramp, wheel speed PI control, PWM output
  (void) pvParameters;
  const float mmPerTick = PI * WHEEL_DIAM_MM / ENC_TICKS_REV;
  const float dt = PAUSE_MOTOR / 1000.0; // s
  long hist[2][SPEED_WINDOW + 1] = {{0}}; // encoder counts of the last periods, per wheel
  byte k = 0;                             // newest entry in hist
  int target[2] = {0, 0};                 // ramped target speed, mm/s
  bool stopped[2] = {true, true};         // last command was 0: the next ramp starts from the measured speed
  float integ[2] = {0, 0};                // integral part, duty
  int cmd[2], duty;
  TickType_t wake = xTaskGetTickCount();
  Serial.println("Motor task: running.");
  motorWake();

  while(1) {
    getMotorCmd(cmd[0], cmd[1]);
    applyAssist(cmd[0], cmd[1], duty); // the stored command is not overwritten
    long cnt[2] = {encL.getCnt(), encR.getCnt()};
    k = (k + 1) % (SPEED_WINDOW + 1);
    for (byte w = 0; w < 2; w++) { // w = MOTOR_L, MOTOR_R
      float speed = (cnt[w] - hist[w][k]) * mmPerTick / (SPEED_WINDOW * dt); // hist[w][k]: oldest entry
      hist[w][k] = cnt[w];
      if (cmd[w] == 0) {
        target[w] = 0; // stop without ramp: PWM 0 brakes the motor (slow decay, current stays in the bridge)
        stopped[w] = true;
      }
      else {
        if (stopped[w]) { target[w] = constrain((int)speed, -MOT_MAX_MMS, MOT_MAX_MMS); } // restart while rolling: ramp from the measured speed
        stopped[w] = false;
        target[w] += constrain(cmd[w] - target[w], -RAMP_STEP, RAMP_STEP);
      }
      float out = 0;
      if ((target[w] == 0) || (duty == 0)) {
        integ[w] = 0; // stopped: no creeping, no stored integral
      } else {
        float err = target[w] - speed;
        out = (float)target[w] * duty / MOTOR_FREE_MMS + PI_KP * err + integ[w]; // feedforward + PI
        if ((abs(out) < duty) || ((out > 0) != (err > 0))) { integ[w] += PI_KI * err * dt; } // anti-windup at the limit
        out = constrain(out, -duty, duty);
      }
      setMotorPwm(w, (int)out);
    }
    xTaskDelayUntil(&wake, PAUSE_MOTOR / portTICK_PERIOD_MS); // fixed period for the speed measurement
  }
}

void TaskTelemetry(void *pvParameters) { // TASK: sends all telemetry; the only writer of PI_SERIAL
  (void) pvParameters;
  static char buf[100];
  int v[SENS_COUNT];
  long left, right;
  Serial.println("Telemetry task: running.");

  while(1) {
    left = encL.getCnt();
    right = encR.getCnt();
    sprintf(buf, "{\"cmd\":\"enc\",\"val\":[%ld,%ld]}", left, right);
    PI_SERIAL.println(buf);

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { // TaskSensors must not overwrite it while copying
      for (byte i = 0; i < SENS_COUNT; i++) { v[i] = sensorVal[i]; }
    }
    sprintf(buf, "{\"cmd\":\"cliff\",\"val\":[%d,%d,%d,%d,%d,%d]}", v[CFL], v[CFM], v[CFR], v[CRL], v[CRM], v[CRR]);
    PI_SERIAL.println(buf);
    sprintf(buf, "{\"cmd\":\"bump\",\"val\":[%d,%d]}", v[BPL], v[BPR]);
    PI_SERIAL.println(buf);
    sprintf(buf, "{\"cmd\":\"dist\",\"val\":[%d,%d,%d,%d]}", v[DFL], v[DFM], v[DFR], v[DBM]);
    PI_SERIAL.println(buf);
    sprintf(buf, "{\"cmd\":\"pwr\",\"val\":[%d,%d,%d,%d,%d,%d]}", v[UBAT], v[RSOP], v[IARD], v[IRPI], v[MLVP], v[MRVP]);
    PI_SERIAL.println(buf);
    sprintf(buf, "{\"cmd\":\"stat\",\"val\":[%d,%d]}", assistMode, v[FAULT]);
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
  startupDone = true;
  Serial.println("System ready.");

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
