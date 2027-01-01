#include "hal.h"
#include "motor.h"
#include <ArduinoJson.h>        // Arduino IDE library: "ArduinoJson by Benoit Blanchon"
#include <Arduino_FreeRTOS.h>   // Arduino IDE library: "FreeRTOS by Richard Barry"
#include <Adafruit_NeoPixel.h>  // Arduino IDE library: "Adafruit NeoPixel by Adafruit"
#include <util/atomic.h>        // ATOMIC_BLOCK (taskENTER_CRITICAL keeps SREG on the stack and breaks if the compiler moves SP inside)

// Periods in ms, whole multiples of the 16 ms tick (pause() rounds down to ticks)
// All times below are nominal: the tick runs on the WDT oscillator, ~18.3 ms here, so real periods are ~14% longer
#define PAUSE_RCV 16            // 1 tick: as often as possible because of the 64-byte RX buffer
#define PAUSE_SENSORS 96        // 6 ticks, ~10 Hz
#define PAUSE_MOTOR 16          // 1 tick: ramp and speed control period
#define PAUSE_TELEMETRY 96      // 6 ticks, ~10 Hz
#define PAUSE_BLINK 496         // 31 ticks
#define PAUSE_POWER 96          // 6 ticks; the button countdown steps every second period: 12 steps = 2.3 s hold to power off
#define SHUTDOWN_MS 30000       // button shutdown: the Pi gets this long to shut down before power off (measured: 12 s or more incl. the bridge delay)
#define LED2_FLASH 3            // LED2 flash length in ticks (48 ms)
#define MOT_MAX_MMS 250         // wheel speed command limit, mm/s (headroom below MOTOR_FREE_MMS for the controller)
#define RAMP_STEP 24            // target speed change per PAUSE_MOTOR, mm/s: 0 -> 250 in ~190 ms
#define SPEED_WINDOW 4          // wheel speed measured over the last 4 periods (~73 ms, real time from micros())
#define PI_KP 7.4               // speed controller gains in motor voltage, independent of the battery: mV per mm/s
#define PI_KI 35                // mV per mm/s per s (SIMC gave 210: overshoot from the integral during the ramp)
#define TUNE_ON 62              // tuning tests: ticks per step (~1 s)
#define TUNE_OFF 31             // open-loop test: ticks with PWM 0 after each step (~0.5 s)
#define MOT_TIMEOUT 500         // ms without a mot command: motors stop (the bridge resends every 200 ms)
#define CLIFF_THR 32            // cliff sensor ADC value below this = edge
#define ASSIST_BUMP 1           // assistMode bits (assist command: 0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL)
#define ASSIST_CLIFF 2

volatile bool shutDown = false; // shutdown in progress (TaskPower): motors asleep, ring animation, power off at the deadline
volatile byte pdnReq = 0;       // pdn command from the Pi: seconds until power off (0 = none); TaskReceive -> TaskPower
volatile bool pdnNotify = false; // button shutdown started: TaskTelemetry tells the Pi to shut down
volatile bool startupDone = false; // set by TaskPower after the startup effect; TaskReceive reads commands only then
volatile bool estop = false;    // E-STOP from the Pi: motors held at 0 and the ring red until released (estop command)
volatile int motorCmdL = 0;     // motor command from the Pi; accessed only via set/getMotorCmd
volatile int motorCmdR = 0;
volatile TickType_t motorCmdTick = 0; // tick of the last motor command
volatile byte assistMode = 0;   // Motor Assist mode, ASSIST_* bits; OFF after power-on
volatile char tuneReq = 0;      // console key for TaskMotor: 'o' open-loop test, 'c' closed-loop test, 'x' stop
const int TUNE_MV[] = {300, 500, 700, 1000, 1500, 2000, 3000, 4000, 5000, 6000}; // open-loop steps: motor voltage, mV, forward then backward
const int TUNE_MMS[] = {20, 50, 100, 250, 0, 100, -100, 0, -250, 250, 0};        // closed-loop steps: target speed, mm/s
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
  xTaskCreate(TaskSensors,"sensors",512, NULL, 2, NULL);      // 10.4 Hz: all sensors (only ADC user)
  xTaskCreate(TaskMotor,  "motor",  512, NULL, 3, NULL);      // 62.5 Hz: Motor Assist, ramp, wheel speed control, PWM output
  xTaskCreate(TaskReceive,"receive",512, NULL, 3, NULL);      // 62.5 Hz: receives the JSON commands
  xTaskCreate(TaskTelemetry,"telemetry",512, NULL, 2, NULL);  // 10.4 Hz: sends all telemetry (the only writer of PI_SERIAL)
  xTaskCreate(TaskPower,  "power",  512, NULL, 1, NULL);      // 10.4 Hz: ring startup effect, power button, shutdown, power off
  xTaskCreate(TaskBlink,  "blink",  192, NULL, 1, NULL);      // 2 Hz: toggles LED1, so it blinks at 1 Hz (debug)
  vTaskStartScheduler(); // from here on the RTOS is in charge
}

void loop() {
}

void TaskReceive(void *pvParameters) { // TASK: receives the JSON commands
  (void) pvParameters;
  long color;
  int speedL, speedR, time;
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
  while (Serial.available()) { Serial.read(); } // drop the esp-link boot noise: a stray 'o' or 'c' would start a tuning test
  while (last != '\n') { // the flush cut a line: drop its rest, it arrives within a few ms
    if (PI_SERIAL.available()) { last = PI_SERIAL.read(); } else { pause(PAUSE_RCV); }
  }

  while (1) {
    while (Serial.available()) { // console keys (esp-link): tuning tests in TaskMotor
      char key = Serial.read();
      if ((key == 'o') || (key == 'c')) { tuneReq = key; }
      else if (key > ' ') { tuneReq = 'x'; } // any other key stops a running test
    }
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
          speedL = doc["val"][0].as<int>();
          speedR = doc["val"][1].as<int>();
          speedL = constrain(speedL, -MOT_MAX_MMS, MOT_MAX_MMS); // wheel speeds in mm/s
          speedR = constrain(speedR, -MOT_MAX_MMS, MOT_MAX_MMS);
          setMotorCmd(speedL, speedR);
        }
        else if (command == "led") { // both LEDs, one update
          color = doc["val"].as<long>();
          Serial.print("val = "); Serial.println(color);
          strip.setPixelColor(LED_LEFT, color); strip.setPixelColor(LED_RIGHT, color); strip.show();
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
        else if (command == "estop") {
          estop = (doc["val"].as<int>() != 0);
          Serial.print("val = "); Serial.println(estop);
        }
        else if (command == "pdn") {
          time = doc["val"].as<int>();
          Serial.print("val = "); Serial.println(time);
          pdnReq = constrain((time + 999) / 1000, 1, 255); // TaskPower starts the shutdown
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

void tuneHeader(char mode, int duty) { // tuning test start: battery state and CSV columns
  if (mode == 0) { Serial.println("TUNE stopped"); return; }
  Serial.print(mode == 'o' ? "TUNE open loop" : "TUNE closed loop");
  Serial.print(", duty at 6 V = "); Serial.println(duty);
  Serial.println(mode == 'o' ? "ms,duty,ticksL,ticksR" : "ms,targetL,targetR,speedL,speedR,dutyL,dutyR");
}

void TaskMotor(void *pvParameters) { // TASK: Motor Assist, ramp, wheel speed PI control, PWM output
  (void) pvParameters;
  const float mmPerTick = PI * WHEEL_DIAM_MM / ENC_TICKS_REV;
  long hist[2][SPEED_WINDOW] = {{0}};     // encoder counts of the last periods, per wheel
  unsigned long histT[SPEED_WINDOW] = {}; // micros() of these readings: the tick runs on the WDT oscillator (~18 ms, not 16)
  byte k = 0;                             // entry to overwrite next: the oldest
  int target[2] = {0, 0};                 // ramped target speed, mm/s
  bool stopped[2] = {true, true};         // last command was 0: the next ramp starts from the measured speed
  float integ[2] = {0, 0};                // integral part, mV
  int cmd[2], duty;
  char tune = 0;                          // running tuning test: 'o' open loop, 'c' closed loop
  int tuneT = 0;                          // ticks since the test started
  unsigned long tuneStart = 0;            // millis() at the test start (crystal time, the tick runs on the WDT oscillator)
  long prevCnt[2] = {0, 0};               // encoder counts of the previous period, for the test output
  TickType_t wake = xTaskGetTickCount();
  unsigned long lastT = micros();         // micros() of the previous period, for the integral
  Serial.println("Motor task: running.");
  motorWake();

  while(1) {
    getMotorCmd(cmd[0], cmd[1]);
    applyAssist(cmd[0], cmd[1], duty); // the stored command is not overwritten
    char req = tuneReq;
    if (req) {
      tuneReq = 0;
      if ((req != 'x') || tune) { // a stop key only matters while a test runs (esp-link boot noise)
        tune = (req == 'x') ? 0 : req;
        tuneT = 0;
        tuneStart = millis();
        tuneHeader(tune, duty);
      }
    }
    int tuneOut = 0; // open-loop test: duty of this period
    if (tune == 'o') {
      const int n = sizeof(TUNE_MV) / sizeof(TUNE_MV[0]);
      int step = tuneT / (TUNE_ON + TUNE_OFF);
      if (step >= 2 * n) { tune = 0; Serial.println("TUNE end"); }
      else if (tuneT % (TUNE_ON + TUNE_OFF) < TUNE_ON) { tuneOut = (step < n ? 1L : -1L) * duty * TUNE_MV[step % n] / MOTOR_MV; }
    }
    else if (tune == 'c') { // the Pi command and Motor Assist are replaced by the test targets
      int step = tuneT / TUNE_ON;
      if (step >= (int)(sizeof(TUNE_MMS) / sizeof(TUNE_MMS[0]))) { tune = 0; Serial.println("TUNE end"); }
      else { cmd[0] = cmd[1] = TUNE_MMS[step]; }
    }
    if (estop) { // E-STOP: no motion at all, a running test is stopped too
      if (tune) { tune = 0; tuneHeader(0, duty); }
      cmd[0] = cmd[1] = 0;
    }
    long cnt[2] = {encL.getCnt(), encR.getCnt()};
    unsigned long now = micros();
    float dt = (now - lastT) * 1e-6; // real length of this period, s
    lastT = now;
    int spd[2], pwm[2]; // test output
    k = (k + 1) % SPEED_WINDOW;
    float win = (now - histT[k]) * 1e-6; // real time since the oldest reading, s
    histT[k] = now;
    for (byte w = 0; w < 2; w++) { // w = MOTOR_L, MOTOR_R
      float speed = (cnt[w] - hist[w][k]) * mmPerTick / win; // hist[w][k]: count SPEED_WINDOW periods ago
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
      if (tune == 'o') {
        out = tuneOut; // open loop: no ramp, no controller
        target[w] = 0;
        stopped[w] = true;
        integ[w] = 0;
      }
      else if ((target[w] == 0) || (duty == 0)) {
        integ[w] = 0; // stopped: no creeping, no stored integral
      } else {
        float err = target[w] - speed;
        float ff = MOTOR_DEAD_MV + abs(target[w]) * (float)MOTOR_MV / MOTOR_FREE_MMS; // feedforward, mV
        float mv = (target[w] > 0 ? ff : -ff) + PI_KP * err + integ[w];                 // + PI, motor voltage
        if ((target[w] == cmd[w]) && ((abs(mv) < MOTOR_MV) || ((mv > 0) != (err > 0)))) { integ[w] += PI_KI * err * dt; } // no integration during the ramp or at the limit
        out = constrain(mv, -MOTOR_MV, MOTOR_MV) * duty / MOTOR_MV; // mV -> duty at the present battery voltage
      }
      setMotorPwm(w, (int)out);
      spd[w] = (int)speed;
      pwm[w] = (int)out;
    }
    if (tune) { // one CSV line per period
      Serial.print(millis() - tuneStart); Serial.print(',');
      if (tune == 'o') { // duty, encoder ticks in this period
        Serial.print(pwm[0]); Serial.print(','); Serial.print(cnt[0] - prevCnt[0]); Serial.print(',');
        Serial.println(cnt[1] - prevCnt[1]);
      }
      else { // target, measured speed (SPEED_WINDOW periods), duty
        Serial.print(target[0]); Serial.print(','); Serial.print(target[1]); Serial.print(',');
        Serial.print(spd[0]); Serial.print(','); Serial.print(spd[1]); Serial.print(',');
        Serial.print(pwm[0]); Serial.print(','); Serial.println(pwm[1]);
      }
      tuneT++;
    }
    prevCnt[0] = cnt[0];
    prevCnt[1] = cnt[1];
    xTaskDelayUntil(&wake, PAUSE_MOTOR / portTICK_PERIOD_MS); // fixed control period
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
    sprintf(buf, "{\"cmd\":\"stat\",\"val\":[%d,%d,%d]}", assistMode, v[FAULT], estop ? 1 : 0);
    PI_SERIAL.println(buf);
    if (pdnNotify) { // repeated until power off: the bridge reacts to the first one
      sprintf(buf, "{\"cmd\":\"pdn\",\"val\":%ld}", (long)SHUTDOWN_MS);
      PI_SERIAL.println(buf);
    }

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

void beginShutdown(unsigned long ms) { // TaskPower: motors asleep, power off after ms
  shutDown = true;
  motorSleep();
  Serial.print("Shutting down: power off in "); Serial.print(ms); Serial.println(" ms.");
}

void TaskPower(void *pvParameters) { // TASK: ring startup effect, power button countdown, shutdown, power off
  (void) pvParameters;
  int countdown = 0;
  bool btnStep = true;         // the button countdown steps only every second period
  byte spin = 0;               // ring LED lit during the shutdown animation
  bool ringEstop = false;      // the ring shows the E-STOP (red); redrawn only on change
  unsigned long offAt = 0;     // millis() of the power off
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
    byte req = pdnReq;
    if (req && !shutDown) { // the Pi is shutting down (AI tool, web UI)
      pdnReq = 0;
      offAt = millis() + req * 1000UL;
      beginShutdown(req * 1000UL);
    }
    if (shutDown) { // an orange LED goes round the ring until the power off; the button is ignored
      for(int i = 0; i < LED_RING; i++) { strip.setPixelColor(LED_RING_FIRST + i, i == spin ? strip.Color(255, 80, 0) : 0); }
      strip.show();
      spin = (spin + 1) % LED_RING;
      if ((long)(millis() - offAt) >= 0) { // deadline: all LEDs off, then the self power hold is released
        Serial.println("Powering down now.");
        strip.clear();
        strip.show();
        mainPowerOff();
        while(1); // wait for the power to drop (stays here if JP1 is fitted)
      }
    }
    else if (digitalRead(PAR_BTN)) { // button held: one more red ring LED every second period
      if (btnStep) {
        strip.setPixelColor(LED_RING_FIRST + countdown, 255, 0, 0);
        strip.show();
        countdown++;
        if (countdown >= LED_RING) { // held to the end: the Pi is told to shut down
          offAt = millis() + SHUTDOWN_MS;
          pdnNotify = true;
          beginShutdown(SHUTDOWN_MS);
        }
      }
      btnStep = !btnStep;
    }
    else if (countdown != 0) { // button released before the end: cancel
      for(int i = 0; i < LED_RING; i++) { strip.setPixelColor(LED_RING_FIRST + i, 0, 0, 0); }
      strip.show();
      countdown = 0;
      btnStep = true; // the next press lights its first LED at once
      ringEstop = false; // the ring was cleared: an active E-STOP is drawn again below
    }
    if (!shutDown && (countdown == 0) && (estop != ringEstop)) { // E-STOP: whole ring red, dark when released
      for(int i = 0; i < LED_RING; i++) { strip.setPixelColor(LED_RING_FIRST + i, estop ? strip.Color(128, 0, 0) : 0); }
      strip.show();
      ringEstop = estop;
    }
    pause(PAUSE_POWER);
  }
}
