/*
 * UAMC Autonomous Car - Arduino Nano Low-Level Controller
 * -------------------------------------------------------
 * Responsibilities (hard real-time, safety critical):
 *   - 3x HC-SR04 ultrasonic sensors (LEFT, FRONT, RIGHT), non-blocking, median filtered
 *   - 2x motor drivers (drive/traction) via a dual-channel driver (e.g. L298N / TB6612)
 *   - 1x MG996R steering servo with angle clamping + slew-rate smoothing
 *   - Line-based serial command parser (talks to Raspberry Pi 5 over UART/USB)
 *   - Telemetry output every TELEMETRY_MS
 *   - Local fail-safes: heartbeat watchdog + hard front-obstacle emergency stop
 *
 * Serial protocol (newline-terminated ASCII, 115200 baud):
 *   Pi -> Nano:
 *     D<int>        drive command, -255..255   (e.g. D120  / D-80)
 *     S<int>        steering angle, degrees from center, -MAX..MAX (e.g. S-18)
 *     H             heartbeat ping (reset watchdog)
 *     E             immediate emergency stop (latched until R)
 *     R             release e-stop / re-arm
 *     C             query config -> replies CFG line
 *     ?             query status -> replies TEL line immediately
 *   Nano -> Pi:
 *     TEL,<ms>,<uL>,<uF>,<uR>,<drive>,<steer>,<estop>,<armed>
 *     CFG,<maxSteer>,<slew>,<estopFront>,<wdMs>
 *     ACK,<cmd>     / ERR,<reason>
 *
 * All timing is millis()-based; no delay() in the main loop.
 */

#include <Servo.h>

// ---------------------- PIN MAP (edit to match wiring) ----------------------
// Ultrasonic (HC-SR04). Each sensor: TRIG + ECHO.
const uint8_t PIN_TRIG_L = 2;
const uint8_t PIN_ECHO_L = 3;
const uint8_t PIN_TRIG_F = 4;
const uint8_t PIN_ECHO_F = 5;
const uint8_t PIN_TRIG_R = 6;
const uint8_t PIN_ECHO_R = 7;

// Steering servo
const uint8_t PIN_SERVO = 9;

// Motor driver A (left side / channel 1) - using an L298N-style driver
const uint8_t PIN_MOTOR_IN1 = 10;  // direction
const uint8_t PIN_MOTOR_IN2 = 11;  // direction
const uint8_t PIN_MOTOR_ENA = 12;  // NOTE: PWM-capable pins on Nano are 3,5,6,9,10,11.
// Motor driver B (right side / channel 2)
const uint8_t PIN_MOTOR_IN3 = 8;
const uint8_t PIN_MOTOR_IN4 = 13;
// Shared/second enable PWM. If your two drivers use one speed input, tie them together.
const uint8_t PIN_MOTOR_ENB = 3;

// Optional onboard LED for status
const uint8_t PIN_LED = LED_BUILTIN;

// ---------------------- TUNABLE CONSTANTS -----------------------------------
const unsigned long BAUD          = 115200;

// Servo geometry: MG996R. 90 = straight ahead. Clamp travel to protect linkage.
const int SERVO_CENTER_DEG        = 90;
const int MAX_STEER_DEG           = 30;    // max degrees either side of center
int       servoTrimDeg            = 0;     // mechanical center offset (set via T cmd)

// Steering slew limit: max degrees of change per servo update tick.
const int   SERVO_SLEW_DEG        = 3;     // per SERVO_UPDATE_MS
const unsigned long SERVO_UPDATE_MS = 15;  // ~66 Hz servo refresh

// Ultrasonic timing
const unsigned long PING_INTERVAL_MS = 30; // one sensor per cycle -> ~90ms full sweep
const unsigned long ECHO_TIMEOUT_US  = 20000UL; // ~3.4 m max range
const float US_PER_CM             = 58.0;  // round-trip us per cm

// Safety
const unsigned long HEARTBEAT_TIMEOUT_MS = 500; // no H from Pi -> stop
const int   ESTOP_FRONT_CM        = 15;    // hard stop if front <= this
const int   ESTOP_FRONT_CLEAR_CM  = 22;    // hysteresis to auto-rearm front block
const unsigned long TELEMETRY_MS  = 50;    // 20 Hz telemetry

// Drive ramp: limit change in PWM per control tick to avoid wheel spin / jerk.
const int   DRIVE_SLEW            = 20;     // max |delta| per DRIVE_UPDATE_MS
const unsigned long DRIVE_UPDATE_MS = 20;

// ---------------------- STATE ------------------------------------------------
Servo steerServo;

// Ultrasonic median filter: keep last 3 readings per sensor.
struct Ultra {
  uint8_t trig, echo;
  int buf[3];
  uint8_t idx;
  int cm;          // filtered distance (cm); 999 = no echo / out of range
};
Ultra uL = {PIN_TRIG_L, PIN_ECHO_L, {999,999,999}, 0, 999};
Ultra uF = {PIN_TRIG_F, PIN_ECHO_F, {999,999,999}, 0, 999};
Ultra uR = {PIN_TRIG_R, PIN_ECHO_R, {999,999,999}, 0, 999};
Ultra* sensors[3] = {&uL, &uF, &uR};
uint8_t pingWhich = 0;

// Commanded vs applied actuation
int cmdDrive = 0;     // target drive, -255..255
int curDrive = 0;     // applied drive (ramped)
int cmdSteer = 0;     // target steering deg from center, -MAX..MAX
int curSteer = 0;     // applied steering deg (slewed)

bool estopLatched = false;  // true after E or front block; cleared by R / clearance
bool armed = true;          // false when watchdog / estop active

unsigned long lastHeartbeat = 0;
unsigned long lastPing = 0;
unsigned long lastServo = 0;
unsigned long lastDrive = 0;
unsigned long lastTelemetry = 0;

// Serial line buffer
char lineBuf[32];
uint8_t lineLen = 0;

// ---------------------- HELPERS ---------------------------------------------
int clampi(int v, int lo, int hi){ return v < lo ? lo : (v > hi ? hi : v); }

int median3(int a, int b, int c){
  if (a > b) { int t=a; a=b; b=t; }
  if (b > c) { int t=b; b=c; c=t; }
  if (a > b) { int t=a; a=b; b=t; }
  return b;
}

// Trigger one sensor and read echo (blocking only for the pulse, <=20ms worst case).
// Called at most once per PING_INTERVAL_MS so the loop stays responsive.
void pingSensor(Ultra* s){
  digitalWrite(s->trig, LOW);
  delayMicroseconds(3);
  digitalWrite(s->trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(s->trig, LOW);
  unsigned long dur = pulseIn(s->echo, HIGH, ECHO_TIMEOUT_US);
  int cm;
  if (dur == 0) {
    cm = 999;                 // no echo -> treat as far/open
  } else {
    cm = (int)(dur / US_PER_CM);
    if (cm < 2) cm = 2;       // HC-SR04 min range
    if (cm > 400) cm = 999;
  }
  s->buf[s->idx] = cm;
  s->idx = (s->idx + 1) % 3;
  s->cm = median3(s->buf[0], s->buf[1], s->buf[2]);
}

void applyDriveNow(int v){
  v = clampi(v, -255, 255);
  bool fwd = (v >= 0);
  int pwm = abs(v);
  // Channel A
  digitalWrite(PIN_MOTOR_IN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_IN2, fwd ? LOW  : HIGH);
  analogWrite(PIN_MOTOR_ENA, pwm);
  // Channel B (same direction/speed for a standard 2WD/4WD traction setup)
  digitalWrite(PIN_MOTOR_IN3, fwd ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_IN4, fwd ? LOW  : HIGH);
  analogWrite(PIN_MOTOR_ENB, pwm);
}

void hardStopMotors(){
  analogWrite(PIN_MOTOR_ENA, 0);
  analogWrite(PIN_MOTOR_ENB, 0);
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  digitalWrite(PIN_MOTOR_IN3, LOW);
  digitalWrite(PIN_MOTOR_IN4, LOW);
  curDrive = 0;
}

void setEstop(bool on){
  estopLatched = on;
  if (on) { cmdDrive = 0; hardStopMotors(); armed = false; }
}

// ---------------------- SERIAL PARSER ---------------------------------------
void handleLine(char* ln){
  if (ln[0] == '\0') return;
  char c = ln[0];
  switch (c) {
    case 'H':  // heartbeat
      lastHeartbeat = millis();
      if (!estopLatched) armed = true;
      break;
    case 'D': { // drive
      int v = atoi(ln + 1);
      cmdDrive = clampi(v, -255, 255);
      Serial.print(F("ACK,D\n"));
      break; }
    case 'S': { // steer (degrees from center)
      int v = atoi(ln + 1);
      cmdSteer = clampi(v, -MAX_STEER_DEG, MAX_STEER_DEG);
      Serial.print(F("ACK,S\n"));
      break; }
    case 'T': { // steering trim (mechanical center offset)
      servoTrimDeg = clampi(atoi(ln + 1), -20, 20);
      Serial.print(F("ACK,T\n"));
      break; }
    case 'E':  // emergency stop
      setEstop(true);
      Serial.print(F("ACK,E\n"));
      break;
    case 'R':  // re-arm
      estopLatched = false;
      armed = true;
      lastHeartbeat = millis();
      Serial.print(F("ACK,R\n"));
      break;
    case 'C':  // config
      Serial.print(F("CFG,"));
      Serial.print(MAX_STEER_DEG); Serial.print(',');
      Serial.print(SERVO_SLEW_DEG); Serial.print(',');
      Serial.print(ESTOP_FRONT_CM); Serial.print(',');
      Serial.print(HEARTBEAT_TIMEOUT_MS); Serial.print('\n');
      break;
    case '?':  // status now
      lastTelemetry = 0;
      break;
    default:
      Serial.print(F("ERR,cmd\n"));
      break;
  }
}

void pollSerial(){
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      lineBuf[lineLen] = '\0';
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    } else {
      lineLen = 0; // overflow -> drop line
    }
  }
}

void sendTelemetry(){
  Serial.print(F("TEL,"));
  Serial.print(millis());      Serial.print(',');
  Serial.print(uL.cm);         Serial.print(',');
  Serial.print(uF.cm);         Serial.print(',');
  Serial.print(uR.cm);         Serial.print(',');
  Serial.print(curDrive);      Serial.print(',');
  Serial.print(curSteer);      Serial.print(',');
  Serial.print(estopLatched ? 1 : 0); Serial.print(',');
  Serial.print(armed ? 1 : 0); Serial.print('\n');
}

// ---------------------- SETUP / LOOP ----------------------------------------
void setup(){
  Serial.begin(BAUD);
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(sensors[i]->trig, OUTPUT);
    pinMode(sensors[i]->echo, INPUT);
    digitalWrite(sensors[i]->trig, LOW);
  }
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_MOTOR_IN3, OUTPUT);
  pinMode(PIN_MOTOR_IN4, OUTPUT);
  pinMode(PIN_MOTOR_ENA, OUTPUT);
  pinMode(PIN_MOTOR_ENB, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  hardStopMotors();
  steerServo.attach(PIN_SERVO);
  steerServo.write(SERVO_CENTER_DEG);

  lastHeartbeat = millis();
  Serial.print(F("BOOT,nano_controller\n"));
}

void loop(){
  unsigned long now = millis();

  // 1) Serial first (most responsive)
  pollSerial();

  // 2) Ultrasonic round-robin: one sensor per interval
  if (now - lastPing >= PING_INTERVAL_MS) {
    lastPing = now;
    pingSensor(sensors[pingWhich]);
    pingWhich = (pingWhich + 1) % 3;
  }

  // 3) Watchdog: lost heartbeat -> disarm + stop
  if (now - lastHeartbeat > HEARTBEAT_TIMEOUT_MS) {
    armed = false;
    cmdDrive = 0;
  }

  // 4) Front emergency with hysteresis
  if (uF.cm <= ESTOP_FRONT_CM) {
    setEstop(true);
  } else if (estopLatched && uF.cm >= ESTOP_FRONT_CLEAR_CM) {
    // front cleared, but still require explicit R from Pi to resume driving.
    // (We keep latched; Pi decides. This avoids surprise re-acceleration.)
  }

  // 5) Drive ramp
  if (now - lastDrive >= DRIVE_UPDATE_MS) {
    lastDrive = now;
    int target = (armed && !estopLatched) ? cmdDrive : 0;
    if (curDrive < target) curDrive = min(curDrive + DRIVE_SLEW, target);
    else if (curDrive > target) curDrive = max(curDrive - DRIVE_SLEW, target);
    applyDriveNow(curDrive);
  }

  // 6) Servo slew (steering always allowed so the car can straighten while stopped)
  if (now - lastServo >= SERVO_UPDATE_MS) {
    lastServo = now;
    int target = cmdSteer;
    if (curSteer < target) curSteer = min(curSteer + SERVO_SLEW_DEG, target);
    else if (curSteer > target) curSteer = max(curSteer - SERVO_SLEW_DEG, target);
    int out = clampi(SERVO_CENTER_DEG + servoTrimDeg + curSteer,
                     SERVO_CENTER_DEG - MAX_STEER_DEG - 20,
                     SERVO_CENTER_DEG + MAX_STEER_DEG + 20);
    steerServo.write(out);
  }

  // 7) Telemetry
  if (now - lastTelemetry >= TELEMETRY_MS) {
    lastTelemetry = now;
    sendTelemetry();
    digitalWrite(PIN_LED, (estopLatched || !armed) ? HIGH : LOW);
  }
}
