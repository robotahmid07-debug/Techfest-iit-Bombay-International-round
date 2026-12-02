/*
  TechFest car - Arduino Nano firmware
  Pi -> Nano : D,<steer -100..100>,<speed -100..100>,<stopCm>\n   (steer +ve = right)
               H\n (hello -> "R,1")   X\n (stop)
  Nano -> Pi : S,<front>,<left>,<right>,<speedPct>,<flags>\n  every 50 ms
               flags: bit0 = watchdog tripped, bit1 = front guard stopped the car
*/
#include <Servo.h>

// ---------------- PINS ----------------
#define L_EN   5    // PWM  (L298N #1 ENA)
#define L_IN1  4
#define L_IN2  7
#define R_EN   6    // PWM  (L298N #2 ENA)
#define R_IN1  8
#define R_IN2  12
#define SERVO_PIN 9
const uint8_t TRIG_PIN[3] = {2, A0, A2};   // 0=front 1=left 2=right
const uint8_t ECHO_PIN[3] = {3, A1, A3};

// ---------------- TUNABLE ----------------
const int   SERVO_CENTER = 90;     // deg when wheels point straight
const int   SERVO_RANGE  = 25;     // max deg each side (keep below mechanical limit!)
const bool  SERVO_INVERT = false;  // flip if +steer turns left
const bool  MOTOR_L_INVERT = false;
const bool  MOTOR_R_INVERT = false;
const int   MIN_PWM = 90;          // lowest PWM that reliably moves the car
const float DIFF_GAIN = 0.25;      // inner wheel slows by this fraction at full steer
const int   RAMP_STEP = 25;        // PWM change per 20 ms
const unsigned long WATCHDOG_MS = 350;
const unsigned long US_PERIOD_MS = 25;
const unsigned long TELEM_MS = 50;
const unsigned long TIMEOUT_US = 12000UL;   // ~2 m
const uint16_t NO_ECHO = 400;

// ---------------- STATE ----------------
Servo steerServo;
int cmdSteer = 0, cmdSpeed = 0, cmdStopCm = 12;
unsigned long lastCmd = 0, lastUs = 0, lastCtl = 0, lastTelem = 0;
uint16_t hist[3][3] = {{NO_ECHO,NO_ECHO,NO_ECHO},{NO_ECHO,NO_ECHO,NO_ECHO},{NO_ECHO,NO_ECHO,NO_ECHO}};
uint8_t  hIdx[3] = {0,0,0};
uint16_t dist[3] = {NO_ECHO, NO_ECHO, NO_ECHO};
const uint8_t SEQ[4] = {0,1,0,2};           // front is sampled twice as often
uint8_t seqIdx = 0;
float curL = 0, curR = 0;
uint8_t flags = 0;
int appliedPct = 0;

char buf[32]; uint8_t bn = 0;

uint16_t med3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return a > b ? a : b;
}

uint16_t pingCm(uint8_t i) {
  digitalWrite(TRIG_PIN[i], LOW);  delayMicroseconds(3);
  digitalWrite(TRIG_PIN[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN[i], LOW);
  unsigned long us = pulseIn(ECHO_PIN[i], HIGH, TIMEOUT_US);
  if (us == 0) return NO_ECHO;
  uint16_t cm = us / 58;
  return cm > NO_ECHO ? NO_ECHO : cm;
}

void sampleSensor(uint8_t i) {
  hist[i][hIdx[i]] = pingCm(i);
  hIdx[i] = (hIdx[i] + 1) % 3;
  dist[i] = med3(hist[i][0], hist[i][1], hist[i][2]);
}

void driveMotor(uint8_t en, uint8_t a, uint8_t b, bool inv, int v) {
  if (inv) v = -v;
  if (v > 0)      { digitalWrite(a, HIGH); digitalWrite(b, LOW);  analogWrite(en, constrain(v, 0, 255)); }
  else if (v < 0) { digitalWrite(a, LOW);  digitalWrite(b, HIGH); analogWrite(en, constrain(-v, 0, 255)); }
  else            { digitalWrite(a, HIGH); digitalWrite(b, HIGH); analogWrite(en, 255); }  // brake
}

int pctToPwm(int p) {
  if (abs(p) < 3) return 0;
  int m = MIN_PWM + (int)((long)(255 - MIN_PWM) * abs(p) / 100);
  return p > 0 ? m : -m;
}

void control(unsigned long now) {
  bool wd = (now - lastCmd) > WATCHDOG_MS;
  int sp = cmdSpeed, st = cmdSteer;
  flags = 0;
  if (wd) { sp = 0; st = 0; flags |= 1; }
  if (sp > 0 && cmdStopCm > 0 && dist[0] <= cmdStopCm) { sp = 0; flags |= 2; }
  appliedPct = sp;

  int ang = SERVO_CENTER + (SERVO_INVERT ? -1 : 1) * (st * SERVO_RANGE) / 100;
  steerServo.write(ang);

  int pwm = pctToPwm(sp);
  float f = 1.0 - DIFF_GAIN * abs(st) / 100.0;         // electronic differential
  float tL = pwm, tR = pwm;
  if (pwm > 0) { if (st > 0) tR = pwm * f; else if (st < 0) tL = pwm * f; }

  curL = (tL == 0) ? 0 : curL + constrain(tL - curL, -RAMP_STEP, RAMP_STEP);
  curR = (tR == 0) ? 0 : curR + constrain(tR - curR, -RAMP_STEP, RAMP_STEP);
  driveMotor(L_EN, L_IN1, L_IN2, MOTOR_L_INVERT, (int)curL);
  driveMotor(R_EN, R_IN1, R_IN2, MOTOR_R_INVERT, (int)curR);
  digitalWrite(LED_BUILTIN, wd ? HIGH : LOW);
}

void handleLine(char *s) {
  if (s[0] == 'D') {
    int a, b, c = 12;
    int k = sscanf(s + 2, "%d,%d,%d", &a, &b, &c);
    if (k >= 2) {
      cmdSteer = constrain(a, -100, 100);
      cmdSpeed = constrain(b, -100, 100);
      cmdStopCm = (k >= 3) ? constrain(c, 0, 100) : 12;
      lastCmd = millis();
    }
  } else if (s[0] == 'X') {
    cmdSpeed = 0; cmdSteer = 0; lastCmd = millis();
  } else if (s[0] == 'H') {
    Serial.println(F("R,1"));
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (bn > 0) { buf[bn] = 0; handleLine(buf); } bn = 0; }
    else if (bn < sizeof(buf) - 1) buf[bn++] = c;
    else bn = 0;
  }
}

void setup() {
  pinMode(L_EN, OUTPUT); pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_EN, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  for (uint8_t i = 0; i < 3; i++) { pinMode(TRIG_PIN[i], OUTPUT); pinMode(ECHO_PIN[i], INPUT); }
  steerServo.attach(SERVO_PIN);
  steerServo.write(SERVO_CENTER);
  driveMotor(L_EN, L_IN1, L_IN2, false, 0);
  driveMotor(R_EN, R_IN1, R_IN2, false, 0);
  Serial.begin(115200);
  Serial.println(F("R,1"));
  lastCmd = millis();
}

void loop() {
  unsigned long now = millis();
  readSerial();
  if (now - lastUs >= US_PERIOD_MS) { lastUs = now; sampleSensor(SEQ[seqIdx]); seqIdx = (seqIdx + 1) & 3; }
  if (now - lastCtl >= 20) { lastCtl = now; control(now); }
  if (now - lastTelem >= TELEM_MS) {
    lastTelem = now;
    Serial.print(F("S,")); Serial.print(dist[0]);
    Serial.print(','); Serial.print(dist[1]);
    Serial.print(','); Serial.print(dist[2]);
    Serial.print(','); Serial.print(appliedPct);
    Serial.print(','); Serial.println(flags);
  }
}
