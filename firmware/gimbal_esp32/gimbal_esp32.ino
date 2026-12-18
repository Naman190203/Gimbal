/*
 * gimbal_esp32.ino  -  "dumb I/O" firmware for the 3-DOF gimbal
 *
 *   MPU6050 --I2C--> ESP32 --USB serial--> PC (ROS 2)
 *   PC --USB serial--> ESP32 --PWM--> 3x SG90
 *
 * The ESP32 does NO filtering and NO control. It only:
 *   1. reads raw MPU6050 counts at 100 Hz and streams them,
 *   2. moves the servos to the angles the PC asks for,
 *   3. centres the servos if the PC goes silent (watchdog).
 *
 * Protocol (ASCII, one message per line, '\n' terminated)
 *   ESP32 -> PC :  I,<micros>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>     raw int16 counts
 *                  # <text>                                      debug (PC ignores)
 *   PC -> ESP32 :  S,<roll_deg>,<pitch_deg>,<yaw_deg>            servo angles 0..180
 *
 * MPU6050 settings: accel +-2 g (16384 LSB/g), gyro +-500 dps (65.5 LSB/dps),
 *                   digital low-pass filter 44 Hz.
 *
 * Arduino IDE setup:
 *   - Board package: "esp32 by Espressif" (2.x or 3.x both work)
 *   - Library Manager: install "ESP32Servo"
 *   - Board: "ESP32 Dev Module", Upload speed 921600, Serial Monitor NOT open while running ROS.
 *
 * Wiring:
 *   MPU6050  VCC->3V3  GND->GND  SDA->GPIO21  SCL->GPIO22  AD0->GND (address 0x68)
 *   Servo signal: roll->GPIO25, pitch->GPIO26, yaw->GPIO27
 *   Servo power : separate 5 V supply (>=2 A), its GND joined to ESP32 GND.
 *                 Put a 470-1000 uF capacitor across the servo supply.
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>

// ------------------------- configuration ---------------------------------
static const int      PIN_SDA        = 21;
static const int      PIN_SCL        = 22;
static const int      SERVO_PIN[3]   = {25, 26, 27};   // roll, pitch, yaw
static const uint8_t  MPU_ADDR       = 0x68;
static const uint32_t BAUD           = 460800;         // must match serial_bridge 'baud'
static const uint32_t IMU_PERIOD_US  = 10000;          // 100 Hz
static const uint32_t CMD_TIMEOUT_MS = 1000;           // centre servos if PC silent this long
static const float    CENTER_DEG     = 90.0f;
static const float    HARD_MIN_DEG   = 10.0f;          // never command beyond these
static const float    HARD_MAX_DEG   = 170.0f;
static const int      PULSE_MIN_US   = 500;            // SG90: ~500..2400 us = 0..180 deg
static const int      PULSE_MAX_US   = 2400;
// --------------------------------------------------------------------------

Servo servos[3];
float targetDeg[3] = {CENTER_DEG, CENTER_DEG, CENTER_DEG};
uint32_t lastCmdMs = 0;
uint32_t nextImuUs = 0;
bool     mpuOk     = false;

char    lineBuf[96];
uint8_t lineLen = 0;

// ---------------------------- MPU6050 -------------------------------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)MPU_ADDR, (size_t)n, true) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool mpuInit() {
  uint8_t who = 0;
  if (!mpuRead(0x75, &who, 1)) return false;           // WHO_AM_I
  Serial.printf("# MPU WHO_AM_I = 0x%02X\n", who);      // 0x68 genuine, clones: 0x70/0x72/0x98
  bool ok = true;
  ok &= mpuWrite(0x6B, 0x01);   // PWR_MGMT_1: wake up, clock = gyro X PLL
  delay(100);
  ok &= mpuWrite(0x1A, 0x03);   // CONFIG: DLPF 44 Hz accel / 42 Hz gyro
  ok &= mpuWrite(0x19, 0x00);   // SMPLRT_DIV: 1 kHz internal rate (we poll at 100 Hz)
  ok &= mpuWrite(0x1B, 0x08);   // GYRO_CONFIG: +-500 dps
  ok &= mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: +-2 g
  return ok;
}

// ---------------------------- servos --------------------------------------
void writeServo(int i, float deg) {
  if (deg < HARD_MIN_DEG) deg = HARD_MIN_DEG;
  if (deg > HARD_MAX_DEG) deg = HARD_MAX_DEG;
  int us = PULSE_MIN_US + (int)((deg / 180.0f) * (PULSE_MAX_US - PULSE_MIN_US));
  servos[i].writeMicroseconds(us);
}

void applyTargets() {
  for (int i = 0; i < 3; i++) writeServo(i, targetDeg[i]);
}

// ---------------------------- serial in -----------------------------------
void handleLine(char *s) {
  // expected:  S,<roll>,<pitch>,<yaw>
  if (s[0] != 'S' || s[1] != ',') return;
  float v[3];
  char *p = s + 2;
  for (int i = 0; i < 3; i++) {
    char *end;
    v[i] = strtof(p, &end);
    if (end == p) return;                // parse error -> ignore whole line
    p = end;
    if (i < 2) {
      if (*p != ',') return;
      p++;
    }
  }
  for (int i = 0; i < 3; i++) targetDeg[i] = v[i];
  lastCmdMs = millis();
  applyTargets();
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (c != '\r') {
      if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
      else lineLen = 0;                  // overflow -> drop line
    }
  }
}

// ---------------------------- IMU out -------------------------------------
void sendImu() {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return;     // ACCEL_XOUT_H ... GYRO_ZOUT_L
  int16_t ax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ay = (int16_t)((b[2] << 8) | b[3]);
  int16_t az = (int16_t)((b[4] << 8) | b[5]);
  // b[6], b[7] = temperature (unused)
  int16_t gx = (int16_t)((b[8] << 8) | b[9]);
  int16_t gy = (int16_t)((b[10] << 8) | b[11]);
  int16_t gz = (int16_t)((b[12] << 8) | b[13]);
  Serial.printf("I,%lu,%d,%d,%d,%d,%d,%d\n", (unsigned long)micros(), ax, ay, az, gx, gy, gz);
}

// ---------------------------- Arduino -------------------------------------
void setup() {
  Serial.begin(BAUD);
  delay(300);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  for (int i = 0; i < 3; i++) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(SERVO_PIN[i], PULSE_MIN_US, PULSE_MAX_US);
    writeServo(i, CENTER_DEG);
  }

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuOk = mpuInit();
  Serial.println(mpuOk ? "# MPU6050 OK" : "# MPU6050 INIT FAILED - check wiring");

  lastCmdMs = millis();
  nextImuUs = micros() + IMU_PERIOD_US;
}

void loop() {
  pollSerial();

  uint32_t now = micros();
  if ((int32_t)(now - nextImuUs) >= 0) {
    nextImuUs += IMU_PERIOD_US;
    if ((int32_t)(now - nextImuUs) >= (int32_t)(5 * IMU_PERIOD_US)) nextImuUs = now + IMU_PERIOD_US;  // resync
    if (mpuOk) sendImu();
  }

  // watchdog: PC silent -> go to centre (safe, level base position)
  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    for (int i = 0; i < 3; i++) targetDeg[i] = CENTER_DEG;
    applyTargets();
    lastCmdMs = millis() - CMD_TIMEOUT_MS;  // keep from re-running every loop pass needlessly
  }
}
