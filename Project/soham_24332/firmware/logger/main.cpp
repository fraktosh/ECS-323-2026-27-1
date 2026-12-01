// ESP32-C3 + MPU6050 (I2C 0x69, SDA GPIO6, SCL GPIO7) + servo (GPIO10) that tilts the MPU.
// Host sends "A<deg>\n" (float 0..180) to move the servo.
// Firmware streams raw "t_ms,servo_deg,ax,ay,az,gx,gy,gz,temp" at 100 Hz (raw int16 counts;
// accel 16384 LSB/g at +-2 g, gyro 131 LSB/dps at +-250 dps). All angle math is on the host.
#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>

const int SDA_PIN = 6, SCL_PIN = 7;
const int SERVO_PIN = 10;
const uint8_t MPU = 0x69;
const int US_MIN = 500, US_MAX = 2400;
const unsigned long PERIOD_MS = 10;

Servo myservo;
float servoDeg = 0;
bool mpuOk = false;

void writeServo(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  servoDeg = deg;
  myservo.writeMicroseconds((int)lroundf(US_MIN + (US_MAX - US_MIN) * deg / 180.0f));
}

bool wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuInit() {
  Wire.beginTransmission(MPU);
  Wire.write(0x75);                       // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 1) != 1) return false;
  uint8_t who = Wire.read();
  Serial.printf("# WHO_AM_I=0x%02X\n", who);
  bool ok = wr(0x6B, 0x80);               // reset
  delay(100);
  ok &= wr(0x6B, 0x01);                   // wake, clock = gyro X PLL
  ok &= wr(0x1A, 0x03);                   // DLPF 44 Hz
  ok &= wr(0x19, 0x09);                   // sample rate 1 kHz / 10 = 100 Hz
  ok &= wr(0x1B, 0x00);                   // gyro +-250 dps
  ok &= wr(0x1C, 0x00);                   // accel +-2 g
  return ok;
}

bool readMpu(int16_t *v) {                // ax ay az temp gx gy gz
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    int16_t hi = Wire.read();
    v[i] = (hi << 8) | Wire.read();
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  myservo.attach(SERVO_PIN, US_MIN, US_MAX);
  writeServo(0);
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("# I2C found 0x%02X\n", a);
  }
  mpuOk = mpuInit();
  Serial.println(mpuOk ? "# READY t_ms,servo_deg,ax,ay,az,gx,gy,gz,temp" : "# ERR mpu init failed");
}

void loop() {
  static unsigned long next = 0;
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (line.length() > 1 && line[0] == 'A') writeServo(line.substring(1).toFloat());
      line = "";
    } else if (c != '\r') line += c;
  }
  unsigned long now = millis();
  if (now < next) return;
  next = now + PERIOD_MS;
  if (!mpuOk) {
    static unsigned long lastTry = 0;
    if (now - lastTry > 1000) {
      lastTry = now;
      mpuOk = mpuInit();
      Serial.println(mpuOk ? "# READY" : "# ERR mpu init failed");
    }
    return;
  }
  int16_t v[7];
  if (!readMpu(v)) { Serial.println("# ERR read"); return; }
  Serial.printf("%lu,%.2f,%d,%d,%d,%d,%d,%d,%d\n", now, servoDeg,
                v[0], v[1], v[2], v[4], v[5], v[6], v[3]);
}
