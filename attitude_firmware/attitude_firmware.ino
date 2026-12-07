// Attitude alignment demo - ESP32-S3 + GY-521 (MPU6050)
//
// The board estimates its roll and pitch, compares them to a random target,
// and passes once it is held within 5 degrees of the target for 3 seconds.
//
// Serial out (100 Hz):  roll,pitch,targetRoll,targetPitch,error,holdMs,passed
// Serial in:            'N' = pick a new random target
//
// Wiring: VCC->3V3, GND->GND, SDA->GPIO4, SCL->GPIO5
// Keep the board still for ~1 s after power-up (gyro calibration).

#include <Wire.h>

const int      SDA_PIN = 4;
const int      SCL_PIN = 5;
const uint8_t  MPU     = 0x68;

const float    TOLERANCE_DEG = 5.0;    // how close counts as "aligned"
const uint32_t HOLD_MS       = 3000;   // how long you must stay aligned
const float    ALPHA         = 0.98;   // complementary filter: how much to trust the gyro

float roll = 0, pitch = 0;             // estimated attitude (deg)
float biasX = 0, biasY = 0;            // gyro offsets (deg/s)
float targetRoll = 0, targetPitch = 0;
bool  holding = false, passed = false;
uint32_t holdStart = 0;

void writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Reads accel (g) and the X/Y gyro rates (deg/s)
void readImu(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);                    // first data register
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)14);

  int16_t v[7];                        // AX AY AZ TEMP GX GY GZ, big-endian
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  ax = v[0] / 16384.0;  ay = v[1] / 16384.0;  az = v[2] / 16384.0;
  gx = v[4] / 131.0;    gy = v[5] / 131.0;
}

// Tilt from gravity alone: accurate when still, noisy when moving
void accelAngles(float ax, float ay, float az, float &r, float &p) {
  r = atan2(ay, az) * RAD_TO_DEG;
  p = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;
}

void newTarget() {
  do {   // make sure the new target is at least 20 degrees away
    targetRoll  = random(-45, 46);
    targetPitch = random(-40, 41);
  } while (sqrt(sq(targetRoll - roll) + sq(targetPitch - pitch)) < 20);
  holding = false;
  passed = false;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  writeReg(0x6B, 0x00);                // wake up the MPU6050
  writeReg(0x1A, 0x03);                // ~44 Hz low-pass filter
  delay(100);

  // Gyro calibration: average 200 readings while the board is still
  float ax, ay, az, gx, gy;
  for (int i = 0; i < 200; i++) {
    readImu(ax, ay, az, gx, gy);
    biasX += gx;
    biasY += gy;
    delay(5);
  }
  biasX /= 200;
  biasY /= 200;

  accelAngles(ax, ay, az, roll, pitch); // start from the current tilt
  newTarget();
}

void loop() {
  // Run at 100 Hz
  static uint32_t last = micros();
  uint32_t now = micros();
  if (now - last < 10000) return;
  float dt = (now - last) / 1e6;
  last = now;

  if (Serial.available() && toupper(Serial.read()) == 'N') newTarget();

  // Complementary filter: integrate the gyro, slowly correct with the accelerometer
  float ax, ay, az, gx, gy, accRoll, accPitch;
  readImu(ax, ay, az, gx, gy);
  accelAngles(ax, ay, az, accRoll, accPitch);
  roll  = ALPHA * (roll  + (gx - biasX) * dt) + (1 - ALPHA) * accRoll;
  pitch = ALPHA * (pitch + (gy - biasY) * dt) + (1 - ALPHA) * accPitch;

  // Alignment check: must stay within tolerance for HOLD_MS
  float error = sqrt(sq(roll - targetRoll) + sq(pitch - targetPitch));
  uint32_t holdMs = 0;
  if (passed) {
    holdMs = HOLD_MS;
  } else if (error < TOLERANCE_DEG) {
    if (!holding) { holding = true; holdStart = millis(); }
    holdMs = millis() - holdStart;
    if (holdMs >= HOLD_MS) passed = true;
  } else {
    holding = false;
  }

  Serial.printf("%.1f,%.1f,%.1f,%.1f,%.1f,%lu,%d\n",
                roll, pitch, targetRoll, targetPitch, error, (unsigned long)holdMs, passed);
}
