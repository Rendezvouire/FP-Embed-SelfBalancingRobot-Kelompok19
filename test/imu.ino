#include <Wire.h>

#define SDA_PIN 18
#define SCL_PIN 17
#define MPU_ADDR 0x68

const float ACCEL_SENS = 4096.0f;   // LSB per g (+-8g)
const float GYRO_SENS  = 131.0f;    // LSB per deg/s (+-250 deg/s)
const int   N_SAMPLES  = 600;

//Kalman filter 1D
struct Kalman1D {
  float angle = 0, bias = 0;
  float P[2][2] = {{0.1f, 0}, {0, 0.1f}};
  const float Q_angle = 0.001f, Q_bias = 0.003f, R_meas = 0.3f;

  float update(float newAngle, float newRate, float dt) {
    angle += dt * (newRate - bias);
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;
    float S = P[0][0] + R_meas;
    float K0 = P[0][0] / S, K1 = P[1][0] / S;
    float y = newAngle - angle;
    angle += K0 * y;
    bias  += K1 * y;
    float P00 = P[0][0], P01 = P[0][1];
    P[0][0] -= K0 * P00; P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00; P[1][1] -= K1 * P01;
    return angle;
  }
};

Kalman1D kf;
float gyroOffsetX = 0;
unsigned long lastUs;

//Akses register MPU6050
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readRaw(int16_t raw[6]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    int16_t v = (Wire.read() << 8) | Wire.read();
    if (i < 3) raw[i] = v;          // accel
    else if (i > 3) raw[i - 1] = v; // gyro (i == 3 adalah suhu)
  }
  return true;
}

//Kalibrasi: rata-rata (offset) dan simpangan baku (noise)
void calibrate() {
  double sum[6] = {0}, sumSq[6] = {0};
  int n = 0;
  int16_t raw[6];

  Serial.println("\nKalibrasi... robot harus DIAM selama +-2 detik");
  for (int i = 0; i < N_SAMPLES; i++) {
    if (readRaw(raw)) {
      for (int k = 0; k < 6; k++) {
        float v = (k < 3) ? raw[k] / ACCEL_SENS : raw[k] / GYRO_SENS;
        sum[k] += v;
        sumSq[k] += v * v;
      }
      n++;
    }
    delay(3);
  }
  if (n == 0) { Serial.println("Gagal membaca MPU6050!"); return; }

  float mean[6], stdev[6];
  for (int k = 0; k < 6; k++) {
    mean[k] = sum[k] / n;
    stdev[k] = sqrt(max(0.0, sumSq[k] / n - (double)mean[k] * mean[k]));
  }
  gyroOffsetX = mean[3];

  const char *name[6] = {"Accel X", "Accel Y", "Accel Z", "Gyro X ", "Gyro Y ", "Gyro Z "};
  const char *unit[6] = {"g", "g", "g", "deg/s", "deg/s", "deg/s"};
  Serial.printf("\n===== HASIL KALIBRASI (%d sampel) =====\n", n);
  Serial.println("Sumbu    | Rata-rata (offset) | Noise (std)");
  for (int k = 0; k < 6; k++) {
    Serial.printf("%s  | %10.4f %-6s  | %8.4f %s\n", name[k], mean[k], unit[k], stdev[k], unit[k]);
  }

  float magnitude = sqrt(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
  float tilt = atan2(mean[1], mean[2]) * 180.0f / PI;
  Serial.printf("\nBesar gravitasi terukur : %.3f g (ideal 1.000 g)\n", magnitude);
  Serial.printf("Sudut robot saat diam   : %.2f deg (dipakai untuk DEFAULT_SETPOINT jika robot tegak seimbang)\n", tilt);
  Serial.printf("Offset gyro X dipakai   : %.3f deg/s\n", gyroOffsetX);
  Serial.println("=======================================");
  Serial.println("Catat tabel di atas untuk laporan. Grafik dimulai dalam 3 detik...\n");
  delay(3000);

  kf.angle = tilt;
  kf.bias = 0;
  lastUs = micros();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);

  // Scan I2C
  Serial.println("Scan I2C:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("  perangkat di 0x%02X\n", a);
  }

  // WHO_AM_I
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  Serial.printf("WHO_AM_I = 0x%02X\n", Wire.available() ? Wire.read() : 0);

  // Konfigurasi sama dengan src/main.cpp
  writeReg(0x6B, 0x01);   // bangunkan, clock gyro X
  delay(50);
  writeReg(0x1A, 0x03);   // DLPF 44 Hz
  writeReg(0x1B, 0x00);   // gyro +-250 deg/s
  writeReg(0x1C, 0x10);   // accel +-8g

  calibrate();
}

void loop() {
  // Kirim "c" untuk kalibrasi ulang
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrate();
  }

  if (micros() - lastUs < 5000) return;   // 200 Hz, sama dengan main.cpp
  float dt = (micros() - lastUs) * 1e-6f;
  lastUs = micros();

  int16_t raw[6];
  if (!readRaw(raw)) return;

  float rawAngle = atan2(raw[1] / ACCEL_SENS, raw[2] / ACCEL_SENS) * 180.0f / PI;
  float rate     = raw[3] / GYRO_SENS - gyroOffsetX;
  float filtered = kf.update(rawAngle, rate, dt);

  // Format label:nilai untuk Serial Plotter
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 20) {
    lastPrint = millis();
    Serial.printf("raw:%.2f,filtered:%.2f\n", rawAngle, filtered);
  }
}