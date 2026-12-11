#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// Konfigurasi Pin ESP32
#define SDA_PIN 18
#define SCL_PIN 17
#define MPU_ADDR 0x68

#define IN1 4   // Motor kiri
#define IN2 5
#define IN3 6   // Motor kanan
#define IN4 7

#define PWM_FREQ 20000
#define PWM_RESOLUTION 8    // duty 0-255

// Parameter Robot dan Kendali (hasil tuning)
const int   LEFT_DIR         = -1;      // arah motor sesuai pemasangan
const int   RIGHT_DIR        = -1;
const float DEFAULT_SETPOINT = -0.75f;  // sudut seimbang (derajat)

const float KP_BASE           = 20.0f;
const float KI_BASE           = 150.0f;
const float KD_BASE           = 0.5f;
const float START_EXPONENTIAL = 2.5f;   // gain naik eksponensial jika error > 2.5 deg
const float MIN_PWM_BASE      = 22.0f;  // kompensasi deadzone motor TT
const int   MAX_PWM           = 210;    // batas tegangan efektif motor TT

const float DEADZONE_DEG     = 0.3f;
const float ACTIVATION_ANGLE = 3.0f;    // robot aktif jika ditegakkan dalam +-3 deg
const float STOP_ANGLE       = 35.0f;   // lebih dari ini dianggap jatuh

#define ENABLE_ANTIDRIFT true

// Remote
#define BLE_NAME "SBR-Kelompok19"
const int DRIVE_DIR = -1;      // depan robot = sisi dengan sedikit wiring
const int TURN_DIR  = 1;       // arah belok tetap
float driveTilt     = 1.5f;    // kemiringan target saat maju/mundur (derajat)
int   turnPwm       = 45;      // selisih PWM roda saat belok

// Skala MPU6050: accel +-8g, gyro +-250 deg/s
const float ACCEL_SENS = 4096.0f;
const float GYRO_SENS  = 131.0f;

// Variabel Global
float gyroOffsetX     = 0.0f;
float accAngle        = 0.0f;   // sudut raw dari accelerometer
float curAngle        = 0.0f;   // sudut hasil Kalman filter
float dynamicSetpoint = DEFAULT_SETPOINT;
float linearSpeed     = 0.0f;
float lastPidOut      = 0.0f;
float integral        = 0.0f;
float prevError       = 0.0f;
float prevDeriv       = 0.0f;
bool  active          = false;
float driveOffset     = 0.0f;
float turnOut         = 0.0f;
int   lastPwm         = 0;      // PWM terakhir, untuk telemetri
unsigned long previousTime = 0;

// Akuisisi Data MPU6050 Lewat I2C untuk Mengakses Register Secara Langsung
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

// Membaca 14 byte mulai register 0x3B: accel XYZ, suhu, gyro XYZ
bool readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  (void)Wire.read(); (void)Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

bool initMPU() {
  if (!writeReg(0x6B, 0x01)) return false; // bangunkan sensor, clock dari gyro X
  delay(50);
  if (!writeReg(0x1A, 0x03)) return false; // DLPF 44 Hz
  if (!writeReg(0x1B, 0x00)) return false; // gyro +-250 deg/s
  if (!writeReg(0x1C, 0x10)) return false; // accel +-8g
  return true;
}

// Kalman Filter (gabungan accelerometer + gyroscope)
struct Kalman1D {
  float angle = 0.0f;
  float bias  = 0.0f;
  float P[2][2] = {{0.1f, 0.0f}, {0.0f, 0.1f}};

  const float Q_angle = 0.001f;  // ketidakpastian prediksi sudut
  const float Q_bias  = 0.003f;  // ketidakpastian bias gyro
  const float R_meas  = 0.3f;   // noise pengukuran accelerometer

  float update(float newAngle, float newRate, float dt) {
    // Prediksi dari gyro
    float rate = newRate - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    // Koreksi dengan accelerometer
    float S  = P[0][0] + R_meas;
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    float y = newAngle - angle;
    angle += K0 * y;
    bias  += K1 * y;

    float P00 = P[0][0];
    float P01 = P[0][1];
    P[0][0] -= K0 * P00;
    P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00;
    P[1][1] -= K1 * P01;

    return angle;
  }
};

Kalman1D kf;

// Kalibrasi offset gyro (robot harus diam)
void calibrateGyro() {
  long sumGx = 0;
  int valid = 0;
  int16_t ax, ay, az, gx, gy, gz;

  for (int i = 0; i < 600; i++) {
    if (readMPU(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
      valid++;
    }
    delay(3);
  }
  if (valid > 0) gyroOffsetX = (sumGx / (float)valid) / GYRO_SENS;
  Serial.printf("Offset gyro X: %.3f deg/s (%d sampel)\n", gyroOffsetX, valid);

  if (readMPU(ax, ay, az, gx, gy, gz)) {
    float initAng = atan2(ay / ACCEL_SENS, az / ACCEL_SENS) * 180.0f / PI;
    kf.angle = initAng;
    curAngle = initAng;
  }
}

// Motor DC Lewat DRV8833 dengan PWM Slow Decay
// speed > 0 maju, speed < 0 mundur, speed = 0 rem aktif
void setMotorBrake(int pinA, int pinB, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    ledcWrite(pinA, 255);
    ledcWrite(pinB, 255 - speed);
  } else if (speed < 0) {
    ledcWrite(pinA, 255 + speed);
    ledcWrite(pinB, 255);
  } else {
    ledcWrite(pinA, 255);
    ledcWrite(pinB, 255);
  }
}

// pwm = keseimbangan, turn = belok (differential drive)
void moveMotors(int pwm, int turn = 0) {
  lastPwm = pwm;
  setMotorBrake(IN1, IN2, (pwm + turn) * LEFT_DIR);
  setMotorBrake(IN3, IN4, (pwm - turn) * RIGHT_DIR);
}

// Motor bebas tanpa rem
void releaseMotors() {
  lastPwm = 0;
  ledcWrite(IN1, 0); ledcWrite(IN2, 0);
  ledcWrite(IN3, 0); ledcWrite(IN4, 0);
}

// KOMUNIKASI BLE DENGAN HP (Nordic UART Service)
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // HP -> ESP32
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP32 -> HP

BLECharacteristic *txChar = nullptr;
volatile bool bleConnected    = false;
volatile bool bleDisconnected = false;
volatile int  driveCmd = 0;   // 1 maju, -1 mundur, 0 diam
volatile int  turnCmd  = 0;   // 1 kanan, -1 kiri, 0 lurus

// Ring buffer: callback BLE berjalan di task lain
const int RX_SIZE = 128;
volatile char rxBuf[RX_SIZE];
volatile int rxHead = 0, rxTail = 0;

volatile int connCount = 0;   // jumlah HP yang terhubung

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    (void)s;
    connCount++;
    bleConnected = true;
    BLEDevice::startAdvertising();   // tetap terlihat agar HP kedua bisa connect
  }
  void onDisconnect(BLEServer *s) override {
    (void)s;
    if (connCount > 0) connCount--;
    bleConnected = (connCount > 0);
    bleDisconnected = true;          // robot berhenti di tempat demi keamanan
    BLEDevice::startAdvertising();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto v = c->getValue();
    for (size_t i = 0; i < (size_t)v.length(); i++) {
      int next = (rxHead + 1) % RX_SIZE;
      if (next != rxTail) { rxBuf[rxHead] = v[i]; rxHead = next; }
    }
  }
};

void bleSetup() {
  BLEDevice::init(BLE_NAME);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *service = server->createService(NUS_SERVICE);
  txChar = service->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  BLECharacteristic *rx = service->createCharacteristic(
      NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  service->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// Tombol Control Pad: 5 atas, 6 bawah, 7 kiri, 8 kanan, 1 pelan, 2 cepat
void handleButton(char b, bool pressed) {
  switch (b) {
    case '5': driveCmd = pressed ? 1 : 0;  break;
    case '6': driveCmd = pressed ? -1 : 0; break;
    case '7': turnCmd  = pressed ? -1 : 0; break;
    case '8': turnCmd  = pressed ? 1 : 0;  break;
    case '1': if (pressed) driveTilt = 1.0f; break;
    case '2': if (pressed) driveTilt = 2.0f; break;
  }
}

// Paket tombol: '!' 'B' <tombol> <'1' ditekan / '0' dilepas> <checksum>
void handleRemote() {
  static char pkt[5];
  static int  len = 0;
  while (rxTail != rxHead) {
    char c = rxBuf[rxTail];
    rxTail = (rxTail + 1) % RX_SIZE;
    if (c == '!') len = 0;
    if (len < 5) pkt[len++] = c;
    if (len == 2 && pkt[1] != 'B') len = 5;   // paket lain diabaikan
    if (len == 5 && pkt[0] == '!' && pkt[1] == 'B') {
      handleButton(pkt[2], pkt[3] == '1');
      len = 0;
    }
  }
  if (bleDisconnected) {   // koneksi putus = robot berhenti
    bleDisconnected = false;
    driveCmd = 0;
    turnCmd = 0;
  }
}

// Debugging Serial & Plotter
void sendTelemetry() {
  static unsigned long lastSerial = 0, lastBle = 0;
  unsigned long ms = millis();

  // Serial Plotter (USB): raw vs filtered, setpoint, PWM/10
  if (ms - lastSerial >= 20) {
    lastSerial = ms;
    Serial.printf("raw:%.2f,filtered:%.2f,setpoint:%.2f,pwm:%.1f\n",
                  accAngle, curAngle, dynamicSetpoint, lastPwm / 10.0f);
  }

  // Plotter Bluefruit Connect (BLE): dikirim ke semua HP yang terhubung, 20 data/detik
  if (bleConnected && txChar && ms - lastBle >= 50) {
    lastBle = ms;
    char buf[24];
    int n = snprintf(buf, sizeof(buf), "%.1f,%.1f\n", accAngle, curAngle);
    txChar->setValue((uint8_t *)buf, n);
    txChar->notify();
  }
}

// Timer Interrupt untuk Control Loop Periodik (200 Hz)
const uint32_t LOOP_US = 5000;   // periode 5 ms
hw_timer_t *controlTimer = nullptr;
volatile bool controlTick = false;

void IRAM_ATTR onControlTimer() {
  controlTick = true;            // ISR singkat: hanya memberi tanda
}

// Sistem Kendali Keseimbangan (PID + anti-drift + remote)
void resetController() {
  integral = 0.0f;
  prevError = 0.0f;
  prevDeriv = 0.0f;
  linearSpeed = 0.0f;
  lastPidOut = 0.0f;
  dynamicSetpoint = DEFAULT_SETPOINT;
  driveOffset = 0.0f;
  turnOut = 0.0f;
}

void controlStep(float dt) {
  // 1. Akuisisi data sensor
  int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
  if (!readMPU(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) return;

  // 2. Filtering
  accAngle = atan2(ayRaw / ACCEL_SENS, azRaw / ACCEL_SENS) * 180.0f / PI;
  float gyroRate = (gxRaw / GYRO_SENS) - gyroOffsetX;
  curAngle = kf.update(accAngle, gyroRate, dt);

  // 3. Pengaman jatuh
  if (fabs(curAngle - DEFAULT_SETPOINT) > STOP_ANGLE) {
    active = false;
    releaseMotors();
    resetController();
    return;
  }

  // Aktif otomatis saat ditegakkan dekat titik seimbang
  if (!active && fabs(curAngle - DEFAULT_SETPOINT) < ACTIVATION_ANGLE) {
    active = true;
    resetController();
  }
  if (!active) {
    releaseMotors();
    return;
  }

  // 4. Setpoint: perintah remote (maju/mundur) + anti-drift
  float driveGoal = driveCmd * DRIVE_DIR * driveTilt;
  driveOffset += constrain(driveGoal - driveOffset, -0.02f, 0.02f);   // +-4 deg/detik
  float turnGoal = turnCmd * TURN_DIR * (float)turnPwm;
  turnOut += constrain(turnGoal - turnOut, -2.0f, 2.0f);

  linearSpeed = (linearSpeed * 0.98f) + (lastPidOut * 0.02f);   // perkiraan kecepatan
  float targetSp = DEFAULT_SETPOINT + driveOffset;
#if ENABLE_ANTIDRIFT
  if (driveCmd == 0 && fabs(linearSpeed) > 5.0f) {
    float brake = (fabs(linearSpeed) - 5.0f) * 0.06f;
    if (linearSpeed < 0) brake = -brake;
    targetSp -= constrain(brake, -2.5f, 2.5f);
  }
#endif
  float smooth = (fabs(linearSpeed) > 5.0f) ? 0.1f : 0.3f;
  dynamicSetpoint += (targetSp - dynamicSetpoint) * smooth;
  dynamicSetpoint = constrain(dynamicSetpoint, DEFAULT_SETPOINT - 4.0f, DEFAULT_SETPOINT + 4.0f);

  // 5. Error dan deadzone
  float error    = curAngle - dynamicSetpoint;
  float angleErr = fabs(error);

  if (angleErr <= DEADZONE_DEG) {
    integral *= 0.95f;
    prevError = error;
    lastPidOut = 0.0f;
    moveMotors(0, (int)turnOut);   // rem aktif, tetap bisa belok
    return;
  }

  // 6. Exponential gain scaling
  float dynKp     = KP_BASE;
  float dynKd     = KD_BASE;
  float dynMinPwm = MIN_PWM_BASE;
  if (angleErr > START_EXPONENTIAL) {
    float ov  = angleErr - START_EXPONENTIAL;
    dynKp     = constrain(KP_BASE * (1.0f + powf(ov, 4.5f)), KP_BASE, 700.0f);
    dynKd     = constrain(KD_BASE * (1.0f + powf(ov, 4.0f)), KD_BASE, 50.0f);
    dynMinPwm = constrain(MIN_PWM_BASE + (powf(ov, 3.0f) * 3.0f), MIN_PWM_BASE, 200.0f);
  }

  // 7. PID (derivative dengan low pass filter 80/20)
  integral = constrain(integral + (error * dt), -1.20f, 1.20f);
  float rawDeriv = (error - prevError) / dt;
  float deriv    = 0.80f * prevDeriv + 0.20f * rawDeriv;
  prevDeriv = deriv;
  prevError = error;

  float pidOut = (dynKp * error) + (KI_BASE * integral) + (dynKd * deriv);
  pidOut = constrain(pidOut, -255.0f, 255.0f);
  lastPidOut = pidOut;

  // 8. Output PID -> PWM (dengan kompensasi deadzone motor)
  float pwmMag = dynMinPwm + (fabs(pidOut) / 255.0f) * ((float)MAX_PWM - dynMinPwm);
  int finalPwm = constrain((int)pwmMag, 0, MAX_PWM);
  if (pidOut < 0) finalPwm = -finalPwm;

  moveMotors(finalPwm, (int)turnOut);
}

// Setup & Loop
void setup() {
  Serial.begin(115200);
  delay(500);

  // PWM motor
  ledcAttach(IN1, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(IN2, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(IN3, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(IN4, PWM_FREQ, PWM_RESOLUTION);
  releaseMotors();

  // I2C + MPU6050
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  bool mpuOk = false;
  for (int i = 0; i < 10; i++) {
    if (initMPU()) { mpuOk = true; break; }
    delay(100);
  }
  if (!mpuOk) {
    Serial.println("MPU6050 tidak terdeteksi, cek kabel SDA/SCL!");
    while (1) delay(100);
  }

  Serial.println("Kalibrasi gyro, jangan gerakkan robot...");
  calibrateGyro();

  // Bluetooth remote
  bleSetup();
  Serial.printf("Siap. Bluetooth: %s\n", BLE_NAME);

  // Timer interrupt 5 ms (resolusi 1 us)
  controlTimer = timerBegin(1000000);
  timerAttachInterrupt(controlTimer, &onControlTimer);
  timerAlarm(controlTimer, LOOP_US, true, 0);

  previousTime = micros();
}

void loop() {
  handleRemote();

  if (!controlTick) return;   // tunggu tanda dari timer interrupt
  controlTick = false;

  unsigned long now = micros();
  float dt = (now - previousTime) * 1e-6f;
  previousTime = now;
  if (dt <= 0.0f || dt > 0.02f) dt = LOOP_US * 1e-6f;

  controlStep(dt);
  sendTelemetry();
}