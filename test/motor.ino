#define IN1 4   // Motor kiri
#define IN2 5
#define IN3 6   // Motor kanan
#define IN4 7

#define PWM_FREQ 20000
#define PWM_RESOLUTION 8

const int LEFT_DIR  = -1;
const int RIGHT_DIR = -1;

//DRV8833 slow decay
//speed > 0 maju, speed < 0 mundur, speed = 0 rem
void setMotorBrake(int pinA, int pinB, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { ledcWrite(pinA, 255);         ledcWrite(pinB, 255 - speed); }
  else if (speed < 0) { ledcWrite(pinA, 255 + speed); ledcWrite(pinB, 255); }
  else                { ledcWrite(pinA, 255);         ledcWrite(pinB, 255); }
}

void driveLeft(int s)  { setMotorBrake(IN1, IN2, s * LEFT_DIR); }
void driveRight(int s) { setMotorBrake(IN3, IN4, s * RIGHT_DIR); }
void stopAll()         { driveLeft(0); driveRight(0); }

//Uji arah otomatis
void runStep(const char *label, int left, int right) {
  Serial.printf("  %-22s -> perhatikan arah roda...\n", label);
  driveLeft(left);
  driveRight(right);
  delay(1500);
  stopAll();
  delay(700);
}

void directionTest() {
  const int P = 120;
  Serial.println("\n=== UJI ARAH MOTOR ===");
  runStep("Kiri MAJU",    P, 0);
  runStep("Kiri MUNDUR", -P, 0);
  runStep("Kanan MAJU",   0, P);
  runStep("Kanan MUNDUR", 0, -P);
  runStep("Keduanya MAJU", P, P);
  Serial.println("Selesai. Saat 'MAJU', kedua roda harus berputar ke arah yang SAMA.");
  Serial.println("Jika ada yang terbalik: tukar kabel motornya, atau ubah LEFT_DIR / RIGHT_DIR.\n");
}

//Sweep PWM untuk mencari deadzone
void sweep() {
  Serial.println("\n=== SWEEP PWM (kedua motor maju) ===");
  Serial.println("Catat nilai PWM saat roda MULAI berputar.");
  for (int pwm = 0; pwm <= 255; pwm += 5) {
    driveLeft(pwm);
    driveRight(pwm);
    Serial.printf("PWM = %3d  (duty %3d%%)\n", pwm, pwm * 100 / 255);
    delay(400);
  }
  stopAll();
  Serial.println("Sweep selesai. Nilai PWM saat roda mulai berputar = MIN_PWM_BASE.\n");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  ledcAttach(IN1, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(IN2, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(IN3, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(IN4, PWM_FREQ, PWM_RESOLUTION);
  stopAll();
  Serial.println("Tes motor siap. ANGKAT ROBOT DULU!");
  Serial.println("Perintah: a (uji arah), l<pwm>, r<pwm>, b<pwm>, s (stop), w (sweep)");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char cmd = line.charAt(0);
  int val = line.substring(1).toInt();

  switch (cmd) {
    case 'a': directionTest(); break;
    case 'l': driveLeft(val);  Serial.printf("Kiri = %d\n", val); break;
    case 'r': driveRight(val); Serial.printf("Kanan = %d\n", val); break;
    case 'b': driveLeft(val); driveRight(val); Serial.printf("Keduanya = %d\n", val); break;
    case 's': stopAll(); Serial.println("Stop"); break;
    case 'w': sweep(); break;
    default:  Serial.println("Perintah tidak dikenal");
  }
}