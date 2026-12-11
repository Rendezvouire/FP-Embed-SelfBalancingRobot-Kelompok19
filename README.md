# Self-Balancing Robot - Kelompok 19

Dibuat untuk memenuhi *Final Project* Praktikum Sistem Tertanam 2026

---

## 1. Judul & Identitas Kelompok

**Judul proyek:** *Self-Balancing Robot* Berbasis ESP32-S3 dengan Kalman *Filter*, Kendali PID, dan *Remote Bluetooth*

**Kelompok:** 19

| No | Nama Lengkap | NRP | Peran |
|---|---|---|---|
| 1 | Najib Fathir Rizqi | 5024241088 | Hardware & perakitan |
| 2 | Catherine Patricia Sindunata | 5024241040 | Firmware & tuning |
| 3 | Gloria Gledis Saidui | 5024241096 | Pengujian & dokumentasi |

---

## 2. Latar Belakang & Tujuan

### Latar belakang

Robot beroda dua merupakan bentuk nyata dari sistem *inverted pendulum* (pendulum terbalik). Titik berat robot berada di atas poros roda, sehingga sistem ini secara alami tidak stabil. Kemiringan sekecil apa pun akan membesar dan membuat robot jatuh jika dibiarkan. Agar tetap tegak, robot harus terus-menerus mengukur kemiringannya, lalu menggerakkan roda ke arah robot mulai jatuh sehingga titik tumpu kembali berada di bawah titik berat. Prinsipnya sama seperti menyeimbangkan tongkat di telapak tangan.

Tantangan utamanya adalah menggabungkan pengukuran yang akurat (sensor IMU yang berisik dan mengalami *drift*), pengolahan data yang cepat, dan aksi kendali yang tepat waktu dalam satu sistem tertanam yang berjalan secara *real-time*.

### Tujuan

1. Membangun robot dua roda yang mampu berdiri tegak secara mandiri tanpa penyangga.
2. Menerapkan Kalman *filter* untuk mendapatkan sudut kemiringan yang bebas *noise* dan drift.
3. Menerapkan kendali PID dengan *loop* periodik 200 Hz untuk menjaga keseimbangan.
4. Robot mampu bergerak maju tanpa jatuh dan dapat dikendalikan dari HP melalui Bluetooth Low Energy.

### Target performa

| Parameter | Target |
|---|---|
| Keseimbangan diam | Berdiri tanpa jatuh di garis start |
| Jarak tempuh | Mencapai *checkpoint* 3 |
| Osilasi sudut saat diam | Di bawah ±2° |

---

## 3. Spesifikasi Hardware & Bill of Materials (BOM)

| No | Komponen | Spesifikasi | Jumlah | Harga satuan (Rp) | Subtotal (Rp) |
|---|---|---|---|---|---|
| 1 | Mikrokontroler | ESP32-S3 N16R8 (dual core 240 MHz, WiFi + BLE, flash 16 MB, PSRAM 8 MB) | 1 | Pinjam | Pinjam |
| 2 | Sensor IMU | MPU6050 / GY-521 (accelerometer + gyroscope 6 sumbu, I2C) | 1 | Pinjam | Pinjam |
| 3 | Motor driver | DRV8833 dual H-bridge (2,7-10,8 V, 1,5 A per kanal) | 1 | 17.000 | 17.000 |
| 4 | Motor DC | TT gearbox 1:48, 3-6 V | 2 | Pinjam | Pinjam |
| 5 | Roda | Karet, diameter 65 mm | 2 | Pinjam | Pinjam |
| 6 | Baterai | Li-ion 18650, 3,7 V | 2 | Pinjam | Pinjam |
| 7 | Holder baterai | 2 slot, rangkaian seri (2S) | 1 | 11.000 | 11.000 |
| 8 | Regulator daya | *Buck converter* LM2596 (*step-down* ke 5 V) | 1 | 10.000 | 10.000 |
| 9 | Body | 3D print PLA, 3 tingkat | 1 | Gratis | Gratis |
| 10 | Pendukung | Kabel, header, baut & spacer M3, double tape | secukupnya | Pinjam | Pinjam |
| | | | | **Total biaya** | **38.000** |

**Dimensi robot:** lebar 15.3 cm, tinggi 17.3 cm.

**Foto robot:**

![Tampak Depan Robot](<assets/Tampak Depan Robot.jpg>)
![Tampak Samping Robot](<assets/Tampak Samping Robot.jpg>)
![Tampak Belakang Robot](<assets/Tampak Belakang Robot.jpg>)

---

## 4. Arsitektur Sistem & Wiring Diagram

### a. Blok Diagram Sistem

![Blok diagram](<assets/Diagram Blok.jp>)

Sistem menerapkan *closed-loop control system*:

1. Setpoint: sudut seimbang robot (−0,75°), yang digeser oleh fitur anti-*drift* dan perintah *remote*.
2. Sistem kendali: PID dengan *exponential gain scaling* yang berjalan di ESP32-S3 setiap 5 ms.
3. Motor *driver*: DRV8833 menerima sinyal PWM 20 kHz dan mengatur arah serta kecepatan motor.
4. Motor dan robot: dua motor TT menggerakkan roda sehingga kemiringan robot berubah.
5. Sensor IMU: MPU6050 mengukur percepatan dan laju putar.
6. Data akuisisi & *filtering*: data dibaca lewat I2C lalu digabung dengan Kalman *filter*.
7. *Feedback*: sudut ter-*filter* dibandingkan dengan setpoint untuk menghasilkan *error* baru.

Remote HP terhubung lewat *Bluetooth Low Energy* untuk menggeser setpoint (maju/mundur) dan memberi selisih PWM (belok). Melalui koneksi yang sama, robot mengirim data sudut *raw* dan ter-*filter* 20 kali per detik ke menu *Plotter* di HP, sehingga satu HP bisa dipakai sebagai remote sekaligus pemantau.

### b. Skematik Rangkaian & Tabel Pinout

![Skematik wiring](assets/Skematik.jpg)

| Komponen | Pin komponen | Tujuan | Fungsi |
|---|---|---|---|
| MPU6050 | VCC | 3V3 ESP32-S3 | Daya sensor 3,3 V |
| MPU6050 | GND | GND | Ground |
| MPU6050 | SDA | GPIO 18 | Data I2C |
| MPU6050 | SCL | GPIO 17 | Clock I2C |
| MPU6050 | AD0 | GND | Alamat I2C 0x68 |
| DRV8833 | IN1 | GPIO 4 | PWM motor kiri (A) |
| DRV8833 | IN2 | GPIO 5 | PWM motor kiri (B) |
| DRV8833 | IN3 | GPIO 6 | PWM motor kanan (A) |
| DRV8833 | IN4 | GPIO 7 | PWM motor kanan (B) |
| DRV8833 | EEP / SLP | 3V3 ESP32-S3 | Mengaktifkan driver |
| DRV8833 | VCC | V+ baterai (setelah saklar) | Daya motor |
| DRV8833 | GND | GND | Ground |
| DRV8833 | OUT1, OUT2 | Motor kiri | Output motor |
| DRV8833 | OUT3, OUT4 | Motor kanan | Output motor |
| LM2596 | IN+ / IN− | V+ baterai / GND | Input buck converter |
| LM2596 | OUT+ / OUT− | 5V / GND ESP32-S3 | Daya logika 5 V |
| Baterai | (+) | saklar → V+ | Sumber daya utama |

### Skema *power management* (pemisahan daya logika dan daya motor)

```
Baterai 2S (7,4-8,4 V) → saklar 6 A → V+
                                        ├─→ DRV8833 VCC → motor        (daya motor)
                                        └─→ LM2596 → 5,0 V → ESP32-S3  (daya logika)
                                                                └─→ 3,3 V → MPU6050
Semua GND disatukan sebagai titik referensi bersama.
```

- Daya motor diambil langsung dari baterai agar arus besar dari motor tidak membebani regulator logika. Batas `MAX_PWM = 210` menjaga tegangan efektif motor TT tetap aman.
- Daya logika dipisah melalui buck converter LM2596 yang diatur tepat 5,0 V, sehingga lonjakan arus motor tidak membuat ESP32 restart.

---

## 5. Implementasi Metode (Inti Teknis)

### Penerapan modul praktikum

| Modul | Implementasi pada sistem |
|---|---|
| Modul 1 - Pengantar Mikrokontroler | Konfigurasi pin, periferal LEDC (PWM), I2C, hardware timer, dan BLE pada `setup()` |
| Modul 2 - Sensor dan Aktuator Motor | PWM 20 kHz ke DRV8833 mode slow decay, kompensasi deadzone motor, differential drive untuk belok |
| Modul 3 - Komunikasi Serial dan Interfacing | Akuisisi MPU6050 lewat I2C (akses register langsung), komunikasi BLE dengan HP, telemetri Serial Plotter |
| Modul 4 - Interrupt, Timer, Watchdog, dan Multitasking | Hardware timer interrupt 5 ms (200 Hz) untuk control loop, task BLE terpisah dengan ring buffer dan variabel `volatile` |
| Modul 5 - Pemrosesan Data dan Dasar Sistem Kontrol | Kalman filter 1D dan PID dengan exponential gain scaling serta anti-drift |

### a. Data Akuisisi & Filtering

Akuisisi data (I2C):
- MPU6050 dikonfigurasi lewat register:
  - `0x6B = 0x01`: membangunkan sensor dengan clock dari gyro X
  - `0x1A = 0x03`: Digital Low Pass Filter internal 44 Hz
  - `0x1B = 0x00`: gyroscope ±250°/s (131 LSB per °/s)
  - `0x1C = 0x10`: accelerometer ±8g (4096 LSB per g)
- Setiap siklus, 14 byte dibaca sekaligus mulai register `0x3B` (accel X/Y/Z, suhu, gyro X/Y/Z). Setiap nilai 16 bit disusun dari byte high dan low.
- *Offset gyroscope* dikalibrasi saat robot menyala dengan merata-ratakan 600 sampel ketika robot diam.

**Dua sumber sudut dengan kelemahan masing-masing:**

| Sumber | Rumus | Kelebihan | Kelemahan |
|---|---|---|---|
| *Accelerometer* | `θ_acc = atan2(a_y, a_z)` | Sudut absolut, tidak drift | Sangat berisik, ikut membaca hentakan roda dan getaran motor |
| *Gyroscope* | `θ = θ + ω·dt` | Halus dan responsif | Drift jika diintegralkan terus-menerus |

Kalman *filter* 1D menggabungkan keduanya dalam dua tahap setiap siklus:

1. Prediksi: sudut diperbarui dari gyroscope yang sudah dikurangi perkiraan bias, `θ = θ + dt·(ω − bias)`, lalu kovarians error `P` diperbarui.
2. Koreksi: selisih sudut *accelerometer* dengan hasil prediksi (`y = θ_acc − θ`) dipakai untuk membetulkan sudut dan bias dengan bobot *gain* Kalman `K = P / (P + R)`.

| Parameter | Nilai | Arti |
|---|---|---|
| `Q_angle` | 0,001 | Ketidakpastian prediksi sudut |
| `Q_bias` | 0,003 | Ketidakpastian bias *gyroscope* |
| `R_meas` | 0,3 | Tingkat noise *accelerometer* (makin besar, makin mengandalkan gyro) |

Hasilnya adalah sudut yang halus seperti *gyroscope* tetapi tidak *drift* seperti *accelerometer*. Kelebihan Kalman *filter* dibanding *complementary filter*: bias *gyroscope* ikut diperkirakan secara otomatis selama robot berjalan.

### b. Sistem Kontrol

**Algoritma PID**

```
error   = sudut_terfilter − setpoint
output  = Kp·error + Ki·∫error dt + Kd·d(error)/dt
```

- **P** memberi koreksi sebanding dengan kemiringan.
- **I** menghilangkan *error* yang menetap, misalnya karena titik berat tidak tepat di tengah. Integral dibatasi ±1,2 (anti-*windup*).
- **D** meredam goyangan. Turunan *error* di-*filter low-pass* 80/20 agar *noise* tidak diperbesar.

**Fitur tambahan pada sistem kendali**

| Fitur | Cara kerja | Tujuan |
|---|---|---|
| *Exponential gain scaling* | Jika error > 2,5°, Kp, Kd, dan PWM minimum naik eksponensial (pangkat 4,5; 4; 3) | Koreksi agresif saat hampir jatuh, tetap halus saat hampir tegak |
| *Deadzone* sudut | Jika error ≤ 0,3°, motor direm dan integral diluruhkan | Mencegah roda bergetar terus di posisi tegak |
| Kompensasi *deadzone* motor | Output PID dipetakan ke PWM 22-210 | Motor TT langsung berputar walau koreksi kecil |
| Anti-*drift* (*dynamic setpoint*) | Perkiraan kecepatan = rata-rata bergerak output PID; *setpoint* digeser berlawanan arah gerak (maks. 2,5°) | Robot tidak bergerak sendiri (pengganti encoder) |
| Remote maju/mundur | *Setpoint* digeser bertahap (±4°/detik) sebesar 1,0° (mode pelan) / 1,5° / 2,0° (mode cepat) | Robot condong lalu berjalan sambil tetap seimbang |
| *Remote* belok | Selisih PWM 45 antara roda kiri dan kanan | *Differential drive* |
| Pengaman | Motor lepas jika miring > 35°, aktif lagi jika ditegakkan dalam ±3°, berhenti jika BLE terputus | Keamanan robot dan pengguna |

**Proses *tuning***

*Tuning* dilakukan bertahap dengan mengamati robot secara langsung dan grafik sudut di menu *Plotter* aplikasi Bluefruit Connect. Satu parameter diubah dalam satu kali percobaan.

| Tahap | Perubahan | Pengamatan | Kesimpulan |
|---|---|---|---|
| 1 | Parameter awal: Kp 20, Ki 150, Kd 0.7, DLPF 184 Hz, `R_meas` 0,05 | Robot bisa berdiri sekitar 10 detik, tetapi bergoyang dan bergeser | Arah sudut, arah motor, dan tanda PID sudah benar |
| 2 | DLPF diturunkan ke 44 Hz (`0x1A = 0x03`) | Raw masih melonjak ±20-25°, filtered bergerigi rapat ±1° ([grafik 1](assets/grafik-1-awal.png)) | Getaran berkurang, tetapi robot masih bergetar |
| 3 | `R_meas` dinaikkan 0.05 → 0,3 | Pola gerigi pada sudut terfilter hampir tidak berubah ([grafik 2](assets/grafik-2-rmeas.png)) | Gerigi adalah *gerakan nyata robot* (*limit cycle*), bukan noise sensor |
| 4 | *Deadzone* 0.05° → 0.3°, PWM minimum 30 → 22, awal *exponential* 1.5° → 2.5°, Kd 0.7 → 0.5 | Lonjakan *raw* turun menjadi sekitar ±10°, sudut ter-*filter* lebih mulus dan ada periode tenang ([grafik 3](assets/grafik-3-akhir.png)) | Hentakan berkurang, robot jauh lebih stabil |

**Parameter akhir**

| Parameter | Nilai akhir |
|---|---|
| Kp (*base*) | 20 |
| Ki | 150 |
| Kd (*base*) | 0.5 |
| *Setpoint* sudut seimbang | −0.75° |
| Awal *exponential gain scaling* | 2.5° |
| *Deadzone* sudut | 0,3° |
| PWM minimum / maksimum | 22 / 210 |
| DLPF MPU6050 | 44 Hz |
| Kalman `R_meas` | 0.3 |
| Frekuensi *control loop* | 200 Hz (periode 5 ms, *hardware timer interrupt*) |

---

## 6. Hasil Pengujian & Data Eksperimen

### a. Grafik Serial Plotter

Garis *raw* = sudut dari *accelerometer* saja, garis *filtered* = sudut hasil Kalman *filter*. Sumbu vertikal dalam derajat.

**1. Perbandingan *raw* vs *filtered* (test/test_imu, Serial Plotter Arduino IDE)**

| Robot digoyang maju-mundur dengan tangan | Badan robot diketuk |
|---|---|
| ![IMU digoyang](assets/grafik-4-imu-digoyang.png) | ![IMU diketuk](assets/grafik-5-imu-diketuk.png) |

- Ketika digoyang: sudut *raw* berayun sekitar ±8°, sedangkan sudut ter-*filter* hanya sekitar ±1.5° dan halus. Saat robot didorong maju-mundur, *accelerometer* ikut membaca percepatan gerak sebagai kemiringan palsu. Kalman filter lebih mengandalkan *gyroscope* sehingga hanya mengikuti kemiringan yang benar-benar terjadi.
- Ketika Diketuk: sudut *raw* melonjak sesaat hingga −11° dan +12°, sedangkan sudut ter-*filter* tetap datar di sekitar 6° (posisi robot saat disandarkan). Hentakan sesaat tidak lolos ke sudut yang dipakai sistem kendali.

**2. Respon osilasi sudut saat menjaga keseimbangan (main.cpp, menu Plotter Bluefruit Connect)**

Garis merah = *raw*, garis biru = *filtered*.

| Tahap 2: DLPF 44 Hz | Tahap 3: `R_meas` 0.3 | Tahap 4: parameter akhir |
|---|---|---|
| ![Grafik awal](assets/grafik-1-awal.png) | ![Grafik R_meas](assets/grafik-2-rmeas.png) | ![Grafik akhir](assets/grafik-3-akhir.png) |

Rekaman lebih panjang dengan parameter akhir:

![Robot menyeimbangkan diri](assets/grafik-6-main-seimbang.png)

- Selama robot menyeimbangkan diri, sudut *raw* sangat berisik (sekitar ±20°, sesekali melonjak hingga −48°) karena *accelerometer* membaca hentakan roda.
- Sudut ter-*filter* tetap berada dalam sekitar ±3° di sekitar −1°, dekat *setpoint* −0.75°, sehingga robot tetap tegak.
- Dibanding tahap awal, osilasi sudut ter-*filter* setelah *tuning* menjadi lebih jarang dan muncul periode tenang.

### Pengujian Deadzone Motor (test/test_motor)

| Pengujian | Motor kiri | Motor kanan |
|---|---|---|
| PWM saat mulai berputar dari diam (*sweep* naik, 3 percobaan) | 50 (±20% duty) | 50 (±20% duty) |
| PWM saat berhenti berputar (diturunkan dari 120) | 20 (±8% duty) | 15 (±6% duty) |

- PWM untuk memulai putaran (50) jauh lebih besar dari PWM untuk mempertahankan putaran (15-20), karena gesekan statis gearbox TT lebih besar dari gesekan kinetisnya. Setiap kali roda berganti arah saat menyeimbangkan, roda melewati kondisi diam sehingga harus mengalahkan gesekan statis lagi. Inilah sumber *deadzone* motor.
- Motor kanan memiliki gesekan lebih kecil (berhenti di PWM 15) dibanding motor kiri (PWM 20), sehingga pada PWM yang sama kecepatan kedua roda sedikit berbeda.
- `MIN_PWM_BASE = 22` dipilih di atas batas berhenti kedua motor agar roda yang sedang berputar tidak macet, tetapi di bawah batas mulai (50) agar koreksi kecil tidak menyentak. Saat robot miring jauh, PWM minimum dinaikkan otomatis oleh *exponential gain scaling* hingga melewati batas mulai.

### b. Tabel Pengujian Performa (Uji Coba Mandiri)

Pengujian mandiri dilakukan pada 11 Desember 2026 di lantai keramik datar dengan
baterai terisi penuh (±8.2 V), menggunakan *firmware* akhir (`src/main.cpp`) dan
remote Bluefruit Connect mode pelan.

| No | Aspek yang diuji | Cara pengujian | Hasil | Status |
|---|---|---|---|---|
| 1 | Berdiri seimbang di tempat | Robot ditegakkan lalu dilepas tanpa disentuh | Robot berdiri mandiri selama 5 detik, osilasi sudut ±1-3° di sekitar setpoint −0,75° | Berhasil |
| 2 | Ketahanan terhadap gangguan | Badan robot didorong pelan dengan jari | Robot kembali tegak setelah 1 detik | Cukup Berhasil |
| 3 | Bergerak maju | Tombol atas ditekan | Robot berjalan maju sejauh 240 cm dalam 30 detik tanpa jatuh | Cukup Berhasil |
| 4 | Bergerak mundur | Tombol bawah ditekan | Bergerak mundur | Berhasil |
| 5 | Belok kiri / kanan | Tombol kiri / kanan ditekan | Bergerak sesuai dengan tombol yang ditekan | Berhasil |
| 6 | Berhenti saat tombol dilepas | Tombol maju dilepas | Robot melambat dan kembali seimbang di tempat (fitur anti-*drift*) | Cukup Berhasil |

---

## 7. Analisis Kendala & Evaluasi

| No | Kendala | Penyebab | Solusi yang diterapkan |
|---|---|---|---|
| 1 | *Buck converter* LM2596 panas dan berbau saat baterai dipasang | Kesalahan *wiring* | Polaritas dicek dengan multimeter, saklar dipasang seri hanya di jalur positif, *buck* diuji tanpa beban sebelum disambung ke ESP32 |
| 2 | MPU6050 tidak terbaca | Pin SCL di rangkaian (GPIO 17/18) berbeda dengan di kode | Pin di kode disamakan dengan *wiring*, memanfaatkan GPIO *matrix* ESP32 yang membolehkan I2C di pin mana pun |
| 3 | Sudut *accelerometer* dan *gyroscope* tidak searah pada versi awal kode | Tanda sumbu tidak konsisten antara `atan2` dan sumbu gyro | Sumbu disesuaikan dengan orientasi pemasangan (sudut dari `a_y, a_z`, laju dari gyro X) |
| 4 | Robot bergoyang dan bergeser sendiri (drift) | *Setpoint* belum tepat dan tidak ada *encoder* | Kalibrasi *setpoint* (−0,75°) dan anti-*drift dynamic setpoint* |
| 5 | Getaran mekanis pada IMU, sudut *raw* melonjak hingga ±25° | Hentakan roda dan getaran motor ikut terbaca *accelerometer* | DLPF internal 44 Hz, Kalman *filter* dengan `R_meas` lebih besar, MPU6050 dipasang kokoh |
| 6 | Robot bergetar (osilasi cepat ±1°) | *Limit cycle: deadzone* sempit + PWM minimum besar + *exponential gain* aktif terlalu cepat + *backlash gearbox* TT | *Deadzone* 0,3°, PWM minimum 22, *exponential* mulai 2,5°, Kd 0,5 (lihat tabel *tuning*) |
| 7 | *Deadzone* motor TT (tidak berputar pada PWM kecil) | Gesekan statis *gearbox*: motor baru berputar dari diam pada PWM 50, tetapi baru berhenti pada PWM 15-20 setelah berputar; motor kiri dan kanan tidak identik | Pemetaan *output* PID ke PWM minimum 22 (di atas batas berhenti) dan PWM minimum dinamis yang naik saat robot miring jauh |
| 8 | Penurunan tegangan baterai | Perilaku robot berubah saat baterai melemah | Pengujian selalu dengan baterai terisi penuh (±8,4 V), baterai diukur dengan multimeter |
| 9 | Estetika dan orientasi depan robot | Sisi dengan banyak kabel berada di depan | Arah maju *remote* dibalik lewat `DRIVE_DIR = -1` tanpa mengubah wiring maupun kendali keseimbangan |

Evaluasi:
- Kalman *filter* terbukti efektif memisahkan kemiringan sebenarnya dari *noise* akibat getaran.
- Sebagian besar ketidakstabilan berasal dari interaksi sistem kendali dengan karakteristik mekanis (*deadzone* dan *backlash* motor TT), bukan dari sensor. Hal ini dibuktikan oleh percobaan tahap 3, ketika perubahan *filter* tidak mengurangi osilasi.
- Perbedaan karakteristik motor kiri dan kanan (batas berhenti PWM 20 vs 15) dapat dikompensasi dengan *offset* PWM per motor.
- Pengembangan yang bisa dikembangkan selanjutnya adalah *rotary encoder* untuk kendali kecepatan yang lebih akurat, motor dengan *backlash* lebih kecil, dan *watchdog timer* untuk keandalan.

---

## 8. Kesimpulan & Video Demonstrasi

### Kesimpulan

1. Robot berhasil menjaga keseimbangan secara mandiri menggunakan MPU6050, Kalman *filter* 1D, dan PID dengan *exponential gain scaling* pada loop 200 Hz.
2. Kalman *filter* berhasil meredam noise *accelerometer* (lonjakan hingga ±20° atau lebih saat robot bergerak dan diketuk) menjadi osilasi sudut sekitar ±1-3° di sekitar *setpoint* −0,75°.
3. *Tuning* parameter kendali (*deadzone*, PWM minimum, awal *exponential gain*, Kd) mengurangi osilasi dan hentakan robot secara signifikan.
4. Robot dapat dikendalikan dari HP melalui BLE (Bluefruit Connect) untuk maju, mundur, dan belok tanpa kehilangan keseimbangan.
5. Pada uji coba mandiri, robot mampu berdiri seimbang secara mandiri selama 5 detik dengan osilasi sudut ±1-3°, kembali tegak dalam ±1 detik setelah didorong pelan, serta mampu bergerak maju sejauh 2,4 m dalam 30 detik (kecepatan rata-rata ±0,08 m/s) tanpa jatuh. Gerak mundur dan belok kiri/kanan sudah berjalan sesuai perintah *remote*, sedangkan pengereman saat tombol dilepas dan ketahanan terhadap gangguan masih perlu disempurnakan.

### Video demonstrasi

*Link* Video: https://drive.google.com/file/d/1tNPJH1iMIiGfK_JfWRurtt4Stv4c9C-9/view?usp=drivesdk 

---

## Struktur Repository

```
FP-Embed-SelfBalancingRobot-Kelompok19/
├── src/
│   └── main.cpp                       firmware utama (remote + plotter BLE)
├── test/
│   ├── test_imu/test_imu.ino          cek offset gyro + grafik raw vs filtered
│   └── test_motor/test_motor.ino      tes arah motor dan PWM minimum
├── assets/                            blok diagram, skematik, foto, grafik plotter
└── README.md                          laporan ini
```

### Cara menjalankan

1. Arduino IDE dengan board package esp32 by Espressif versi 3.x.
2. Board "ESP32S3 Dev Module", Flash Size 16MB, PSRAM OPI, Partition Scheme 16M Flash (3MB APP/9.9MB FATFS).
3. Upload `src/main.cpp`, biarkan robot diam ±2 detik untuk kalibrasi gyro, lalu tegakkan robot hingga aktif.
4. Buka aplikasi Bluefruit Connect, connect ke `SBR-Kelompok19`, pilih *Controller* → *Control Pad* untuk mengendalikan robot.
5. Untuk melihat grafik sudut, kembali ke menu awal lalu pilih *Plotter* (koneksi tidak terputus). Garis pertama = sudut *raw*, garis kedua = sudut ter-*filter*. Kembali ke *Controller* untuk mengendalikan lagi.

| Tombol | Fungsi |
|---|---|
| Atas / bawah | Maju / mundur (selama ditekan) |
| Kiri / kanan | Belok kiri / kanan (selama ditekan) |
| 1 | Mode pelan (kemiringan 1,0°) |
| 2 | Mode cepat (kemiringan 2,0°) |