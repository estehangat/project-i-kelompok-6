#include <Wire.h>                // Library komunikasi I2C
#include <LiquidCrystal_I2C.h>  // Library LCD I2C
#include <MPU6050.h>            // Library sensor gyro MPU6050
#include <Servo.h>              // Library servo

// ==========================
// OBJECT (Inisialisasi objek perangkat)
// ==========================
LiquidCrystal_I2C lcd(0x27, 20, 4); // LCD alamat 0x27, ukuran 20x4
MPU6050 mpu;                        // Objek sensor MPU6050

Servo servoPitch; // Servo untuk sumbu Pitch
Servo servoRoll;  // Servo untuk sumbu Roll

// ==========================
// PIN (Deklarasi pin)
// ==========================
#define BTN 2            // Tombol untuk ganti mode
#define JOY_X A0         // Joystick sumbu X
#define JOY_Y A1         // Joystick sumbu Y
#define SERVO_PITCH 9    // Pin servo pitch
#define SERVO_ROLL 10    // Pin servo roll

// ==========================
// STATE (Variabel status sistem)
// ==========================
volatile bool changeModeRequest = false; // Flag interrupt tombol
bool modeAuto = true;                   // Mode awal: otomatis

bool sedangTransisi = false;           // Menandakan sedang transisi mode
unsigned long waktuTransisi = 0;       // Waktu untuk delay non-blocking
int stepTransisi = 0;                  // Step proses transisi

// ==========================
// CONTROL PARAM (Parameter kontrol)
// ==========================
float gainGyro = 0.5; // Sensitivitas gyro
float alpha = 0.2;    // Faktor smoothing (low-pass filter)

float pitchRateFiltered = 0; // Nilai pitch setelah filter
float rollRateFiltered = 0;  // Nilai roll setelah filter

// ==========================
// INTERRUPT (fungsi interrupt tombol)
// ==========================
void gantiMode() {
  // Jika tidak sedang transisi, izinkan ganti mode
  if (!sedangTransisi) {
    changeModeRequest = true;
  }
}

// ==========================
// FORMAT OFFSET (format angka offset servo)
// ==========================
String formatOffset(int val) {
  char buffer[6];
  sprintf(buffer, "%+04d", val); // Format +090 atau -090
  return String(buffer);
}

// ==========================
// HEADER MODE (tampilan mode di LCD)
// ==========================
void tampilkanMode() {
  String text;

  // Menampilkan mode aktif
  if (modeAuto) {
    text = "[AUTO] MANUAL";
  } else {
    text = "AUTO [MANUAL]";
  }

  // Menempatkan teks di tengah LCD
  int pos = (20 - text.length()) / 2;
  lcd.setCursor(pos, 0);
  lcd.print(text);
}

// ==========================
void setup() {
  Serial.begin(9600); // Inisialisasi serial monitor

  lcd.init();         // Inisialisasi LCD
  lcd.backlight();    // Nyalakan backlight

  Wire.begin();       // Mulai komunikasi I2C
  mpu.initialize();  // Inisialisasi MPU6050

  // Attach servo ke pin
  servoPitch.attach(SERVO_PITCH);
  servoRoll.attach(SERVO_ROLL);

  pinMode(BTN, INPUT_PULLUP); // Tombol dengan pull-up internal

  // Interrupt saat tombol ditekan
  attachInterrupt(digitalPinToInterrupt(BTN), gantiMode, FALLING);

  // Set posisi awal servo di tengah
  servoPitch.write(90);
  servoRoll.write(90);

  // Tampilan awal
  lcd.clear();
  lcd.setCursor(3, 1);
  lcd.print("SMART GIMBAL");
  delay(1000);
}

// ==========================
void loop() {

  // Jika ada request ganti mode
  if (changeModeRequest && !sedangTransisi) {
    sedangTransisi = true;
    stepTransisi = 0;
    waktuTransisi = millis();
    changeModeRequest = false;
  }

  // Jika sedang transisi
  if (sedangTransisi) {
    prosesTransisi();
    return;
  }

  // Jalankan mode sesuai status
  if (modeAuto) {
    modeOtomatis();
  } else {
    modeManual();
  }

  delay(20); // Delay kecil untuk stabilitas
}

// ==========================
// TRANSISI MODE (animasi perpindahan mode)
// ==========================
void prosesTransisi() {

  unsigned long now = millis();

  // Step-step transisi
  if (stepTransisi == 0 && now - waktuTransisi >= 500) {
    waktuTransisi = now;
    stepTransisi++;
  }

  else if (stepTransisi == 1 && now - waktuTransisi >= 500) {
    servoPitch.write(90); // reset pitch ke tengah
    waktuTransisi = now;
    stepTransisi++;
  }

  else if (stepTransisi == 2 && now - waktuTransisi >= 500) {
    servoRoll.write(90); // reset roll ke tengah
    waktuTransisi = now;
    stepTransisi++;
  }

  else if (stepTransisi == 3 && now - waktuTransisi >= 500) {
    modeAuto = !modeAuto; // ganti mode
    waktuTransisi = now;
    stepTransisi++;
  }

  else if (stepTransisi == 4 && now - waktuTransisi >= 500) {
    sedangTransisi = false; // selesai
  }

  // Tampilan LCD saat transisi
  lcd.clear();
  tampilkanMode();
  lcd.setCursor(3,2);
  lcd.print("SWITCHING...");
}

// ==========================
// MODE AUTO (menggunakan gyro)
// ==========================
void modeOtomatis() {

  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz); // Ambil data gyro

  // Konversi ke derajat per detik
  float pitchRate = gx / 131.0;
  float rollRate  = gy / 131.0;

  // FILTER (low-pass filter)
  pitchRateFiltered = (1 - alpha) * pitchRateFiltered + alpha * pitchRate;
  rollRateFiltered  = (1 - alpha) * rollRateFiltered  + alpha * rollRate;

  // Ambil posisi servo saat ini
  int currentP = servoPitch.read();
  int currentR = servoRoll.read();

  // DEADZONE (hindari noise kecil)
  if (abs(pitchRateFiltered) > 1) {
    currentP += pitchRateFiltered * gainGyro;
  }

  if (abs(rollRateFiltered) > 1) {
    currentR += rollRateFiltered * gainGyro;
  }

  // Batasi sudut servo
  currentP = constrain(currentP, 0, 180);
  currentR = constrain(currentR, 0, 180);

  // Gerakkan servo
  servoPitch.write(currentP);
  servoRoll.write(currentR);

  // ===== LCD =====
  lcd.clear();
  tampilkanMode();

  lcd.setCursor(0,1);
  lcd.print("Pitch:");
  lcd.print(pitchRateFiltered);

  lcd.setCursor(0,2);
  lcd.print("Roll :");
  lcd.print(rollRateFiltered);

  // Offset dari posisi tengah
  int offsetP = currentP - 90;
  int offsetR = currentR - 90;

  lcd.setCursor(0,3);
  lcd.print("S0:");
  lcd.print(formatOffset(offsetP));
  lcd.print(" S1:");
  lcd.print(formatOffset(offsetR));
}

// ==========================
// MODE MANUAL (pakai joystick)
// ==========================
void modeManual() {

  int x = analogRead(JOY_X); // baca joystick X
  int y = analogRead(JOY_Y); // baca joystick Y

  int posP = servoPitch.read();
  int posR = servoRoll.read();

  int deadzone = 50; // zona netral joystick

  int deltaX = 0;
  int deltaY = 0;

  // Mapping joystick ke pergerakan servo
  if (abs(x - 512) > deadzone) {
    deltaX = map(x, 0, 1023, -3, 3);
  }

  if (abs(y - 512) > deadzone) {
    deltaY = map(y, 0, 1023, -3, 3);
  }

  // Kontrol servo
  if (deltaX != 0 || deltaY != 0) {
    posP += deltaY;
    posR += deltaX;
  } else {
    // Kembali ke tengah jika tidak ada input
    posP += (90 - posP) * 0.05;
    posR += (90 - posR) * 0.05;
  }

  // Batasi sudut
  posP = constrain(posP, 0, 180);
  posR = constrain(posR, 0, 180);

  servoPitch.write(posP);
  servoRoll.write(posR);

  // ===== LCD =====
  lcd.clear();
  tampilkanMode();

  lcd.setCursor(0,1);
  lcd.print("Joy X:");
  lcd.print(x);

  lcd.setCursor(0,2);
  lcd.print("Joy Y:");
  lcd.print(y);

  int offsetP = posP - 90;
  int offsetR = posR - 90;

  String row4 = "S0:" + formatOffset(offsetP) + " S1:" + formatOffset(offsetR);
  int pos = (20 - row4.length()) / 2;

  lcd.setCursor(pos, 3);
  lcd.print(row4);
}
