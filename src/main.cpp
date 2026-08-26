/* =====================================================================
   LAZER HEDEF TAKIP KULESI - ESP32 (esp32dev) tarafi, KAMERA/PC SURUMU
   =====================================================================
   PC'den seri porttan "pan,tilt,laser\n" komutu gelir, 2 servo + lazer surulur.
   Hedefi PC tarafinda webcam ile python_takip/hedef_takip_v1.py buluyor.

   ---- BAGLANTI ----
   (Kucuk breadboard / kartin tek tarafi icin secildi: D13,D12,D14,D27,D26,
    D25,D33,D32,D35,D34,VN,VP,EN,VIN,GND. D34/D35/VN/VP giris-only, D12
    strapping pin oldugu icin kullanilmadi.)
   Pan servo  sinyal (turuncu/sari) -> D14 (GPIO14)
   Tilt servo sinyal (turuncu/sari) -> D27 (GPIO27)
   Lazer (KY-008) sinyal (S)        -> D26 (GPIO26)

   GUC (ONEMLI):
   - ESP32'nin GPIO'lari 3.3V'tur ama servo SIGNAL hatti bunu tolere eder.
   - Servolarin KIRMIZI (+) ucu     -> 4xAA pil paketinin + ucu (6V) veya ayri 5-6V kaynak
   - Servolarin KAHVE/SIYAH (-) ucu -> pil (-) ucu
   - Pil (-) ile ESP32 GND'sini MUTLAKA birlestir (ortak toprak!)
   - Servolari ESP32'nin 5V/3V3 pininden BESLEME (brownout/reset olur)
   - 1000uF kondansator: servo + ve - hatti arasina (akim sicramasi icin)
                         (uzun bacak = +, kisa bacak = -)

   Lazer (KY-008, 3 pin):
   - "-" pini  -> ESP32 GND
   - orta pin  -> ESP32 5V (VIN) veya 3V3
   - "S" pini  -> D26 (GPIO26)
   (Yanmazsa: bazi modullerde sadece S->D26 ve "-"->GND yeter, orta pin bos.)

   ---- KOMUT PROTOKOLU ----
   "pan,tilt,laser\n"   ornek: "95,120,1\n"
   pan/tilt: 0-180 derece, laser: 0 veya 1
   ===================================================================== */
#include <Arduino.h>
#include <ESP32Servo.h>

const int PAN_PIN   = 14;
const int TILT_PIN  = 27;
const int LASER_PIN = 26;

Servo panServo;
Servo tiltServo;

String line = "";

void applyCommand(int pan, int tilt, int laser) {
  pan  = constrain(pan, 0, 180);
  tilt = constrain(tilt, 0, 180);
  panServo.write(pan);
  tiltServo.write(tilt);
  digitalWrite(LASER_PIN, laser ? HIGH : LOW);
}

void processLine(String s) {
  s.trim();
  int c1 = s.indexOf(',');
  int c2 = s.indexOf(',', c1 + 1);
  if (c1 <= 0 || c2 <= c1) return;          // hatali satir, atla
  int pan   = s.substring(0, c1).toInt();
  int tilt  = s.substring(c1 + 1, c2).toInt();
  int laser = s.substring(c2 + 1).toInt();
  applyCommand(pan, tilt, laser);
}

void setup() {
  Serial.begin(115200);
  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(LASER_PIN, LOW);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400);
  tiltServo.attach(TILT_PIN, 500, 2400);

  applyCommand(90, 90, 0);  // baslangic: merkez, lazer kapali
  line.reserve(32);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      processLine(line);
      line = "";
    } else if (c != '\r') {
      line += c;
      if (line.length() > 30) line = "";   // tasma korumasi
    }
  }
}
