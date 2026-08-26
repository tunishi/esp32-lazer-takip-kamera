"""
=============================================================
 LAZER HEDEF TAKIP KULESI - PC Tarafi Vision/Takip Yazilimi (v1)
=============================================================

Bu dosya DONANIM OLMADAN, sadece laptop/telefon webcam'iyle test edilebilir.
Renkli bir hedefi (yesil/mavi top, kapak vs.) algilar, PID ile takip eder ve
servoya gidecek pan/tilt acilarini hesaplar. Su an servo komutu sadece ekrana
cizilir/yazdirilir; ESP32 gelince send_to_esp32() icine seri port eklenecek.

KURULUM:
    pip install opencv-python numpy

CALISTIRMA:
    python hedef_takip_v1.py

KONTROLLER (kamera penceresi acikken):
    q : cikis
    SOL TIK : color modunda hedefe tikla -> rengini otomatik secer (damlalik)
    m : mod degistir  (color = renk takibi  /  click = kutu cizip kitlen)
    t : click modunda hedef sec (fare ile kutu ciz, ENTER'a bas)
    e : hata kaynagi degistir (center = simdi test  /  laser = ileride boresight)
    s : PID/servo acilarini sifirla (merkeze al)

NOTLAR:
- "color" mod: hedefe SOL TIKLA, rengini kendi alir. Artik 6 kaydirici yok.
  Gerekirse "H Tol" (renk genisligi) ve "SV Alt" (isik toleransi) ile ince ayar yap.
  Hedef KIRMIZI OLMASIN (lazerin kirmizisiyla karismasin) - yesil/mavi sec.
- Renk ugrasmak istemezsen "m" ile click moduna gec: kutu ciz, renkten bagimsiz kitlenir.
- "center" hata kaynagi: hedefi karenin ortasinda tutmaya calisir -> simdi test icin.
- "laser" hata kaynagi: lazer noktasini hedefe surer (sabit kamera + gorsel servolama).
  Bu mod lazer gelince anlam kazanir; simdilik 'center' ile calis.
- ESP32 gelince: SADECE send_to_esp32() govdesini doldur. Geri kalan ayni kalir.
"""

import cv2
import numpy as np
import time

try:
    import serial  # pip install pyserial
except ImportError:
    serial = None

# ----------------------- AYARLAR -----------------------
# Kamera kaynagi:
#   PC webcam icin sayi  -> CAM_SOURCE = 0  (gerekirse 1, 2)
#   Telefon (IP Webcam)  -> CAM_SOURCE = "http://192.168.1.101:8080/video"
CAM_SOURCE = 0
FRAME_W, FRAME_H = 480, 640
FLIP_HORIZONTAL = False  # telefon kuleye monte: ayna KAPALI (kapali cevrimde sart)

# --- Seri port (Arduino / ESP32) ---
USE_SERIAL = True        # kart bagli degilse False yap (program yine calisir)
SERIAL_PORT = "COM3"     # Arduino IDE > Tools > Port'tan bak (Windows: COMx, Linux: /dev/ttyUSB0)
BAUD = 115200

# Servo aci sinirlari (SG90)
PAN_MIN, PAN_MAX = 0, 180
# TILT mekanik olarak sinirli -> kalibrasyonla bulunan guvenli bant.
TILT_MIN, TILT_MAX = 50, 165

# Montaja gore isaret yonu - takip ters yone giderse bunlari -1 yap
SIGN_PAN = -1
SIGN_TILT = +1

# Kontrol modu:
#  True  = DOGRUDAN ESLEME (tezgah testi): hedefin karedeki yeri -> servo acisi.
#          Kamera SABITken dogru olan bu (topu gez, kule ona donsun).
#  False = PID hata-nulleme: kamera kuleye monteyken / lazerli gorsel servolamada.
DIRECT_MAP = True

# Kilitlenme esigi (piksel): hata bundan kucukse "LOCK" + lazer ON
LOCK_THRESHOLD = 25

# Hedef blob icin minimum alan (gurultu eler)
MIN_TARGET_AREA = 300


# ----------------------- PID -----------------------
class PID:
    """Basit PID. Her karede piksel hatasini alir, derece cinsinden 'durtme' uretir."""
    def __init__(self, kp, ki, kd, out_limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit = out_limit
        self.integral = 0.0
        self.prev_error = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

    def update(self, error, dt):
        if dt <= 0:
            dt = 1e-3
        self.integral += error * dt
        # integral windup sinirla
        self.integral = max(-500.0, min(500.0, self.integral))
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.out_limit, min(self.out_limit, out))


# ----------------------- KARTA KOMUT GONDER -----------------------
# Protokol: "pan,tilt,laser\n"  ornek -> "95,120,1\n"
# Ayni protokol hem Arduino hem ESP32 icin gecerli; kart degisince sadece SERIAL_PORT degisir.
def send_to_esp32(ser, pan, tilt, laser_on):
    if ser is None:
        return
    try:
        ser.write(f"{int(pan)},{int(tilt)},{int(laser_on)}\n".encode())
    except Exception:
        pass


# ----------------------- YARDIMCILAR -----------------------
def nothing(_):
    pass


def make_tracker():
    """OpenCV surumune gore CSRT tracker olustur (API yeri degisebiliyor)."""
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()
    if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
        return cv2.legacy.TrackerCSRT_create()
    # son care: KCF
    if hasattr(cv2, "TrackerKCF_create"):
        return cv2.TrackerKCF_create()
    raise RuntimeError("Bu OpenCV surumunde CSRT/KCF tracker yok. opencv-contrib-python kur.")


def detect_color_target(hsv, lower, upper):
    """HSV eşigine gore en buyuk blob'un merkezini ve kutusunu dondurur."""
    mask = cv2.inRange(hsv, lower, upper)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    c = max(contours, key=cv2.contourArea)
    if cv2.contourArea(c) < MIN_TARGET_AREA:
        return None, mask
    x, y, w, h = cv2.boundingRect(c)
    cx, cy = x + w // 2, y + h // 2
    return (cx, cy, x, y, w, h), mask


def detect_laser_dot(frame):
    """Kirmizi + cok parlak noktayi bulur (gorsel servolama icin, ileride).
    Lazer yokken genelde None doner; sorun degil."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # kirmizi iki uçta + yuksek parlaklik
    m1 = cv2.inRange(hsv, (0, 70, 200), (10, 255, 255))
    m2 = cv2.inRange(hsv, (170, 70, 200), (180, 255, 255))
    mask = cv2.bitwise_or(m1, m2)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    if cv2.contourArea(c) < 3:
        return None
    M = cv2.moments(c)
    if M["m00"] == 0:
        return None
    return (int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"]))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ----------------------- ANA DONGU -----------------------
def main():
    cap = cv2.VideoCapture(CAM_SOURCE)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    if not cap.isOpened():
        print("Kamera acilamadi. CAM_SOURCE'u kontrol et:")
        print(" - Telefon ve PC ayni WiFi'da mi?")
        print(" - Adres http:// (https DEGIL) ve sonunda /video var mi?")
        print(" - IP Webcam'de server acik mi? Adresi tarayicida acip test et.")
        return

    # --- Seri portu ac (Arduino/ESP32) ---
    ser = None
    if USE_SERIAL and serial is not None:
        try:
            ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.05)
            time.sleep(2.0)  # Arduino acilista resetlenir, bekle
            print(f"Seri port acildi: {SERIAL_PORT} @ {BAUD}")
        except Exception as e:
            print(f"Seri port acilamadi ({SERIAL_PORT}): {e}")
            print("-> Komut gonderilmeyecek. Portu duzelt ya da USE_SERIAL=False yap.")
            ser = None
    elif USE_SERIAL and serial is None:
        print("pyserial kurulu degil: pip install pyserial  (simdilik komut gonderilmiyor)")

    # --- Renk secimi: 6 kaydirici yerine TIKLA-SEC + 2 kaydirici ---
    cv2.namedWindow("Ayar")
    cv2.createTrackbar("H Tol", "Ayar", 12, 40, nothing)    # renk araligi genisligi
    cv2.createTrackbar("SV Alt", "Ayar", 60, 255, nothing)  # isik/parlaklik toleransi (S-V alt sinir)

    # Ana pencere + fareyle renk secme (damlalik)
    cv2.namedWindow("Hedef Takip v1")
    state = {"hsv": None, "picked": None}  # picked = secilen rengin (H,S,V) merkezi

    def on_mouse(event, x, y, flags, param):
        # color modunda hedefe SOL TIK = o pikselin rengini hedef rengi yap
        if event == cv2.EVENT_LBUTTONDOWN and mode == "color" and state["hsv"] is not None:
            img = state["hsv"]
            y0, y1 = max(0, y - 3), min(img.shape[0], y + 4)
            x0, x1 = max(0, x - 3), min(img.shape[1], x + 4)
            patch = img[y0:y1, x0:x1].reshape(-1, 3)
            ph = int(np.median(patch[:, 0]))
            ps = int(np.median(patch[:, 1]))
            pv = int(np.median(patch[:, 2]))
            state["picked"] = (ph, ps, pv)
            print(f"Renk secildi -> H={ph} S={ps} V={pv}")

    cv2.setMouseCallback("Hedef Takip v1", on_mouse)

    pan, tilt = 90.0, 90.0           # baslangic: merkez
    pan_pid = PID(kp=0.025, ki=0.0, kd=0.004, out_limit=6.0)
    tilt_pid = PID(kp=0.025, ki=0.0, kd=0.004, out_limit=6.0)

    mode = "color"            # "color" | "click"
    error_source = "center"   # "center" | "laser"
    tracker = None
    prev_t = time.time()
    fps = 0.0

    print("Basladi. Kontroller: q=cikis m=mod t=hedef-sec e=hata-kaynagi s=sifirla")

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        if FLIP_HORIZONTAL:
            frame = cv2.flip(frame, 1)

        now = time.time()
        dt = now - prev_t
        prev_t = now
        fps = 0.9 * fps + 0.1 * (1.0 / dt if dt > 0 else 0.0)

        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # --- Hedefi bul ---
        target = None  # (cx, cy)
        box = None
        if mode == "color":
            state["hsv"] = hsv  # callback'in ornek alabilmesi icin guncel kareyi sakla
            if state["picked"] is not None:
                ph, ps, pv = state["picked"]
                h_tol = cv2.getTrackbarPos("H Tol", "Ayar")
                sv_min = cv2.getTrackbarPos("SV Alt", "Ayar")
                lo = np.array([max(0, ph - h_tol), sv_min, sv_min])
                hi = np.array([min(179, ph + h_tol), 255, 255])
                res, mask = detect_color_target(hsv, lo, hi)
                cv2.imshow("Maske", mask)  # hedef BEYAZ, gerisi siyah olmali
                if res:
                    cx, cy, bx, by, bw, bh = res
                    target = (cx, cy)
                    box = (bx, by, bw, bh)
            else:
                cv2.putText(frame, "Hedefe SOL TIKLA (renk sec)", (10, h - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
        elif mode == "click" and tracker is not None:
            ok, bb = tracker.update(frame)
            if ok:
                bx, by, bw, bh = [int(v) for v in bb]
                target = (bx + bw // 2, by + bh // 2)
                box = (bx, by, bw, bh)

        # --- Referans noktasi (hatanin sifir oldugu yer) ---
        if error_source == "laser":
            ref = detect_laser_dot(frame) or (w // 2, h // 2)
        else:
            ref = (w // 2, h // 2)

        # --- Kontrol ---
        laser_on = 0
        if target is not None:
            if DIRECT_MAP:
                # Tezgah: kamera sabit -> hedefin pikseldeki yeri direkt servo acisina
                pr = [PAN_MIN, PAN_MAX] if SIGN_PAN > 0 else [PAN_MAX, PAN_MIN]
                tr = [TILT_MIN, TILT_MAX] if SIGN_TILT > 0 else [TILT_MAX, TILT_MIN]
                pan = float(np.interp(target[0], [0, w], pr))
                tilt = float(np.interp(target[1], [0, h], tr))
                laser_on = 1  # hedef varsa kule ona bakiyor -> lazer ac
            else:
                ex = target[0] - ref[0]
                ey = target[1] - ref[1]
                dpan = pan_pid.update(ex, dt)
                dtilt = tilt_pid.update(ey, dt)
                pan = clamp(pan + SIGN_PAN * dpan, PAN_MIN, PAN_MAX)
                tilt = clamp(tilt + SIGN_TILT * dtilt, TILT_MIN, TILT_MAX)
                if abs(ex) < LOCK_THRESHOLD and abs(ey) < LOCK_THRESHOLD:
                    laser_on = 1
            send_to_esp32(ser, pan, tilt, laser_on)

        # --- HUD ciz ---
        cx_ref, cy_ref = ref
        # reticle
        cv2.drawMarker(frame, (cx_ref, cy_ref), (0, 255, 255),
                       cv2.MARKER_CROSS, 26, 1)
        cv2.circle(frame, (cx_ref, cy_ref), LOCK_THRESHOLD, (0, 255, 255), 1)
        if box is not None:
            bx, by, bw, bh = box
            col = (0, 0, 255) if laser_on else (0, 255, 0)
            cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), col, 2)
        if target is not None:
            cv2.line(frame, ref, target, (255, 0, 255), 1)
            cv2.circle(frame, target, 4, (255, 0, 255), -1)

        hud = [
            f"MOD: {mode}   HATA KAYNAGI: {error_source}",
            f"PAN: {pan:5.1f}   TILT: {tilt:5.1f}   LASER: {'ON' if laser_on else 'off'}",
            f"FPS: {fps:4.1f}",
            "sol tik: renk sec | m mod | t kutu sec | e hata kayn | s sifirla | q cikis",
        ]
        for i, line in enumerate(hud):
            cv2.putText(frame, line, (10, 22 + i * 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        if laser_on:
            cv2.putText(frame, "LOCK", (w - 110, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2, cv2.LINE_AA)

        cv2.imshow("Hedef Takip v1", frame)

        # --- Klavye ---
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("m"):
            mode = "click" if mode == "color" else "color"
            tracker = None
        elif key == ord("e"):
            error_source = "laser" if error_source == "center" else "center"
        elif key == ord("s"):
            pan, tilt = 90.0, 90.0
            pan_pid.reset()
            tilt_pid.reset()
        elif key == ord("t") and mode == "click":
            bb = cv2.selectROI("Hedef Takip v1", frame, False, False)
            if bb[2] > 0 and bb[3] > 0:
                tracker = make_tracker()
                tracker.init(frame, bb)

    cap.release()
    cv2.destroyAllWindows()
    if ser is not None:
        send_to_esp32(ser, 90, 90, 0)  # cikarken merkeze al + lazer kapat
        ser.close()


if __name__ == "__main__":
    main()