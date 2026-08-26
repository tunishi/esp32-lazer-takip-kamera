"""
=============================================================
 SERVO KALIBRASYON ARAYUZU  (kamera yok, sadece elle oynatma)
=============================================================
PAN/TILT kaydiricilarini surukle -> servo canli hareket eder.
Guvenli min/max acilari bul, "m" ile not al (konsola yazilir), bana soyle.

KURULUM:  pip install opencv-python numpy pyserial
CALISTIR: python servo_kalibrasyon.py

KONTROLLER:
    PAN / TILT kaydiricilari : servoyu oynat (0-180)
    LAZER kaydiricisi        : 0/1
    m : su anki PAN+TILT degerini NOT AL (konsola + ekrana yazar)
    c : servolari merkeze (90,90) al
    q : cikis

Ayni seri protokol: "pan,tilt,laser\n"  (Arduino/ESP32 firmware'i ile uyumlu)
"""

import time
import numpy as np
import cv2

try:
    import serial
except ImportError:
    serial = None

# ----------------------- AYARLAR -----------------------
SERIAL_PORT = "COM4"     # Arduino'nun portu (hedef_takip ile ayni)
BAUD = 115200


def nothing(_):
    pass


def main():
    ser = None
    if serial is not None:
        try:
            ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.05)
            time.sleep(2.0)  # kart reset bekle
            print(f"Seri port acildi: {SERIAL_PORT}")
        except Exception as e:
            print(f"Seri port acilamadi ({SERIAL_PORT}): {e}")
            print("-> Servo hareket etmez ama arayuz yine acilir.")
            ser = None
    else:
        print("pyserial yok: pip install pyserial")

    cv2.namedWindow("Kalibrasyon")
    cv2.createTrackbar("PAN",   "Kalibrasyon", 90, 180, nothing)
    cv2.createTrackbar("TILT",  "Kalibrasyon", 90, 180, nothing)
    cv2.createTrackbar("LAZER", "Kalibrasyon", 0, 1, nothing)

    marks = []  # not alinan (pan, tilt) degerleri

    while True:
        pan   = cv2.getTrackbarPos("PAN", "Kalibrasyon")
        tilt  = cv2.getTrackbarPos("TILT", "Kalibrasyon")
        laser = cv2.getTrackbarPos("LAZER", "Kalibrasyon")

        if ser is not None:
            try:
                ser.write(f"{pan},{tilt},{laser}\n".encode())
            except Exception:
                pass

        # --- ekran ---
        canvas = np.zeros((260, 560, 3), np.uint8)
        cv2.putText(canvas, f"PAN : {pan:3d}", (20, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"TILT: {tilt:3d}", (20, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 200, 255), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"LAZER: {laser}", (20, 140),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255) if laser else (120, 120, 120),
                    2, cv2.LINE_AA)
        cv2.putText(canvas, "m: not al   c: merkez(90,90)   q: cikis", (20, 180),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)

        # son notlar
        y = 210
        for i, (mp, mt) in enumerate(marks[-2:]):
            cv2.putText(canvas, f"NOT {len(marks)-len(marks[-2:])+i+1}: PAN={mp} TILT={mt}",
                        (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1, cv2.LINE_AA)
            y += 28

        cv2.imshow("Kalibrasyon", canvas)

        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("m"):
            marks.append((pan, tilt))
            print(f"NOT {len(marks)}: PAN={pan}  TILT={tilt}")
        elif key == ord("c"):
            cv2.setTrackbarPos("PAN", "Kalibrasyon", 90)
            cv2.setTrackbarPos("TILT", "Kalibrasyon", 90)

    if ser is not None:
        try:
            ser.write(b"90,90,0\n")
        except Exception:
            pass
        ser.close()
    cv2.destroyAllWindows()

    if marks:
        print("\n--- ALINAN NOTLAR ---")
        for i, (mp, mt) in enumerate(marks):
            print(f"NOT {i+1}: PAN={mp}  TILT={mt}")


if __name__ == "__main__":
    main()