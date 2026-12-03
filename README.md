# Laser Target-Tracking Turret — PC / Camera Variant

Two-axis laser turret where the vision and control logic run on a PC and the microcontroller only
drives the actuators. A webcam (or a phone used as an IP camera) finds the target with OpenCV,
the PC computes pan/tilt angles, and sends them over USB serial to an ESP32 that moves two servos
and switches the laser.

<!-- TODO: photo of the turret -->
<!-- TODO: GIF of the tracking window following a target -->

> The standalone, camera-free ESP32 variant lives in [esp32-lazer-takip](https://github.com/tunishi/esp32-lazer-takip).

## How it works

**PC side — `python_takip/hedef_takip_v1.py`**

- Two target modes, switchable at runtime:
  - **color** — click the target in the camera window to sample its color; tracking uses an HSV
    threshold and the largest blob above a minimum area.
  - **click** — draw a box around the target and an OpenCV CSRT tracker follows it regardless of
    color.
- Two control modes:
  - **direct mapping** (default, for a fixed camera) — target position in the frame maps straight
    to a servo angle.
  - **PID error-nulling** (for a camera mounted on the turret) — a per-axis PID turns the pixel
    error into angle corrections, with output and integral-windup limits.
- When the error falls below a pixel threshold the target is treated as locked and the laser is
  switched on.
- Tilt is clamped to a calibrated 50–165° band to stay inside the mechanism's safe range.

**Microcontroller side — `src/main.cpp` (ESP32)**

Reads newline-terminated `pan,tilt,laser` commands at 115200 baud (e.g. `95,120,1`), clamps the
angles to 0–180° and drives the servos and laser. Malformed or overlong lines are dropped.

**`python_takip/servo_kalibrasyon.py`** — slider UI that moves the servos by hand over the same
serial protocol, used to find each axis's safe min/max angles.

## Hardware

| Part | ESP32 pin |
|---|---|
| Pan servo (SG90) signal | GPIO14 |
| Tilt servo (SG90) signal | GPIO27 |
| Laser module (KY-008) `S` | GPIO26 |

Servos run from a separate 5–6 V supply (4×AA) with a common ground to the ESP32 and a
1000 µF capacitor across the servo supply.

## Run

Flash the ESP32 with [PlatformIO](https://platformio.org/):

```bash
pio run -t upload
```

Then on the PC:

```bash
pip install opencv-contrib-python numpy pyserial
python python_takip/hedef_takip_v1.py
```

Set `SERIAL_PORT` and `CAM_SOURCE` at the top of the script. With `USE_SERIAL = False` it runs
with only a webcam, without any hardware attached.

Keys: `m` switch target mode · `t` select box (click mode) · `s` reset to center · `q` quit.

## Stack

`Python` · `OpenCV` · `NumPy` · `pyserial` · `C++` · `ESP32 (Arduino framework)` · `PlatformIO`
