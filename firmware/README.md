# Firmware (ESP32-S3 N16R8)

| Sketch | What it does |
|---|---|
| `haptic_hand/` | The main sketch. Runs both boards: the glove reads bend sensors, the hand drives the servos and reads fingertip force |
| `cam_hand/` | Drives the hand from a webcam (Chrome + MediaPipe hand tracking), before the glove exists |
| `hand_keys/` | Test tool: pick a finger in Chrome, up arrow closes, down arrow opens. Also measures the thumb swing's range |
| `servo_jog/`, `servo_keys/`, `esp32_check/` | Bring-up: one servo at a time, and a board check |

**Setup:** Arduino IDE, esp32 board package 3.x, board "ESP32S3 Dev Module", USB CDC On Boot: Enabled. No servo library: each sketch has `servo_ledc.h` in its folder. ESP32Servo assumes 16 PWM channels and the S3 has 8, so servos ended up sharing channels.

`servo_ledc.h` also holds the list of servos that close clockwise. They count down instead of up, so 0° is open for every finger.

## haptic_hand

1. Set `#define ROLE_HAND 1` and upload to the **hand** board. Change it to `0` and upload to the **glove** board.
2. **Link:** glove pin 17 to hand pin 18, hand 17 to glove 18, GND to GND. For wireless, uncomment `#define USE_ESPNOW` in `link.h`.

| What | Pins | Notes |
|---|---|---|
| Fingertip FSRs (hand) / bend sensors (glove) | 1, 2, 4, 5, 6 | Thumb to pinky. Each a divider with a 10k resistor from **3V3**, never 5 V |
| Servos (hand) | 11 thumb curl, 12 index, 13 middle, 14 ring, 15 pinky, 16 thumb swing | Signal only. Servo power from a separate 5 V supply, its GND joined to the board's GND, 1000 µF across it |
| Vibration motors (glove) | 11-15 | Each through a transistor with a flyback diode |
| Never use | 0, 3, 45, 46, 19, 20, 35-37, 43, 44 | Boot pins, USB and PSRAM |

**Tuning:** `OPEN[]` is the servo angle where each line is just snug, `FIST[]` the degrees past it for a full fist. `S6_OUT` and `S6_IN` are the thumb swing's end positions, measured with `hand_keys`.

## Simulation

`../sim/sim.cpp` runs the same control code (`hand_logic.h`) against a model of the hand: MG90S servos, tendons, elastics, a tennis ball, FSRs and a lossy ESP-NOW link.

```
g++ -O2 -std=c++17 sim/sim.cpp -o handsim && ./handsim
python3 sim/check_pins.py
```
