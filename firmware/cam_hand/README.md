# Cam Hand: drive the hand from your webcam

Tests the hand before the glove exists. Chrome tracks your hand (Google MediaPipe hand tracker), turns each finger's
bend into 0-100 %, and sends it to the ESP32 over the USB cable, the same way servo_keys did.

## Setup
1. Arduino IDE: open `cam_hand.ino`. Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled. Upload.
2. **Close the Serial Monitor** (it holds the port).
3. Double-click `cam_hand.html` so it opens in **Chrome** (or Edge). Allow the camera. It needs internet the first
   time to load the tracker.
4. Press **Connect ESP32** and pick the board's port.
5. Calibrate: hand open (fingers spread, thumb out), press "Calibrate: open hand". Make a fist with your thumb tucked
   across, press "Calibrate: fist". It remembers these.

## Wiring
Same as the main firmware: signal wires on GPIO 11 (thumb), 12 (index), 13 (middle), 14 (ring), 15 (pinky),
16 (thumb swing). Servo power from the 5 V supply, **ground shared with the ESP32**. Only plug in the servos you
have built; the others' pins just sit idle.

## Buttons
- **Camera on / off:** off turns the webcam off and stops sending, so the hand opens after 1 s and waits. On starts it again.
- **Finger angles / Tip distance:** two ways to measure each finger. *Finger angles* adds up the bend at every joint.
  *Tip distance* uses how close each fingertip is to the centre of your palm. Each mode keeps its own calibration,
  so calibrate open hand and fist once in each.

## What you see
Your hand is drawn over the video, each finger coloured blue (open) to orange (closed) with its % at the tip. The
line under the bars shows frames per second and how squarely your palm faces the camera.

## Behaviour
- **Any angle, any distance:** bend is measured from the joint angles of the tracker's 3D hand, so turning, tilting
  or moving your hand closer doesn't change the numbers. Most accurate with the palm toward the camera: when the hand
  is edge-on, fingers hide behind each other and the tracker guesses, so the page smooths harder then.
- **Speed-aware smoothing (One Euro filter):** while a finger is still, its jitter is smoothed out; when it moves
  fast, smoothing drops away so the robot keeps up.
- Each finger's servo goes from its OPEN angle (line just snug) to OPEN + FIST (thumb 100, others 141). Set both
  at the top of the sketch once you've tuned the fingers.
- Servos move at most 8 deg per 20 ms (a full fist in about 0.35 s), so a tracking glitch can't yank the line.
- If the page stops sending for 1 s (hand out of frame, tab closed, cable pulled), the hand opens.
- Without the webcam: type `H 0 100 0 0 0 0` in the Serial Monitor (New Line) to close only the index.
