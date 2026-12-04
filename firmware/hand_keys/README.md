# Hand keys: test every servo from the keyboard

1. Arduino IDE: open `hand_keys.ino` (keep `servo_ledc.h` in the same folder). Board "ESP32S3 Dev Module",
   USB CDC On Boot: Enabled. Upload.
2. Close the Serial Monitor. Turn on the servo power.
3. Open `hand_keys.html` in Chrome, press **Connect ESP32**, pick the board's port.
4. Click a finger (or press 1-6). **Up arrow** closes it 5°, **down arrow** opens 5°. Hold Shift for 1°.
   All servos start at 0° (open) and go up to 180°.
5. Thumb swing: step it to the furthest-out and furthest-in positions, press **Swing: mark OUT** / **mark IN**, and copy
   the line into `cam_hand.ino` and `haptic_hand.ino`.

If a finger opens when you press up, its string is wrapped the wrong way round the spool. If a servo buzzes, open it:
you've pulled past where the finger stops.
