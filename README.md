<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/logo/gripatronic-ultron-white.png">
    <img src="docs/logo/gripatronic-ultron-black.png" alt="Gripatronic Ultron" width="560">
  </picture>
</p>

# Haptic Teleop Hand

A tendon-driven robot hand that copies my hand in real time, with a glove that lets me feel what each robot fingertip touches.

**Status (Dec 3, 2026):** The v1 right hand is printed and assembled on its table stand. Its servos are wired to the ESP32-S3, and I'm bringing them up one at a time with a keyboard test page. Webcam control is written and comes next, then the glove.

This builds on [Gripatronic](https://github.com/krishsingh2008/gripatronic-glove), the tendon glove I built in high school. Here the tendons drive a robot hand instead of my fingers.

| The build | The CAD |
|---|---|
| <img src="docs/photos/hand-upright.jpg" alt="v1 hand on its stand" height="500"> | <img src="docs/images/hand-v1-cad.png" alt="v1 hand CAD" height="500"> |

## Getting a finger to bend like mine

This was my build process. The first video is my first ever prototype, and as I learned more, each version got closer to a hand I could actually use.

| First prototype | Elastics added | Springing back |
|---|---|---|
| [![First prototype](docs/videos/1-first-prototype.gif)](docs/videos/1-first-prototype.mp4) | [![Elastics added](docs/videos/2-elastic-sequencing.gif)](docs/videos/2-elastic-sequencing.mp4) | [![Spring-back](docs/videos/3-elastic-spring-back.gif)](docs/videos/3-elastic-spring-back.mp4) |
| The tip curled first, so it would poke an object instead of wrapping it | Elastics changed the bending order, but the finger didn't spring back, and gravity kept it bent | Working out how much elastic cord it takes to open the finger again |

## How it works

```
 Glove (ESP32-S3)                            Hand (ESP32-S3)
 5 bend sensors      ── finger bend ──►      6 MG90S servos (5 fingers + thumb swing)
 5 vibration motors  ◄── fingertip force ──  5 FSR fingertip sensors
                     (3-wire cable now, ESP-NOW wireless later, 100 Hz)
```

- **Fingers:** 3D-printed with pinned hinges. Each finger is scaled 1.3x from my own hand. Fishing-line tendons wound onto servo spools curl the fingers, and elastic cord on the back of each knuckle opens them again.
- **Elastic tension:** each knuckle's cord winds onto a small wheel glued to an M2 screw, so a screwdriver from the back sets the tension.
- **Closing order:** the base knuckle bends first, like a real finger, so the hand wraps an object instead of poking it. Tendon lever arms shrink from 5.5 mm at the base to 3.5 mm at the tip.
- **Thumb:** two joints on a carrier that a sixth servo in the palm swings into opposition.
- **Forearm:** five servos in a printed tray behind the palm. The table stand holds the hand upright and carries the ESP32 board behind it.
- **Safety:** the firmware caps each fingertip's force, so servos never sit stalled. If the glove link drops, the hand relaxes.

![Wiring the hand](docs/photos/hand-wiring.jpg)

## Results so far (simulated, not yet measured)

The real firmware runs against a model of the hand with MG90S servos, tendons, elastics, a tennis ball and a lossy wireless link ([`sim/`](sim)).

| Metric | Target | Simulated | Measured |
|---|---|---|---|
| Glove-to-finger lag | < 50 ms | 56 ms | — |
| Fingertip touch to glove buzz | < 50 ms | 18 ms | — |
| Peak fingertip force (3 N limit) | ≤ 3.5 N | 3.5 N | — |
| Servo current, all 6, peak | < 6 A | 2.9 A | — |
| Hand opens after link loss | < 0.5 s | 0.38 s | — |
| Tennis ball hold (full-hand CAD sim) | — | 5.0 N | — |

## Roadmap

- [x] Finger prototypes rev A to G, printed and tested
- [x] Full hand CAD, scaled from my hand, then switched to a right hand
- [x] Firmware and full-hand simulation
- [x] v1 hand printed and assembled, upright on a table stand
- [x] Servos wired to the ESP32-S3, keyboard test tool
- [ ] All six servos moving and tuned; line guides at the spools
- [ ] Webcam control (sketch written)
- [ ] Full hand mirrors the glove, wired, then wireless
- [ ] Fingertip force sensing and glove feedback
- [ ] 2-axis wrist
- [ ] Measured results and demo video

## Repo layout

```
cad/v1/      current right hand: CadQuery source, STLs, print plates (Bambu P1S)
cad/         earlier revisions (rev B/C parts and scripts)
firmware/    haptic_hand (glove + hand), cam_hand (webcam), hand_keys (test tool), bring-up sketches
sim/         full-hand simulator and pin-map check
analysis/    upright-on-a-table tendon and elastic model
docs/        build log, photos, images
```

Build log: [docs/build-log.md](docs/build-log.md)
