# Build log

**Oct 2026.** Started as a full teleoperated arm. I narrowed it to a hand plus a 2-axis wrist so I could finish something that works well.

**Finger rev A and B.** Printed on a Bambu A1 in PLA. The hinge pins were too tight to push in, so I printed a fit coupon. It showed a 1.90 mm hole for a snug pin, 2.15 mm for a free-spinning pin, and 0.15 mm of slot clearance per side. Rev B used those numbers.

**What testing showed.** Pulling the tendon curled the fingertip first and the base last, so the finger would poke an object instead of wrapping it. The tip anchor for the fishing line was also hard to tie.

[![First prototype: the tip curls first](videos/1-first-prototype.gif)](videos/1-first-prototype.mp4)

*First prototype (Nov 5): pulling the line curls the tip first.*

![Tendon path](images/tendon_path.png)

**Finger rev C.**
- **Tendon lever arms:** 5.5, 4.5 and 3.5 mm from base to tip. The same pull gives the base the most torque, so it moves first (Leddy & Dollar 2019 recommend a base arm about twice the tip's).
- **Elastic tensioners:** I compared 10 designs and picked a screw capstan. The elastic cord's loop goes over an M2 screw, and each 1/8 turn winds on about 1.2 mm of cord. Every knuckle uses the same 1 mm cord, tuned with a screwdriver from the back of the hand.
- **Tip anchor:** the line now exits straight out of the fingertip into a knot pocket.
- **Screws:** all M2.
- **Checks:** 26 geometry checks pass, and a physics model closes the finger base → middle → tip with the palm up, sideways and down.

![Rev C](images/revC_views.png)

**Full hand CAD.** I simulated about 4,500 hand variations and ran a finger battle and a palm-shape battle inside the full hand. The winner holds a tennis ball against a 5 N push in its weakest direction (simulated).

**Electronics (Nov 2026).** Chose ESP32-S3 N16R8 boards: one on the glove, one on the hand, with all sensors on ADC1 pins so they keep working once the radio is on. The firmware is one sketch for both boards. The link is a 3-wire cable now, and ESP-NOW wireless is a one-line change.

**Simulation caught a bug.** My first force limiter let the fingertip reach about 5 N against a 3 N limit. The MG90S can't report its position, so the command ran far ahead of the servo and the limit acted too late. Capping how fast the command can change fixed it: the peak is now 3.5 N and no servo stalls.

**Scaled from my hand (Nov 14).** Every finger now has its own lengths, scaled 1.3x from a photo of my hand: middle 112 mm, ring 106, index 95, little 91, thumb 67.

**Elastic tensioners, again (Nov 18-24).** The ratchet click-wheel was fiddly, so each elastic now winds onto a small wheel glued to an M2 screw: turn the screw, the cord winds on. The wheels give 4 turns (about 58 mm of cord). The elastics loop round 1.75 mm filament cross-pins instead of tied knot holes.

[![Working out the spring-back](videos/3-elastic-spring-back.gif)](videos/3-elastic-spring-back.mp4)

*Nov 24: working out how much elastic cord it takes to spring the finger back open.*

**Upright on a table (Nov 21).** I want the hand standing fingers-up, so I modelled gravity on each segment. Each finger's base elastic has to pull at least 5 N at 100% stretch to lift the finger back open.

[![Elastics changing the bending order](videos/2-elastic-sequencing.gif)](videos/2-elastic-sequencing.mp4)

*Nov 21: elastics on the joints changed the order the knuckles bend in, but the finger didn't spring back up, and with gravity acting on it it stayed bent. That's what the model above is for.*

**Right hand (Nov 30).** I switched to a right hand. The CAD stays left-handed, and the palm, tray, thumb carrier, comb and stand are mirrored when they're exported. The palm's front got one smooth knuckle curve instead of steps. The spools got 4 mm lips and a knot hole you thread the line through.

**Tray and stand (Dec 1-3).** The MG90S connectors don't come off the cables, so the tray got a 5 mm slit in each servo frame for the cable. The first stand let the hand tip forward. The new one has a 208 x 112 mm base that reaches 70 mm out in front and holds the ESP32 terminal board behind the tray.

![v1 hand, CAD in a fist](images/hand-v1-cad-fist.png)

**Bring-up (Dec 3).** I built a keyboard test page (`firmware/hand_keys`) that drives any servo over USB from Chrome. What it turned up:
- **Servo library bug.** Pressing index moved the ring and middle moved the pinky. ESP32Servo assumes 16 PWM channels, but the ESP32-S3 has 8, so two servos ended up sharing one. I replaced it with a small wrapper (`servo_ledc.h`) that lets the board pick a free channel for each pin.
- **Split breadboard rails.** The power rails had a break in the middle, so some servos had no power until I bridged the gap.
- **Mirror-image servos.** In the right-hand tray, three servos close clockwise and two counterclockwise. A per-pin reverse list means 0° is open for every finger and each one gets its full travel.
- **A design miss.** The line leaves the spool about 25 mm higher than the hole it runs to in the tray wall. For the front servos that pulls it down at about 40°, so it rides off the bottom flange and jams under the spool. The fix is a printed guide at drum height in front of each spool.
- **Still open.** Index, middle and thumb curl don't move yet, which looks like power or wiring.

![Tray and servos](photos/hand-tray.jpg)

**Line guide (Dec 4).** The fix for the spool miss: a rail at drum height in front of the two front spools. Each line leaves its drum level, runs through a 2.5 mm slot over the rail, and only then drops to the wall. It slides down over the comb posts and the comb traps it, so the tray doesn't need reprinting. The back row needs no guide: the comb lifts those lines, so they pull up into each spool's top cone instead of down.

![Line guide](images/line-guide.png)

**Next.** Get all six servos moving, print the line guide, find the thumb swing's real range, then run the hand from the webcam.
