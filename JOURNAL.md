---
title: "ZAV: Zero-Angle Vehicle"
github: "https://github.com/alaa-abbadi/ZAV"
description: "ZAV is a two-wheeled self-balancing robot. An IMU senses tilt 500 times a second, and an ESP32-S3 runs a cascaded PID controller that drives stepper motors under the robot to keep it at 0°. I'm designing the 3D-printed body in Onshape and a custom carrier PCB in KiCad. Phase 2 (ZAV-2) adds a 3-joint robot arm, with center-of-mass feedforward so it can grab things while balancing."
created_at: "2026-12-06"
total_time: "12h"
---

# December 6, 2026: initialized working on ZAV and finished its design
<!-- fabricate:entry 4929 -->

finished planning of ZAV
its basically a two-wheeled self-balancing robot with an arm, which leans back before the arm moves so it doesn't wobble.

Set up the Repo and readme. 
then set up the folders and made a parts list, journal, and 2 licenses, MIT for code, and CERN-OHL-P for hardware )

started learning CAD modelling

finished learning and designing the ZAV moving robot with an arm
has a chassis, 3 decks, battery holder, 6 axis arm, and a gripper
find wheels going from 90mm to 100mm 
fixed motors that now hang under the bottom deck used to scrape the ground at 5 degrees, now its 15 degrees.
shrank the deck gap from 57 to 25 mm
about 2kg total, 478 for the arm. and the centre of mass about 101 mm above the axle
colors are glossy dark blue frame, black servos and wheels,  white side shroud and horns
![](https://fabricate.hackclub-assets.com/6b7e62e989a81eac666a27e41b042f33815748267a5923fc548765607a96ceb3/image-png/Screenshot%202026-12-06%20at%209.29.38%E2%80%AFPM.png)
![](https://fabricate.hackclub-assets.com/b67df873ee11d19158856b3fdaf326ff4752dc0ae89a3400d1acfdeb9be227dd/image-png/Screenshot%202026-12-06%20at%209.29.48%E2%80%AFPM.png)
![](https://fabricate.hackclub-assets.com/1901c18bd28ef56c907071043da91634ed1bc32a4cb30a08d0ed27678a239a45/image-png/Screenshot%202026-12-06%20at%209.29.57%E2%80%AFPM.png)

**Total time spent: 5h**

# December 7, 2026: ZAV now has a body and a brain
<!-- fabricate:entry 5058 -->

ok so for today I locked in on the PCB.
schematic has 45 total parts ( which I spent a lot of time on lmao ) 
and including a really convenient feature that includes a kill switch that stops the motors if its pressed or unplugged.
and a servo bus chip
layout is a 100 x 80mm, fits the robot's middle deck, with the motion sensor (IMU) right above the axle
routed with priority for power, wide tracks, ground copper on both sides, and the design rules check passes except for some overlapping labels
![](https://fabricate.hackclub-assets.com/968e236777c70c8f9a81ef46ca8218e500f8ebd091b7e52e7a5704100bed5bf2/image-png/Screenshot%202026-12-07%20at%206.49.24%E2%80%AFPM.png)

**Total time spent: 5h**

# December 9, 2026: finding components for my cart list,PCB fixes, 3d print quot
<!-- fabricate:entry 5615 -->

okay so I did a bunch of stuff today

for PCB copper , I found out that 2 oz copper cost 35.80 dollars. so I widened the battery path instead. from 1.5mm to 3-4 mm, and stayed at 1 oz.

there was also an ESP 32 width problem. I picked a shut board but couldn't confirm its row spacing, so I added a second hole row so both 25.4 and 22.86 mm boards fit. its a smart idea cuz I didn't know if the board was the wide one or the narrow one. so I made the PCB fix both :>
the extra row is wired to the same pins so whichever row the socket sits in every signal stiff connects. it costs nothing on the PCB and it removes the risk of a 5 dollar board plus 2 weeks of shipping being wasted

for 3d prints 26 parts are exported from the CAD into STLs, JLC3DP quotes resin 65$ vs ABS >= 200. I picked resin and will tap M3 threads.

for tires JLC can't print TPU thinner than 10mm , so I switched to 95mm rubber o-rings

a lifehack shipping trick. I made the pcb ship in the same box as the print so it adds 0 dollars of shipping

![](https://fabricate.hackclub-assets.com/1422bece1435e9bb029c464012db1fb3608d07d43067d863d95c195e12feed57/image-png/Screenshot%202026-12-09%20at%207.06.43%E2%80%AFPM.png)

**Total time spent: 2h**
