# Safety rules — read before powering anything

A 3S LiPo stores enough energy to start a fire. Steppers and a 1 kg robot falling over can pinch fingers and break parts. These rules are not optional.

## LiPo battery
1. **Charge only with a balance charger**, in balance mode, at **1C max** (2.2 A for 2200 mAh).
2. **Charge inside a LiPo bag**, on a non-flammable surface, and **never leave it charging alone**.
3. **Never go below 3.3 V per cell** (9.9 V pack). Firmware cuts at 10.5 V as a buffer.
4. **Storage voltage** (~3.8 V/cell) if not used for more than a few days.
5. **Puffy, dented or hot battery = retire it.** Don't charge it, don't puncture it.
6. Unplug the battery when not testing. Store in the bag.

## Wiring
- Fuse right after the XT60. Check polarity with a multimeter **before** first connection.
- Never plug/unplug stepper motors while the TMC2209 is powered (kills the driver).
- Set TMC2209 current (Vref) before connecting motors.

## Testing
- First balance tests: **tethered** (string from above) or held by hand, wheels off the table edge.
- Kill switch within reach, every single test.
- Firmware cuts motors past ~40° tilt (FALLEN state).
- Keep hair, fingers, cables away from wheels and arm joints.

## If something goes wrong
- Smoke or smell: kill switch, unplug battery if safe, move bag outside / onto concrete.
- LiPo fire: don't use water on a burning pack. Sand or a large amount of distance. Call for help.
