# Line-following AGV reference

## Hardware and setup

- The car uses an Arduino Uno, an L298N motor driver, two drive wheels, a ball caster, and five analog infrared sensors. It follows a white line on a dark mat.
- The distance from the drive-wheel axle to the light-sensing elements is about **5 cm**. The user measured it with the iPhone Measure app. The total span from the first sensor to the fifth sensor is about **7 cm** (~1.75 cm center-to-center spacing between adjacent sensors), as corrected by the user.
- The [underside photo](agv-underside.jpg) shows the sensor board, drive wheels, and caster.
- Viewed from behind the car facing forward, the sketch expects Uno A0 through A4 from left to right. The user reported that the sensor board pin marked A5 connects to Uno A0.
- The sketch uses Uno D10/D11 for the left motor and D6/D9 for the right motor. The L298N ENA and ENB jumpers stay installed because the sketch sends PWM to the inputs. The reported motor leads are left red to OUT3 and black to OUT4, and right red to OUT2 and black to OUT1.
- On reset, wait 2 seconds, sweep every sensor across both the white line and the dark mat for 8 seconds at normal driving height, then put the middle sensor over the line during the final 2 seconds. Serial Monitor runs at 9600 baud. Calibrated white readings are low. A centered line position is near 2000.

## Track requirements and driving history

- The 90° and zigzag tracks are on separate mats. The same uploaded sketch, with the same settings, must handle both. Check tight curves as well.
- In physical runs, the car followed a straight line and often made the 90° turn. On some runs it kept swinging left and right after the turn, overshot, made a U-turn, or stopped. The clip D99949CF-BE2E-4007-AB8B-D34C1E3B1F32.MP4 shows the reported problem around 00:10 to 00:17.
- The user reported humming and premature stalls with cruise/max PWM of 60/90. Restoring 100/130 resolved those premature stops in that test. Test starts from rest on the mat after changing speed.
- A larger tracking rewrite based on the TA controller performed worse on the first portion of the track. The user also reported more failed 90° turns with steering divisor 22. The current file uses steering divisor 16 and derivative divisor 2. The reviewed threads give no physical result for that final pair.
- One historical simulation tested a brief backup after a post-turn stop. It improved zigzag completions from 982 to 988 out of 1,280 and matched the baseline motor commands on 316 simulated 90° runs. The current file has no reverse recovery. The simulation applies to the historical version.

- Physical test on 2026-12-03 (fresh battery, cruise/max 90/120, kp 0.0625, kd 1.4, pivotSpeed 60, pivot exits when A1/A3 on the turn side or A2 sees the new line): straight lines and curves fine, 90° turns better with less overturning. Sharp zigzag corners (~35-45°) sometimes pass, sometimes U-turn, and sometimes the car stops.

- 2026-12-06: started a from-scratch rewrite in `../line_follower_v2/line_follower_v2.ino` (smooth weighted position, fixed 5 ms loop, filtered derivative, stall-compensated motor output, slowdown with error, spin toward last-seen side when the line is lost). It compiles for the Uno; no physical test yet. `agv_line_follower.ino` (originally `sketch_nov5a.ino`) is unchanged and remains the last tested version.
- 2026-12-10: v2 gained the new-track logic: box junction (a wide line before the box locks a spin toward `junctionSide`, the exit branch on that side triggers an arc, a wide line after the box is the finish), sharp-corner split cue for the zigzag (the patch farther from the followed one gives the turn side; a wide line soon after a split is treated as the corner, not a bar), and stop-on-dead-end. **Simulation only, not physically tested:** host simulator with estimated track geometry (tile about 35 cm), randomized motor, sensor and placement parameters. Nominal runs pass in both directions; 281/300 pass in a realistic randomized sweep and 188/200 in a harsher one. Remaining simulated failures: box entry missed at steep angles, occasional false finish or stop at zigzag vertices. Compiles for the Uno (36% flash, 16% RAM).
- Physical test on 2026-12-10, v2 on the new track: with kp 60 and kd 4 the car wobbled after turns, so kd went to 12. With kd 12 it sometimes finished, and sometimes overshot the first box corners and got lost. Then straightSpeed went to 40 (was 55) and maxForward to 65 (was 80), and a restart without recalibration was added (stop, place the car centered on the line, it starts after 1 s). With that version, it finished the course after a restart. Box and zigzag reliability over several runs is not yet known.
- 2026-12-10, obstacle bypass added to v2 (senior's request; reversing comes later). Sensor: HC-SR04 facing forward, Trig D4, Echo D2 (interrupt pin, so the 5 ms loop never waits). Logic: 2 pings under `obstacleCm` (20) while following, then stop `avoidStopMs`, spin toward `avoidSide` (+1 = right) until 2 pings read over `clearCm` (35) plus `avoidExtraMs`, then arc back (`arcInner`/`arcOuter`) until the center line sensor finds the line after first losing the old one. Seeing the obstacle again during the arc turns out further. Log letters H (halt), T (turn out), A (arc), plus distance in cm. **Not physically tested.** The simulator has no obstacle model; with no obstacle it scores the same as before the change (261/300, same seed). Compiles at 41% flash.
- Saved copy of the working v2 (before the obstacle bypass, finishes about 90% of runs): `../line_follower_v2_working/line_follower_v2_working.ino`. Upload it to go back.
- Obstacles will be big, like a box. The bypass does not measure size: it hugs the box (each time the arc turns into it, the sensor sees it and the car turns out again), then meets the line beyond it, possibly nearly square. The rejoin is handled like a 90° corner: `lastSide` locked to `avoidSide` and the wide-line check (box edge, finish) off until the car settles or a search reacquires the line. Bypass timeout raised to 15 s. Still not physically tested.

## Diagnosing the next run

- On a stop or overshoot, capture the five sensor values, line position, line visibility, and mode around the failure. Check whether it occurs during forward advance, during the pivot, or after normal following resumes.
- A uniform reading across the five sensors can fail the contrast check. In the current sketch, losing the line in Follow starts a pivot if there is a recent turn cue. Otherwise it stops. Check the logged readings before attributing a physical stop to this path.
- Use [the sketch](../agv_line_follower/agv_line_follower.ino) for current controller settings. Use the last successful floor test as the baseline when tuning.

## Source threads

- [Fix 90-Degree Turns and Curves](t3-thread://v2/22ea0b24-95b6-4a3e-9c2b-c660a1350fad/341c5202-32e5-47f9-bae8-1d5a19c1dee4)
- [Zigzag Track Preemptive Preparation](t3-thread://v2/22ea0b24-95b6-4a3e-9c2b-c660a1350fad/1d407a2b-3a66-4c5a-b5a7-a4329b265bd0)
- [Restore Robot Speeds](t3-thread://v2/22ea0b24-95b6-4a3e-9c2b-c660a1350fad/import:codex:01a21865-eba2-7232-92c4-f209ce7db0be)
- [Check sensor 5V connection](t3-thread://v2/22ea0b24-95b6-4a3e-9c2b-c660a1350fad/import:codex:01a21338-7bed-7491-980a-9a6db793e0cb)
- [Identify key project pieces](t3-thread://v2/22ea0b24-95b6-4a3e-9c2b-c660a1350fad/import:codex:01a21334-d040-7e50-b316-e33a681032e7)
