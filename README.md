# Autonomous Guided Vehicle (AGV)

An Arduino Uno line follower that tracks a white line with a 5-sensor IR array and a 200 Hz filtered PD controller, and handles 90° turns, zigzags, a box junction, and a finish bar on one set of settings.

[Demo Video](https://youtu.be/9l_MDNHqrtk) · [Portfolio](https://von-mendres-portfolio.vercel.app/#work)

![The AGV: Arduino Uno, L298N driver, two 18650 cells, and a front HC-SR04](docs/agv.jpg)

## Context

Team project for my Intelligent Robotics course, built with teammates from the Electrical Engineering Department (電機系). I was the only CSIE student in the group. I helped with hardware assembly and wiring, wrote the Arduino Uno firmware, and tuned the steering controller (`kp`, `kd`) until the post-turn wobble was gone. The latest sketch adds obstacle avoidance with a front HC-SR04.

## How it works

The car follows a white line on a dark mat. The sensor bar sits about 5 cm ahead of the drive axle and spans about 7 cm, so the line can leave the bar before the wheels reach a corner. Most of the firmware deals with that.

**Calibration.** On reset the car waits 2 s, then runs an 8 s `qtr.calibrate()` sweep while every sensor is passed over both the white line and the dark mat. It starts driving once the line sits centered under the bar.

**Fixed loop.** `loop()` busy-waits on `micros()` to a 5 ms period (`loopPeriodUs = 5000`), so the controller runs at 200 Hz and the derivative has a known `dt`.

**Line position.** Readings are inverted so high means "on the line", then gated: the brightest sensor must reach `minLineStrength` and the spread must reach `minContrast`, otherwise the line counts as lost. The darkest reading plus `noiseFloor` is subtracted as background, and the remaining weights give a continuous centroid from -1 (under the leftmost sensor) to +1 (rightmost). A line under all five sensors bypasses the contrast check, because the box edge and finish bar are wide lines, not noise.

**Steering.** PD on that error: `steer = kp * error + kd * derivative`, with the derivative passed through a first-order low-pass filter (`derivativeTau = 0.02` s). The derivative is reset on every return to `Following`, so a mode change never produces a kick. Left and right wheels get `base + steer` and `base - steer`.

**Track logic.** A mode machine sits on top of the PD loop:

| Mode | Behavior |
| :--- | :--- |
| `Waiting` | After calibration, until the line is centered |
| `Following` | PD steering |
| `Coasting` | Line lost while centered: drive straight for 250 ms (gap or line end) |
| `Searching` | Line lost off-center: spin toward the side it left on, up to 5 s |
| `Branching` | Exit the box: arc on the outer wheel with the inner wheel braked |
| `Stopped` | Search, coast, or branch timed out |
| `Finished` | Finish bar crossed |

A separate `BoxState` (`BeforeBox`, `EnteringBox`, `InBox`, `AfterBox`) tracks progress through the course. A wide line before the box is the box edge: the car crosses it and spins toward `junctionSide` (right). Inside the box, a patch at the outer sensor on that side is the exit branch, which triggers `Branching`. A wide line after the box is the finish bar. v3 counts boxes: a wide line starts the next box until `boxCount` (2) boxes are done, and only then means the finish. If the car meets a box edge at an angle, v3 drives straight across it instead of following the wrong side.

Zigzag vertices are the hard case. Near a sharp corner, the next leg often shows beside the current one as a second white patch. The firmware tracks which patch it is following, and the patch farther from it gives the turn side (`splitSide`). A wide reading shortly after a split is treated as the corner, not a bar (`cornerSplit`), so a corner seen from the side is not mistaken for the finish bar.

After `Stopped` or `Finished`, putting the car back centered on the line for 1 s restarts the run without recalibrating.

## Engineering notes

**Stall-compensated PWM.** Every speed is expressed as PWM above `stallPwm` (55), so a small steering command slows the inner wheel instead of stalling it. If the outer wheel would exceed `maxForward`, both wheels shift down together, which keeps the turn rate intact rather than clipping one side.

**Curve slowdown.** Base speed falls linearly from `straightSpeed` to `curveSpeed` as `|error|` grows to `slowdownError`, and drops straight to `curveSpeed` once a sharp-corner split is seen.

**Line-loss recovery.** While following, the firmware records which side the line was last on (`|error| > 0.3`). If the line disappears, a split cue or locked side (box) overrides that, and the car spins toward it. This is how 90° turns work: the bar overshoots the corner, the line drops out on the turn side, and the spin brings it back.

**Tuning history.** `kd` went from 4 to 12 after the car wobbled out of turns on the physical track. `straightSpeed` dropped from 55 to 40 and `maxForward` from 80 to 65 after overshoots at the box corners.

| Parameter | Value | Meaning |
| :--- | :--- | :--- |
| `stallPwm` | 55 | Lowest PWM that turns a wheel |
| `straightSpeed` | 40 | Base speed on straights (PWM about 95) |
| `curveSpeed` | 25 | Base speed at large error (PWM about 80) |
| `maxForward` / `maxReverse` | 65 / 40 | Wheel limits above stall |
| `kp` / `kd` | 60 / 12 | PD gains |
| `derivativeTau` | 0.02 s | Derivative low-pass time constant |
| `searchSpeed` | 18 | Spin speed when the line is lost |
| `branchSpeed` | 25 | Outer wheel speed leaving the box |

**Sketches.**

| Folder | What it is |
| :--- | :--- |
| `line_follower_obstacle/` | The latest version: v3 with faster settings, plus driving around boxes that stand on the line. Set for a one-box course (`boxCount` 1). |
| `line_follower_v3/` | The version before obstacle avoidance. Completes the two-box course on the physical track. The settings in the table above are from this one. |

The line following was rewritten once. The first version switched between following and a scripted advance-then-pivot at corners, and at sharp zigzag vertices it sometimes passed, sometimes U-turned, and sometimes stopped. The current design steers continuously and lets line loss drive recovery. v3 then added the box count. Earlier sketches are in the git history.

**Obstacle avoidance.** `line_follower_obstacle/` uses a front HC-SR04 to stop before a box on the line, drive around it, and rejoin the line behind it. It needs two practice passes first so the car can learn its motor balance and speeds; the comment at the top of the sketch explains how.

## Hardware & pinout

- Arduino Uno
- L298N dual H-bridge, ENA/ENB jumpers installed (PWM goes to the IN pins)
- Two DC gear motors with wheels, plus a ball caster
- 5-channel analog IR reflectance array, read with Pololu `QTRSensors` in analog mode
- HC-SR04 ultrasonic sensor, facing forward
- Two 18650 Li-ion cells (3.7 V, 2200 mAh)

| Signal | Uno pin | Notes |
| :--- | :--- | :--- |
| IR sensors, left to right (seen from behind) | A0, A1, A2, A3, A4 | Board pin marked A5 goes to Uno A0 |
| Left motor | D10, D11 | L298N OUT3 (red), OUT4 (black) |
| Right motor | D6, D9 | L298N OUT2 (red), OUT1 (black) |
| HC-SR04 Trig | D4 | Used by `line_follower_obstacle`, not by v3 |
| HC-SR04 Echo | D2 | Interrupt pin, used by `line_follower_obstacle`, not by v3 |

The [underside photo](docs/agv-underside.jpg) shows the sensor bar, drive wheels, and caster. [docs/agv-reference.md](docs/agv-reference.md) has the full wiring notes and test log.

## Project layout

```
line_follower_obstacle/     latest sketch, with obstacle avoidance
line_follower_v3/           version before obstacle avoidance
docs/
  agv-reference.md          wiring, track requirements, test log
  agv.jpg                   hardware photo
  agv-underside.jpg         sensor bar and caster
```

## Build & upload

1. Install the Arduino IDE and add **QTRSensors** by Pololu from the Library Manager (tested with 4.0.0).
2. Open `line_follower_obstacle/line_follower_obstacle.ino`.
3. Select **Arduino Uno** and upload.
4. Open Serial Monitor at **9600** baud. After reset, wait 2 s, sweep the sensor bar across the white line and the dark mat for 8 s at driving height, then set the car down centered on the line. It starts on its own.

Telemetry prints every 250 ms:

```
A0 A1 A2 A3 A4 | error | mode box boxesDone
```

Sensor values are calibrated (white is low). `error` is -1 to +1, or `-` when the line is lost. `mode` is one letter (`W` waiting, `F` following, `C` coasting, `S` searching, `B` branching, `X` stopped, `E` finished). `box` is the `BoxState` index, 0 to 3. `boxesDone` counts the boxes passed.

## Status & boundaries

- **Physically tested:** `line_follower_v3/` completes the two-box course. It runs a little past the finish line, and its success rate over many runs is not measured yet.
- The [demo video](https://youtu.be/9l_MDNHqrtk) shows the previous version on the earlier one-box course.
- **Reported working on the car:** `line_follower_obstacle/` (2026-12-30). Its success rate over many runs is not measured yet.
- **Not implemented:** reversing out of a dead end.
- Junction side is a compile-time constant (`junctionSide`), set to right.
