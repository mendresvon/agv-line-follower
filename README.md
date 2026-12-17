# Autonomous Guided Vehicle (AGV)

An Arduino Uno line follower that tracks a white line with a 5-sensor IR array and a 200 Hz filtered PD controller, and handles 90° turns, zigzags, a box junction, and a finish bar on one set of settings.

[Demo Video](https://youtu.be/9l_MDNHqrtk) · [Portfolio](https://von-mendres-portfolio.vercel.app/#work)

![The AGV: Arduino Uno, L298N driver, two 18650 cells, and a front HC-SR04](docs/agv.jpg)

## Context

Team project for my Intelligent Robotics course, built with teammates from the Electrical Engineering Department (電機系). I was the only CSIE student in the group. I helped with hardware assembly and wiring, wrote the Arduino Uno firmware, and tuned the steering controller (`kp`, `kd`) until the post-turn wobble was gone. Front HC-SR04 obstacle avoidance is in progress.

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

**Line-loss recovery.** While following, the firmware records which side the line was last on (`|error| > 0.3`). If the line disappears, a split cue or locked side (box, obstacle rejoin) overrides that, and the car spins toward it. This is how 90° turns work: the bar overshoots the corner, the line drops out on the turn side, and the spin brings it back.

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
| `line_follower_v3/` | Current version: v2 baseline plus the box count, for the two-box track. Completes that course on the physical track. |
| `line_follower_v2_working/` | v2 baseline. Completes the original one-box course on the physical track (see the demo video). Frozen. |
| `line_follower_v2/` | v2 plus HC-SR04 obstacle bypass. Same line-following code; adds `Halting`, `TurningOut`, and `Arcing`. Compiles, not yet tested on the floor. |
| `agv_line_follower/` | Earlier v1: thresholded position, unfiltered PD, `delay(10)` loop, and a 4-state FSM (`Follow`, `Advance`, `Pivot`, `Stopped`). Kept for reference. |

v2 was a rewrite rather than a fix. v1 switched between following and a scripted advance-then-pivot at corners, and at sharp zigzag vertices it sometimes passed, sometimes U-turned, and sometimes stopped. v2 steers continuously and lets line loss drive recovery.

**Obstacle bypass (`line_follower_v2/`).** The HC-SR04 echo is timed by a `CHANGE` interrupt on D2, so the 5 ms loop never blocks on a ping. Echo uses `INPUT_PULLUP`, so an unplugged sensor reads as "no echo" (999 cm) instead of noise. Two pings under 20 cm while following trigger: brake, spin right until two pings read over 35 cm, then arc left until the center sensor finds the line beyond the obstacle. The rejoin is handled like a 90° corner. The whole bypass gives up after 15 s.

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
| HC-SR04 Trig | D4 | `line_follower_v2/` only |
| HC-SR04 Echo | D2 | Interrupt pin, `line_follower_v2/` only |

The [underside photo](docs/agv-underside.jpg) shows the sensor bar, drive wheels, and caster. [docs/agv-reference.md](docs/agv-reference.md) has the full wiring notes and test log.

## Project layout

```
agv_line_follower/          v1 sketch (FSM + PD)
line_follower_v3/           current version, two-box track, physically tested
line_follower_v2_working/   v2 baseline, physically tested
line_follower_v2/           v2 + HC-SR04 obstacle bypass
docs/
  agv-reference.md          wiring, track requirements, test log
  agv.jpg                   hardware photo
  agv-underside.jpg         sensor bar and caster
```

## Build & upload

1. Install the Arduino IDE and add **QTRSensors** by Pololu from the Library Manager (tested with 4.0.0).
2. Open `line_follower_v3/line_follower_v3.ino` (or `line_follower_v2/line_follower_v2.ino` for the obstacle bypass).
3. Select **Arduino Uno** and upload.
4. Open Serial Monitor at **9600** baud. After reset, wait 2 s, sweep the sensor bar across the white line and the dark mat for 8 s at driving height, then set the car down centered on the line. It starts on its own.

Telemetry prints every 250 ms:

```
A0 A1 A2 A3 A4 | error | mode box [boxesDone] [| cm]
```

Sensor values are calibrated (white is low). `error` is -1 to +1, or `-` when the line is lost. `mode` is one letter (`W` waiting, `F` following, `C` coasting, `S` searching, `B` branching, `X` stopped, `E` finished, plus `H`/`T`/`A` for halt, turn out, and arc in the bypass build). `box` is the `BoxState` index, 0 to 3. v3 adds the number of boxes done. The bypass build adds the last distance in cm.

## Status & boundaries

- **Physically tested:** `line_follower_v3/` completes the two-box course. It runs a little past the finish line, and its success rate over many runs is not measured yet.
- **Physically tested:** `line_follower_v2_working/` completes the one-box course: straights, tight curves, 90° turns, zigzags, the box junction, and the finish bar (see the demo video).
- **Compiles, not physically tested:** the HC-SR04 obstacle bypass in `line_follower_v2/`. It was checked in a host simulator with no obstacle (same score as the baseline), but the simulator has no obstacle model, so the bypass itself is unverified.
- **Not implemented:** reversing out of a dead end.
- Junction side and bypass side are compile-time constants (`junctionSide`, `avoidSide`), both set to right.
