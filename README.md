# Autonomous Guided Vehicle (AGV)

Arduino Uno line-following AGV driven by an L298N H-bridge and a 5-channel analog QTR-style reflectance array on A0 to A4, following a white line on a dark mat. At startup it runs an 8 second calibration sweep, then tracks the line with a contrast-gated centroid of the white-reading sensors and steers the two drive wheels with PD differential steering (kp = 0.0625, kd = 1.4). A 4-state FSM (Follow, Advance, Pivot, Stopped) handles 90 degree and zigzag corners: it advances past the corner, pivots toward the turn side, and hands back to Follow when the new line is found. The experimental `line_follower_v2` rewrite adds a front HC-SR04 ultrasonic sensor for obstacle bypass.

Demo: https://youtu.be/9l_MDNHqrtk

## Hardware

- Arduino Uno
- L298N dual H-bridge motor driver (ENA/ENB jumpers installed; PWM on the inputs: left motor D10/D11, right motor D6/D9)
- Two DC drive motors with wheels, plus a ball caster
- 5-channel analog IR reflectance sensor array on A0 to A4 (left to right, seen from behind)
- HC-SR04 ultrasonic sensor, facing forward (Trig D4, Echo D2; used by `line_follower_v2` only)
- Two 18650 Li-ion cells (3.7 V, 2200 mAh) for the motors and board

## Libraries

- QTRSensors by Pololu (tested with 4.0.0), installable from the Arduino Library Manager

## Sketches

- `agv_line_follower/`: the main, last physically tested firmware (FSM plus PD controller)
- `line_follower_v2/`: from-scratch rewrite with continuous steering, box junction and finish handling, and HC-SR04 obstacle bypass (bypass not yet physically tested)
- `line_follower_v2_working/`: saved v2 before the obstacle bypass was added

See `docs/agv-reference.md` for wiring, calibration steps, track requirements, and test history.

## Build

Open `agv_line_follower/agv_line_follower.ino` in the Arduino IDE, select Arduino Uno, and upload. Serial Monitor runs at 9600 baud.
