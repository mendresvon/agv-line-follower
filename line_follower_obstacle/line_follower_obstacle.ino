// Obstacle version: line_follower_v3 plus going around boxes that stand on the line.
// Reported working on the real car on 2026-12-30. The success rate over many runs
// has not been measured.
//
// Do two practice passes before the first real run, and again after changing
// straightTrim. Put the car on a straight line and hold a hand still in front of
// it, 60 cm to 1 m away. Take the hand away when the car starts to turn: it
// drives around nothing and comes back to the line. That is how it learns its
// motor balance and speeds. It keeps them when the power is off.
//
// Made for a box with at least 35 cm of line before it. Behind it the line may turn
// a corner after about 8 cm or more, as long as it turns toward the passing side.
// The car passes on the side the line came from at the last corner, because the mat
// goes on there. It needs about 41 cm of dark mat on that side.
//
// Idea: steer a little all the time, in proportion to how far off the line is,
// instead of switching between "follow", "advance" and "pivot" modes.
//   1. Position is a smooth weighted average of all five sensors (no threshold
//      steps), so it slides continuously from -1 (far left) to +1 (far right).
//   2. The loop runs on a fixed 5 ms period, and the derivative is low-pass
//      filtered, so the D term damps motion instead of kicking.
//   3. Motor commands are measured above the stall PWM, so a small steering
//      command gives a small turn instead of stopping the inner wheel.
//   4. Forward speed drops as the error grows: fast on straights, slower and
//      tighter in curves and corners.
//   5. If the line disappears, spin toward the side it was last seen on until
//      it comes back. This handles 90 degree turns and zigzag corners because
//      the sensors sit about 5 cm ahead of the axle.
//   6. The box (a rectangle the line splits around) is a junction. Where the
//      line splits, the car always takes the junctionSide branch, follows that
//      side of the box, and leaves by the first branch on the same side.
//      The car counts boxes: a line across all five sensors is the next box until
//      boxCount boxes are done. After the last box it is the finish bar.
//   7. An obstacle on the line (HC-SR04 ultrasonic sensor): stop, then drive
//      around it in steps: turn out, drive out, turn parallel, drive past, turn
//      in, drive in. All lines are ignored until the drive in. Once the sensors
//      meet the line, drive until the wheels are over it, then spin forward onto
//      it and follow on.
//      Works for any number of obstacles.
//   8. Beside an obstacle there is no line to correct mistakes, so the car
//      measures itself. The front sensor gives its speed on the way there, the
//      line passing under the sensors gives its turn speed, and the angle at
//      which it crosses the line again gives its motor balance.

#include <EEPROM.h>
#include <QTRSensors.h>

QTRSensors qtr;

const uint8_t sensorCount = 5;
// Left to right as seen from behind the car.
const uint8_t sensorPins[] = {A0, A1, A2, A3, A4};
uint16_t sensorValues[sensorCount];

struct Motor
{
  uint8_t input1;
  uint8_t input2;
  bool reverse;
};

// Same wiring as sketch_nov5a. Keep both L298N enable jumpers installed.
const Motor leftMotor = {10, 11, true};
const Motor rightMotor = {6, 9, true};

// HC-SR04 facing forward: VCC to 5V, GND to GND, Trig to D4, Echo to D2.
// Echo must be on D2 or D3 (interrupt pins) so the loop never waits for it.
const uint8_t trigPin = 4;
const uint8_t echoPin = 2;

// ---------------------------------------------------------------- Settings --
// Speeds are in "PWM above stall": 0 means the wheel just starts to turn.
const int stallPwm = 55;          // Lowest PWM where a wheel turns. Tune first.
const float straightSpeed = 50;   // On a straight line (PWM about 105).
const float curveSpeed = 35;      // At large error (PWM about 90).
const float slowdownError = 0.5;  // Error at which the car reaches curveSpeed.
const float maxForward = 80;      // Cap for the outer wheel (PWM about 135).
const float maxReverse = 40;      // How far the inner wheel may reverse.

const float kp = 80;              // Steering per unit of error.
const float kd = 18;              // Steering per unit of error per second.
const float derivativeTau = 0.02; // Seconds of smoothing on the derivative.

const float searchSpeed = 18;     // Spin speed when the line is lost.
const float searchPushMs = 250;   // Still not found after this long: the wheels may be stuck, push harder.
const float searchPushRate = 60;  // By this much more PWM per second,
const float searchPushMax = 15;   // up to this much.
const float sideError = 0.3;       // Last error beyond this: the line left on that side.
const unsigned long coastMs = 250;       // Lost while centered: drive straight this long.
const uint8_t restartFrames = 200;        // Centered readings (1 s) that restart the car after a run.
const unsigned long searchLimitMs = 5000; // Give up and stop after this long (one full spin at a slow speed).
const uint8_t settleFrames = 150;         // Centered readings in a row that cancel a sharp-corner cue.
const unsigned long barSplitMs = 60;    // A wide line this soon after a split starts is a bar met at an angle.
const unsigned long splitVetoMs = 400; // A wide line this soon after a sharp corner is the corner, not a bar.
const unsigned long splitGapMs = 150;   // A split after this long without one is a new corner.
const uint8_t branchAloneFrames = 15;     // Readings of the branch alone that end the arc.
const uint8_t boxNarrowFrames = 30;       // Narrow-line readings after the box edge that mean "inside the box".

// Box junction. +1 takes the right branch, -1 the left.
const int junctionSide = 1;
const uint8_t boxCount = 1;              // Boxes on the track. A wide line after the last one is the finish. 0: the first one is.
const unsigned long wideWindowMs = 60;   // All five sensors white within this time = wide line.
const float branchSpeed = 25;            // Outer wheel speed while turning into the exit branch.
const unsigned long branchLimitMs = 2000;
const uint8_t branchSamples = 2;         // Readings in a row that confirm the exit branch.

// ---- Obstacle: change these before each session ----
const int avoidSide = 1;                 // +1 goes around on the right, -1 on the left. Only used until the first corner if autoSide is on.
const bool autoSide = true;              // Go around on the side the line came from at the last corner: the mat goes on there.
const float obstacleWidthCm = 15;        // Size across the line.
const float obstacleLengthCm = 25;       // Size along the line.

// ---- Obstacle: tune these on the car ----
// The numbers marked (slide) depend on how far the car slides after braking.
// They fit 1 to 4 cm (videos: about 2 cm on 2026-12-17, 4 cm on 2026-12-24). Serial shows the measured slide at the next start.
const float turnScale = 1.0;             // Turns too far: lower it. Not far enough: raise it.
const float outAngle = 74;               // Degrees the car turns away from the line. (slide)
const float inAngle = 81;                // Degrees it turns back toward the line behind the obstacle.
const float sideGapCm = 11;              // Free space between the wheel and the side of the obstacle.
const float pastGapCm = 12;              // How far the axle goes past the obstacle before turning in.
const float straightTrim = 0;            // Motor balance to start from. The car learns the rest. Changing it starts over.
const float dodgeSpeed = 40;             // Wheel speed beside the obstacle. Keep it when straightSpeed goes up.

const uint16_t obstacleCm = 12;          // Closer than this while following: obstacle. (slide)
const uint8_t obstacleReadings = 2;      // Pings in a row that confirm an obstacle.
const uint8_t expectedReadings = 3;      // One is enough after this many that came closer steadily.
const uint16_t approachCm = 35;          // Closer than this: get ready for the obstacle.
const float approachError = 0.25;        // Follow the line this far off center then, so the car always stops at the same offset.
const float approachGain = 0.5;          // Part of the normal steering used then.
const float approachLost = 0.4;          // Farther than this from there: not a straight line, follow normally.
const unsigned long pingMs = 60;         // Time between pings (the HC-SR04 needs 60 ms).
const unsigned long avoidStopMs = 400;   // Hold still before going around.
const unsigned long avoidPauseMs = 350;  // Brake between steps so each one starts from rest. (slide)
const float avoidTurnSpeed = 18;         // Spin speed.
const float turnLimitMs = 750;           // The first turn ends after this at the latest if it cannot be measured.
const float turnLimitShare = 1.6;        // And after this many times the time it should take.
const float turnRate = 200;              // Expected degrees per second while spinning.
const float expectedWeight = 0.7;        // Trust in turnRate against one measured turn.
const float turnCoastMs = 90;            // The spin goes on this long after braking. (slide)
const float speedPerTurnRate = 0.2;      // cm/s at dodgeSpeed per degree/s of spin at avoidTurnSpeed. Only used when the
                                         // front sensor could not measure the speed.
const float speedMinCm = 5;              // Measure the speed over at least this distance.
const float ratioSd = 0.35;              // speedPerTurnRate fits an unknown car this well (part of it).
const float ratioDrift = 0.04;           // And changes this much from one obstacle to the next.
const float fitSd = 0.02;                // A long speed measurement is this good.
const float fitNoiseCm = 1.05;           // Errors of the front sensor in a short one.
const unsigned long speedUpMs = 400;     // Not while the car is still speeding up.
const unsigned long slowDownMs = 200;    // Nor right after slowing down to dodgeSpeed.
const float speedFactor = 1.01;          // The car is this much faster beside the obstacle: it does not steer there.
const float lineHalfCm = 0.9;            // Half the width of the line.
const float sensorSpotCm = 0.41;         // Radius of the spot a line sensor sees.
const float sweepShare = 0.3;            // Weight of the sweep in the turn speed, the rest comes from the start of the turn.
const float ignoreLineCm = 8;            // Driving in: ignore lines for this distance.
const unsigned long driveLagMs = 0;      // Extra drive time for speeding up. None: the slide at the end makes up for it. (slide)
const float halfCarCm = 7.3;             // Center of the car to the outside of a wheel.
const float noseCm = 15;                 // Axle to the front sensor.
const float crossCm = 1.5;               // From the center sensor meeting the line to braking. It slides on until the wheels are over it. (slide)
const float outerCm = 3.5;               // Center sensor to outer sensor.
const float degreesPerCm = 0.15;         // The car curves this much per cm when the motor balance is off by 1.
const float sideLean = 0.4;              // Beside an obstacle: lean this much toward it. The same on both sides.
const float crossLean = 0.6;             // The angle at which the car meets the line again shows this much lean.
const float learnOver = 4;               // The balance is the average of about this many passes.
const float startWeight = 0.06;          // Trust in straightTrim against one pass.
const float passTrimSd = 0.42;           // One pass measures the balance this well (standard deviation).
const float driftTrimSd = 0.35;          // The balance itself wanders by about this much.
const float readingSdCm = 0.28;          // Approach: a line reading exactly between two sensors is this good, all errors included.
const float readingSlope = 3.4;          // And this much worse per cm away from there.
const float standFramesWorth = 10;       // The reading while standing still counts like this many.
const float endAngleSd = 0.6;            // At the end the car follows the line this straight, degrees,
const float endAngleMore = 3;            // plus this much, less by e per endAngleTau seconds after 0.3 s.
const float endAngleTau = 0.15;
const float startOffsetSdCm = 0.8;       // Approach: offset and direction at its start are known this well.
const float startAngleSd = 2.5;
const float zeroPwm = 30;                // A turning wheel would stop at this PWM.
const uint8_t straightFrames = 40;       // The line must have been centered for this many before.
const float missedTrim = 2;              // Balance not known yet and no line found: change it by this much.
const float firstLimitCm = 90;           // Balance hardly known yet: look this far for the line.
const float maxTrim = 5;                 // The learned balance stays within this.
const float minOntoTurn = 0.45;          // Part of the last spin in which lines are ignored.
const unsigned long rejoinMs = 600;      // After rejoining, do not look for box edges for this long.
const float driveInLimitCm = 45;         // Stop if no line is found within this distance.
const float maxCrossOff = 45;            // Crossing the line more than this many degrees off plan: do not learn from it.
const float ontoLimit = 2.3;             // The last spin ends after this many times the time it should take.
const unsigned long cornerMs = 900;      // The line ends this soon after rejoining: a corner toward the passing side.
const float cornerAngle = 35;            // Turned this many degrees in a short time: that was a corner.
const float cornerTau = 0.8;             // How short, s.
const unsigned long lineGapMs = 100;     // No sensor on white for this long: that was another line.

const float motorLagMs = 85;             // The motors take this long to get up to speed.
const float motorTau = 0.12;             // And follow a small change with this time constant, s.
const float sensorForwardCm = 4.6;       // Axle to line sensors.

const uint16_t minLineStrength = 300; // Brightest sensor must reach this (0..1000).
const uint16_t minContrast = 250;     // Brightest minus darkest sensor.
const uint16_t minPairStrength = 240; // A line between two sensors: average of the two must reach this.
const uint16_t noiseFloor = 30;       // Ignore readings this close to the background.
const uint16_t whiteLevel = 500;      // Calibrated reading below this counts as white.

const unsigned long loopPeriodUs = 5000;
// ------------------------------------------------------------------------------

int passSide = avoidSide;      // The side to go around the next obstacle.
float turnedAngle = 0;         // Degrees turned lately, positive to the right.

enum Mode { Waiting, Following, Coasting, Searching, Branching, Stopped, Finished, Halting, Avoiding };
enum AvoidStep { TurnOut, DriveOut, TurnParallel, DrivePast, TurnIn, DriveIn, CrossLine, TurnOnto };
enum BoxState { BeforeBox, EnteringBox, InBox, AfterBox };

const uint8_t allSensors = (1 << sensorCount) - 1;
const uint8_t centerSensor = 1 << (sensorCount / 2);
const uint8_t middleSensors = 0b01110;
const uint8_t leftOuter = 1;
const uint8_t rightOuter = 1 << (sensorCount - 1);
const uint8_t branchOuter = junctionSide > 0 ? rightOuter : leftOuter;
const uint8_t otherOuter = junctionSide > 0 ? leftOuter : rightOuter;

void setupMotor(const Motor &motor)
{
  digitalWrite(motor.input1, LOW);
  digitalWrite(motor.input2, LOW);
  pinMode(motor.input1, OUTPUT);
  pinMode(motor.input2, OUTPUT);
}

void setMotorPwm(const Motor &motor, int pwm)
{
  pwm = constrain(pwm, -255, 255);
  const bool reverse = motor.reverse != (pwm < 0);
  const uint8_t activeInput = reverse ? motor.input2 : motor.input1;
  const uint8_t inactiveInput = reverse ? motor.input1 : motor.input2;
  analogWrite(inactiveInput, 0);
  analogWrite(activeInput, abs(pwm));
}

// Both L298N inputs high shorts the motor, so the wheel holds still.
void brake(const Motor &motor)
{
  analogWrite(motor.input1, 255);
  analogWrite(motor.input2, 255);
}

// Converts a speed above stall into a signed PWM. Below 1 the wheel stops.
void drive(const Motor &motor, float speed)
{
  if (fabs(speed) < 1)
  {
    setMotorPwm(motor, 0);
    return;
  }
  const int pwm = stallPwm + static_cast<int>(fabs(speed) + 0.5f);
  setMotorPwm(motor, speed > 0 ? pwm : -pwm);
}

void driveBoth(float left, float right)
{
  drive(leftMotor, left);
  drive(rightMotor, right);
}

// How fast the car turns with these wheel speeds, 1 = as fast as in a turn on the spot
// around an obstacle. Positive to the right.
float spinShare(float left, float right)
{
  const float idle = stallPwm - zeroPwm;
  const float l = fabs(left) < 1 ? 0 : left > 0 ? left + idle : left - idle;
  const float r = fabs(right) < 1 ? 0 : right > 0 ? right + idle : right - idle;
  return (l - r) / (2 * (avoidTurnSpeed + idle));
}

// Number of separate white patches under the sensor bar.
uint8_t countRuns(uint8_t mask)
{
  uint8_t runs = 0;
  bool inRun = false;
  for (uint8_t i = 0; i < sensorCount; i++)
  {
    const bool on = mask & (1 << i);
    if (on && !inRun)
    {
      runs++;
    }
    inRun = on;
  }
  return runs;
}

// Sensor index at the middle of the first (lowest index) white patch, or of the last.
float runCenter(uint8_t mask, bool last)
{
  int8_t start = -1;
  int8_t end = -1;
  for (uint8_t k = 0; k < sensorCount; k++)
  {
    const uint8_t i = last ? sensorCount - 1 - k : k;
    if (mask & (1 << i))
    {
      if (start < 0)
      {
        start = i;
      }
      end = i;
    }
    else if (start >= 0)
    {
      break;
    }
  }
  return (start + end) / 2.0f;
}

uint8_t countBits(uint8_t mask)
{
  uint8_t count = 0;
  for (; mask; mask >>= 1)
  {
    count += mask & 1;
  }
  return count;
}

// Reads the sensors. Returns true when a line is visible and writes the error:
// -1 means the line is under the leftmost sensor, +1 under the rightmost.
// whiteMask gets bit i set when sensor i is over white.
bool readLine(float &error, uint8_t &whiteMask)
{
  qtr.readCalibrated(sensorValues);

  // Calibrated white readings are low, so flip them: high means "on the line".
  uint16_t strength[sensorCount];
  uint16_t brightest = 0;
  uint16_t darkest = 1000;
  uint16_t pair = 0;   // Two neighbours together.
  whiteMask = 0;
  for (uint8_t i = 0; i < sensorCount; i++)
  {
    strength[i] = 1000 - min(sensorValues[i], static_cast<uint16_t>(1000));
    brightest = max(brightest, strength[i]);
    darkest = min(darkest, strength[i]);
    if (i > 0)
    {
      pair = max(pair, static_cast<uint16_t>(strength[i - 1] + strength[i]));
    }
    if (sensorValues[i] < whiteLevel)
    {
      whiteMask |= 1 << i;
    }
  }
  // A line across all five sensors has no contrast but is still a line.
  if (whiteMask == allSensors)
  {
    error = 0;
    return true;
  }
  const bool single = brightest >= minLineStrength && brightest - darkest >= minContrast;
  const bool shared = pair >= 2 * minPairStrength && pair - 2 * darkest >= minContrast;
  if (!single && !shared)
  {
    whiteMask = 0;
    return false;
  }

  // Subtract the background so the mat does not pull the average to the middle.
  uint32_t weighted = 0;
  uint32_t total = 0;
  for (uint8_t i = 0; i < sensorCount; i++)
  {
    const int w = static_cast<int>(strength[i]) - darkest - noiseFloor;
    if (w > 0)
    {
      weighted += static_cast<uint32_t>(w) * i;
      total += w;
    }
  }
  if (total == 0)
  {
    return false;
  }
  const float middle = (sensorCount - 1) / 2.0f;
  error = (static_cast<float>(weighted) / total - middle) / middle;
  return true;
}

volatile unsigned long echoRise = 0;
volatile unsigned long echoWidth = 0;
volatile bool echoReady = false;

// Times the echo pulse in the background.
void echoChange()
{
  if (digitalRead(echoPin) == HIGH)
  {
    echoRise = micros();
  }
  else
  {
    echoWidth = micros() - echoRise;
    echoReady = true;
  }
}

const float noEchoCm = 999;

// Sends a ping every pingMs. Returns true when a new distance is ready.
// No echo (nothing in range, or the sensor unplugged) reads as noEchoCm.
bool readDistance(unsigned long now, float &cm)
{
  static unsigned long lastPing = 0;
  static bool waiting = false;
  bool ready = false;
  if (echoReady)
  {
    noInterrupts();
    const unsigned long width = echoWidth;
    echoReady = false;
    interrupts();
    cm = min(width / 58.0f, noEchoCm);
    waiting = false;
    ready = true;
  }
  if (now - lastPing >= pingMs)
  {
    if (waiting)
    {
      cm = noEchoCm;
      ready = true;
    }
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    lastPing = now;
    waiting = true;
  }
  return ready;
}

// A straight line through the distance readings on the way to an obstacle. Its slope is the speed.
struct Fit
{
  uint8_t count = 0;
  float firstCm = 0;
  float lastCm = 0;
  unsigned long start = 0;
  float t = 0, d = 0, tt = 0, td = 0;   // Sums.

  void add(unsigned long now, float cm)
  {
    if (count == 0)
    {
      firstCm = cm;
      start = now;
    }
    lastCm = cm;
    const float ms = now - start;
    count++;
    t += ms;
    d += cm;
    tt += ms * ms;
    td += ms * cm;
  }

  // cm per ms.
  float speed() const
  {
    const float spread = count * tt - t * t;
    return spread > 0 ? (t * d - count * td) / spread : 0;
  }
};

// The motor balance measured while driving around obstacles. Kept when the power is off.
struct Balance
{
  uint8_t key;       // Tells a saved balance from an empty memory.
  float startTrim;   // The straightTrim it started from: changing that starts over.
  float trim;
  float weight;      // How well it is known: 1 per obstacle passed.
  float spinRate;    // Degrees per second while spinning.
  float speedRatio;  // cm/s at dodgeSpeed per degree/s of spin at avoidTurnSpeed.
  float ratioVar;    // How uncertain that is: relative error, squared.
  float slideCm;     // How far the car slid after braking for the last obstacle. Only shown.
};
const uint8_t balanceKey = 0x63;
Balance balance;

void loadBalance()
{
  EEPROM.get(0, balance);
  const bool known = balance.key == balanceKey && balance.startTrim == straightTrim && fabs(balance.trim) <= maxTrim;
  if (!known)
  {
    balance.key = balanceKey;
    balance.startTrim = straightTrim;
    balance.trim = straightTrim;
    balance.weight = startWeight;
    balance.spinRate = turnRate;
    balance.speedRatio = speedPerTurnRate;
    balance.ratioVar = ratioSd * ratioSd;
    balance.slideCm = 0;
  }
}

// Averages a new measurement into the motor balance.
void learnBalance(float measured, float weight)
{
  const float trim = balance.trim + (measured - balance.trim) * weight / (balance.weight + weight);
  balance.trim = constrain(trim, -maxTrim, maxTrim);
  balance.weight = min(balance.weight + weight, learnOver);
}

// Degrees the car has turned away from the line when the edge of the line, cm
// from the car's center line, passes the outer sensor on that side.
float sweepAngle(float cm)
{
  const float reach = sqrt(outerCm * outerCm + sensorForwardCm * sensorForwardCm);
  return 57.3f * (atan(outerCm / sensorForwardCm) + asin(constrain(cm / reach, -0.95f, 0.95f)));
}

// Offset of the sensor bar from the line in cm, from the position reading.
// Only sharp between two sensors: near a sensor the reading does not change.
bool sharpOffset(float error, float &cm)
{
  const float dead = 1.75f - lineHalfCm - sensorSpotCm;
  const float size = fabs(error);
  if (size < 0.05f || size > 0.45f)
  {
    return false;
  }
  cm = dead + 2 * size * (1.75f - 2 * dead);
  cm = error > 0 ? cm : -cm;
  return true;
}

// On the way to an obstacle: works out the car's offset, direction and motor
// balance from the line readings and the steering, by least squares. Offsets
// are positive to the left of the line, angles positive to the left, radians.
struct Approach
{
  float t = 0;          // Seconds since the start.
  float steer = 0;      // Steering added up over time, as the wheels followed it.
  float steer2 = 0;     // That added up again.
  float n = 0, a = 0, c = 0, aa = 0, ac = 0, cc = 0, z = 0, za = 0, zc = 0;   // Sums.

  // Turn speed per PWM of steering, radians per second.
  static float turnPerPwm()
  {
    return balance.spinRate / 57.3f / (stallPwm + avoidTurnSpeed - zeroPwm);
  }

  static float speed()
  {
    return balance.spinRate * balance.speedRatio;
  }

  void add(float barCm, float weight)
  {
    const float k = turnPerPwm();
    const float v = speed();
    const float ahead = v * t;
    const float bend = k * (v * t * t / 2 + sensorForwardCm * t);
    const float cm = barCm + k * (v * steer2 + sensorForwardCm * steer);
    n += weight;
    a += weight * ahead;
    c += weight * bend;
    aa += weight * ahead * ahead;
    ac += weight * ahead * bend;
    cc += weight * bend * bend;
    z += weight * cm;
    za += weight * cm * ahead;
    zc += weight * cm * bend;
  }

  // Trust in a reading. It is best exactly between two sensors.
  static float trust(float cm)
  {
    const float away = readingSlope * (fabs(cm) - 0.875f);
    return 1 / (readingSdCm * readingSdCm + away * away);
  }

  void step(float dt, float steering, float error)
  {
    t += dt;
    steer += steering * dt;
    steer2 += steer * dt;
    float cm;
    if (sharpOffset(error, cm))
    {
      add(cm, trust(cm));
    }
  }

  // Offset of the axle (cm), direction (radians) and balance now. seenTrim and
  // seenWeight are the balance this approach alone shows and its trust.
  void solve(float &axleCm, float &angle, float &seenTrim, float &seenWeight) const
  {
    const float k = turnPerPwm();
    const float v = speed();
    // The longer the car has followed the line, the straighter it drives at the end.
    const float endSd = (endAngleSd + endAngleMore * exp((0.3f - t) / endAngleTau)) / 57.3f;
    const float endTrust = 1 / (endSd * endSd);
    const float priorTrim = 1 / (passTrimSd * passTrimSd / balance.weight + driftTrimSd * driftTrimSd);
    const float n11 = n + 1 / (startOffsetSdCm * startOffsetSdCm);
    const float n22 = aa + 57.3f * 57.3f / (startAngleSd * startAngleSd) + endTrust;
    const float n33 = cc + priorTrim + endTrust * k * t * k * t;
    const float r3 = zc + priorTrim * balance.trim + endTrust * k * t * k * steer;
    const float m22 = n22 - a * a / n11;
    const float m23 = ac - a * c / n11 + endTrust * k * t;
    const float q2 = za - a * z / n11 + endTrust * k * steer;
    const float m33 = n33 - c * c / n11 - m23 * m23 / m22;
    const float q3 = r3 - c * z / n11 - m23 * q2 / m22;
    const float trim = q3 / m33;
    const float startAngle = (q2 - m23 * trim) / m22;
    const float startCm = (z - a * startAngle - c * trim) / n11;
    angle = startAngle + k * (trim * t - steer);
    const float bar = startCm + startAngle * v * t + trim * k * (v * t * t / 2 + sensorForwardCm * t)
                      - k * (v * steer2 + sensorForwardCm * steer);
    axleCm = bar - sensorForwardCm * angle;
    const float dataTrust = m33 - priorTrim;
    seenWeight = 0;
    seenTrim = trim;
    if (dataTrust > 0.01f)
    {
      seenTrim = (trim * m33 - balance.trim * priorTrim) / dataTrust;
      seenWeight = passTrimSd * passTrimSd / (1 / dataTrust + driftTrimSd * driftTrimSd);
    }
  }
};

void setup()
{
  setupMotor(leftMotor);
  setupMotor(rightMotor);
  pinMode(trigPin, OUTPUT);
  digitalWrite(trigPin, LOW);
  // Pull-up: an unplugged sensor reads as "no echo", not as noise.
  pinMode(echoPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(echoPin), echoChange, CHANGE);
  Serial.begin(9600);
  loadBalance();
  if (balance.weight > startWeight)
  {
    Serial.print(F("Learned: balance "));
    Serial.print(balance.trim, 2);
    Serial.print(F(" ("));
    Serial.print(balance.weight, 1);
    Serial.print(F("), turn "));
    Serial.print(balance.spinRate, 0);
    Serial.print(F(" deg/s, slide "));
    Serial.print(balance.slideCm, 1);
    Serial.println(F(" cm"));
  }
  else
  {
    Serial.println(F("Nothing learned yet: do two practice passes."));
  }

  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, sensorCount);

  Serial.println(F("Calibration starts in 2 s."));
  delay(2000);
  Serial.println(F("Sweep all sensors across white and dark for 8 s."));
  const unsigned long start = millis();
  while (millis() - start < 8000)
  {
    qtr.calibrate();
    delay(10);
  }
  Serial.println(F("Done. Center the line under the car. Starts when centered."));
  Serial.println(F("A0 A1 A2 A3 A4 | error | mode box boxesDone | cm | balance"));
}

void loop()
{
  // Fixed loop period keeps the derivative meaningful.
  static unsigned long lastTick = micros();
  unsigned long nowUs = micros();
  while (nowUs - lastTick < loopPeriodUs)
  {
    nowUs = micros();
  }
  const float dt = (nowUs - lastTick) / 1e6f;
  lastTick = nowUs;
  const unsigned long now = millis();

  static Mode mode = Waiting;
  static unsigned long modeStart = 0;
  static float lastError = 0;
  static float derivative = 0;
  static int lastSide = 0;
  static bool sideLocked = false;
  static uint8_t centeredCount = 0;
  static BoxState box = boxCount > 0 ? BeforeBox : AfterBox;
  static uint8_t boxesDone = 0;
  static unsigned long whiteTime[sensorCount] = {0};
  static uint8_t branchCount = 0;
  static uint8_t narrowFrames = 0;
  static bool centerCleared = false;
  static int splitSide = 0;
  static unsigned long splitTime = 0;
  static unsigned long splitStart = 0;
  static float trackedPatch = (sensorCount - 1) / 2.0f;
  static uint8_t splitFrames = 0;
  static uint8_t jumpFrames = 0;
  static uint8_t settledFrames = 0;
  static float distanceCm = noEchoCm;
  static uint8_t nearCount = 0;
  static uint8_t comingCount = 0;
  static uint8_t goneCount = 0;         // Pings in a row without anything ahead.
  static bool approaching = false;      // Following the line off center: obstacle ahead.
  static float standSum = 0;            // Position readings while standing in front of the obstacle.
  static uint8_t standFrames = 0;
  static float stopOffset = 0;          // How far off center the car stopped, away from the passing side, cm.
  static float stopAngle = 0;           // And how far it points away from there, degrees.
  static Approach approach;
  static float steerFelt = 0;           // The steering as the wheels follow it.
  static uint8_t avoidStep = TurnOut;
  static unsigned long stepMs = 0;
  static uint8_t turnsMeasured = 0;
  static float halfSweepMs = 0;
  static bool sweepDone = false;
  static float outTurnMs = 0;         // Time the first turn took.
  static float gapCm = 7;               // Free space in front of the car while it stands there.
  static float brakeCm = 0;             // The same when it started to brake.
  static unsigned long pastStart = 0;   // When the car started to drive past.
  static float blindCm = 0;             // Driven around the obstacle so far.
  static unsigned long outerTime = 0;   // When an outer sensor met the line behind it.
  static bool nearFirst = false;        // That was the sensor on the side of the obstacle.
  static unsigned long lineSeen = 0;    // Last time any sensor was on white while driving in.
  static float carry = 0;
  static Fit fit;                       // Distance readings on the way to the obstacle.
  static uint8_t fitRejects = 0;        // Readings in a row that do not fit.
  static unsigned long runStart = 0;    // When the car started driving forward.
  static unsigned long approachStart = 0;
  static float cmPerMs = 0;             // Forward speed around this obstacle.
  static unsigned long rejoinTime = 0;

  float error = 0;
  uint8_t white = 0;
  const bool visible = readLine(error, white);

  // Obstacle distance: count pings in a row that are near.
  if (readDistance(now, distanceCm))
  {
    const bool driving = mode == Following || mode == Coasting;
    const bool coming = distanceCm > 0 && distanceCm < approachCm;
    // In line with the readings before it: no need to confirm it. A lost echo does not start over.
    const bool expected = driving && approaching && fit.count >= expectedReadings
                          && distanceCm < fit.lastCm + 1 && distanceCm > fit.lastCm - 6;
    if (distanceCm > 0 && distanceCm < obstacleCm)
    {
      nearCount = min(nearCount + (expected ? obstacleReadings : 1), 250);
    }
    else if (coming || goneCount >= 1)
    {
      nearCount = 0;
    }
    comingCount = coming ? min(comingCount + 1, 250) : 0;
    goneCount = coming ? 0 : min(goneCount + 1, 250);
    if (coming && nearCount > 0 && (mode == Following || mode == Halting))
    {
      gapCm = distanceCm;
    }
    if (driving && !approaching)
    {
      fit = Fit();
      fitRejects = 0;
    }
    else if (driving && coming && now - runStart >= speedUpMs
             && now - approachStart >= (straightSpeed > dodgeSpeed ? slowDownMs : 0))
    {
      const bool fits = fit.count == 0 || (distanceCm < fit.lastCm + 1 && distanceCm > fit.lastCm - 6);
      fitRejects = fits ? 0 : fitRejects + 1;
      if (fitRejects >= 2)
      {
        fit = Fit();   // The first reading was a stray echo.
        fitRejects = 0;
      }
      if (fits || fit.count == 0)
      {
        fit.add(now, distanceCm);
      }
    }
  }

  // A wide line: every sensor saw white within a short window, and at least
  // three see it now. This is the box edge before the box, the finish bar after.
  bool wide = true;
  for (uint8_t i = 0; i < sensorCount; i++)
  {
    if (white & (1 << i))
    {
      whiteTime[i] = now;
    }
    if (whiteTime[i] == 0 || now - whiteTime[i] > wideWindowMs)
    {
      wide = false;
    }
  }
  // Two separate patches: a sharp corner where the next leg already shows
  // beside the current one. The patch farther from where the line was is the
  // way the line goes next.
  const uint8_t runs = countRuns(white);
  // The patch being followed. A sudden jump (one frame where only the next
  // leg shows) is ignored unless it lasts.
  if (runs == 1 && countBits(white) <= 2)
  {
    const float patch = runCenter(white, false);
    jumpFrames = fabs(patch - trackedPatch) > 1.5f ? jumpFrames + 1 : 0;
    if (jumpFrames == 0 || jumpFrames >= 4 || mode != Following)
    {
      trackedPatch = patch;
      jumpFrames = 0;
    }
  }
  // Keep the first decision of a split until the line is lost or the car has
  // settled on a single centered line again: frames near the corner tip are
  // ambiguous. A split after a pause is a new corner and decides again. Two
  // frames in a row, so one noisy frame does not count.
  const bool settled = runs == 1 && countBits(white) <= 2 && fabs(error) < sideError;
  settledFrames = settled ? min(settledFrames + 1, 250) : 0;
  if (settledFrames >= settleFrames)
  {
    splitSide = 0;
  }
  splitFrames = runs == 2 ? splitFrames + 1 : 0;
  if (mode == Following && splitFrames >= 2)
  {
    if (splitSide == 0 || now - splitTime > splitGapMs)
    {
      const float leftPatch = runCenter(white, false);
      const float rightPatch = runCenter(white, true);
      splitSide = fabs(leftPatch - trackedPatch) > fabs(rightPatch - trackedPatch) ? -1 : 1;
      splitStart = now;
    }
    splitTime = now;
  }
  // A sharp corner seen from the side can look wide for a moment, some time
  // after its split appears. A crossing bar met at an angle looks wide almost
  // as soon as its split appears.
  const bool cornerSplit = splitTime != 0 && now - splitTime <= splitVetoMs && now - splitStart > barSplitMs;
  // Crossing the line square after an obstacle is not a box edge or finish bar.
  const bool rejoining = rejoinTime != 0 && now - rejoinTime < rejoinMs;
  wide = wide && countBits(white) >= 3 && !cornerSplit && !rejoining;
  // Where the line was in the last frame it was seen. Lost while centered
  // means a gap or the end of the line, not a turn. Only while following, so
  // a faint glimpse during a spin cannot cancel the spin.
  if (mode == Following && visible && !sideLocked)
  {
    lastSide = error > sideError ? 1 : error < -sideError ? -1 : 0;
  }

  if (mode == Halting && visible && now - modeStart >= 100 && standFrames < 250)
  {
    standSum += error;
    standFrames++;
  }

  // Driving in: the first outer sensor to meet the line behind the obstacle.
  const bool lineAllowed = mode == Avoiding && avoidStep == DriveIn
                           && now - modeStart >= driveLagMs + ignoreLineCm / cmPerMs;
  if (lineAllowed && outerTime != 0 && now - lineSeen > lineGapMs)
  {
    outerTime = 0;   // It touched another line before.
  }
  if (lineAllowed && outerTime == 0 && (white & (leftOuter | rightOuter)))
  {
    outerTime = now;
    nearFirst = white & (passSide > 0 ? leftOuter : rightOuter);
  }
  if (white)
  {
    lineSeen = now;
  }

  // ---- Mode changes ----
  if (mode == Waiting || mode == Stopped || mode == Finished)
  {
    // Start when the line sits centered under the sensors. After a run, wait
    // a full second so the car does not leave while being put down. A restart
    // keeps the calibration and forgets the last run (box, corners, sides).
    centeredCount = visible && countBits(white) <= 2 && fabs(error) < 0.25f ? min(centeredCount + 1, 250) : 0;
    if (centeredCount >= (mode == Waiting ? 20 : restartFrames))
    {
      mode = Following;
      modeStart = now;
      runStart = now;
      lastError = error;
      derivative = 0;
      centeredCount = 0;
      box = boxCount > 0 ? BeforeBox : AfterBox;
      boxesDone = 0;
      turnsMeasured = 0;
      lastSide = 0;
      sideLocked = false;
      rejoinTime = 0;
      splitSide = 0;
      splitTime = 0;
      splitStart = 0;
      splitFrames = 0;
      approaching = false;
      passSide = avoidSide;
      turnedAngle = 0;
      branchCount = 0;
      trackedPatch = (sensorCount - 1) / 2.0f;
      for (uint8_t i = 0; i < sensorCount; i++)
      {
        whiteTime[i] = 0;
      }
    }
  }
  else if (mode == Branching)
  {
    // Arc around the inner wheel. The center sensor first leaves the old line,
    // then lands on the branch. A lone narrow patch on the junction side is the
    // branch too, once it has stayed alone for a moment (the old line can only
    // be on the other side by then).
    if (!(white & centerSensor))
    {
      centerCleared = true;
    }
    const bool branchOnly = runs == 1 && countBits(white) <= 2 && error * junctionSide > sideError;
    branchCount = branchOnly ? branchCount + 1 : 0;
    const bool landed = centerCleared && (white & centerSensor) && runs == 1 && countBits(white) <= 3 && !(white & otherOuter);
    if (landed || branchCount >= branchAloneFrames)
    {
      mode = Following;
      modeStart = now;
      runStart = now;
      lastError = error;
      derivative = 0;
      lastSide = junctionSide;
    }
    else if (now - modeStart >= branchLimitMs)
    {
      mode = Stopped;
    }
  }
  else if (mode == Following && nearCount >= obstacleReadings)
  {
    // Obstacle ahead: stop first.
    mode = Halting;
    modeStart = now;
    brakeCm = distanceCm;
    splitSide = 0;
    standSum = 0;
    standFrames = 0;
  }
  else if (mode == Halting && now - modeStart >= avoidStopMs && goneCount >= 3)
  {
    // Nothing there after all: a false echo, or it was taken away.
    mode = Following;
    modeStart = now;
    runStart = now;
    lastError = error;
    derivative = 0;
    approaching = false;
  }
  else if (mode == Halting && now - modeStart >= avoidStopMs)
  {
    // The reading while standing still belongs to the end of the approach.
    const float stand = standFrames > 0 ? standSum / standFrames : 0;
    float cm;
    if (sharpOffset(stand, cm))
    {
      approach.add(cm, standFramesWorth * Approach::trust(cm));
    }
    else
    {
      approach.add(stand * outerCm, 1 / (0.3f * 0.3f));
    }
    float axleCm, angle, seenTrim, seenWeight;
    approach.solve(axleCm, angle, seenTrim, seenWeight);
    stopOffset = constrain(passSide * axleCm, -2.0f, 2.0f);
    stopAngle = constrain(passSide * 57.3f * angle, -10.0f, 10.0f);
    if (seenWeight > 0)
    {
      learnBalance(seenTrim, seenWeight);
    }
    balance.slideCm = brakeCm - gapCm;
    approaching = false;
    approach = Approach();
    mode = Avoiding;
    modeStart = now;
    avoidStep = TurnOut;
    // Until the sweep has been measured.
    stepMs = min(turnLimitMs, turnLimitShare * (motorLagMs + 1000 * (outAngle * turnScale + stopAngle) / balance.spinRate));
    outTurnMs = stepMs;
    halfSweepMs = 0;
    sweepDone = false;
    blindCm = 0;
    outerTime = 0;
  }
  else if (lineAllowed && (white & centerSensor))
  {
    // The line behind the obstacle. How long before the center an outer sensor
    // met it gives the angle at which the car crosses it. Not the planned angle:
    // the car curved on the way, so correct the motor balance.
    blindCm += (now - modeStart) * cmPerMs;
    const float slant = outerTime == 0 ? 0 : 57.3f * atan((now - outerTime) * cmPerMs / outerCm);
    const float off = 90 - inAngle - (nearFirst ? slant : -slant);
    if (fabs(off) <= maxCrossOff)
    {
      learnBalance(balance.trim + passSide * (off / (degreesPerCm * blindCm) + crossLean - sideLean), 1);
    }
    // Keep going until the wheels are over it.
    avoidStep = CrossLine;
    modeStart = now;
    stepMs = crossCm / cmPerMs;
  }
  else if (mode == Avoiding && avoidStep == TurnOnto && now - modeStart >= stepMs * minOntoTurn / ontoLimit
           && (white & centerSensor) && countBits(white) <= 3)
  {
    // Facing forward along the line again.
    mode = Following;
    modeStart = now;
    runStart = now;
    rejoinTime = now;
    lastError = error;
    derivative = 0;
    lastSide = 0;
    sideLocked = false;
    splitSide = 0;
    splitTime = 0;
    splitFrames = 0;
    settledFrames = 0;
  }
  else if (mode == Avoiding && avoidStep == TurnOnto && now - modeStart >= stepMs)
  {
    // Spun past the line without seeing it: look for it the other way.
    mode = Searching;
    modeStart = now;
    rejoinTime = now;
    lastSide = -passSide;
    sideLocked = false;
  }
  else if (mode == Avoiding && avoidStep == DriveIn && now - modeStart >= stepMs)
  {
    mode = Stopped;
    if (balance.weight < 1.5f)
    {
      // Hardly measured, and so far off that the car missed the line. It was over
      // the line before turning in: it curves toward the obstacle, otherwise away.
      const bool toward = now - whiteTime[sensorCount / 2] < now - pastStart;
      balance.weight = startWeight;
      balance.trim = constrain(balance.trim + (toward ? passSide : -passSide) * missedTrim, -maxTrim, maxTrim);
      EEPROM.put(0, balance);
    }
  }
  else if (mode == Avoiding && now - modeStart >= stepMs + avoidPauseMs)
  {
    if (avoidStep == CrossLine)
    {
      EEPROM.put(0, balance);
    }
    if (avoidStep == TurnOut)
    {
      // Speed: from the turn, or better from the way to the obstacle.
      cmPerMs = balance.spinRate * balance.speedRatio / 1000;
      balance.ratioVar += ratioDrift * ratioDrift;
      const float cm = fit.firstCm - fit.lastCm;
      const float measured = cm >= speedMinCm && fit.count >= 3 ? speedFactor * fit.speed() : 0;
      if (measured > 0.4f * cmPerMs && measured < 2 * cmPerMs)
      {
        // Average the two by how good they are, and remember the result.
        const float fitVar = fitSd * fitSd + fitNoiseCm * fitNoiseCm / (cm * cm * fit.count);
        const float share = balance.ratioVar / (balance.ratioVar + fitVar);
        cmPerMs += (measured - cmPerMs) * share;
        balance.speedRatio = 1000 * cmPerMs / balance.spinRate;
        balance.ratioVar *= 1 - share;
      }
      fit = Fit();
    }
    avoidStep++;
    modeStart = now;
    if (avoidStep == TurnOnto)
    {
      stepMs = ontoLimit * (outTurnMs + 1000 * (90 - outAngle) * turnScale / balance.spinRate);
    }
    else if (avoidStep == TurnParallel || avoidStep == TurnIn)
    {
      const float angle = avoidStep == TurnIn ? inAngle : outAngle;
      stepMs = outTurnMs + 1000 * turnScale * (angle - outAngle) / balance.spinRate;
    }
    else
    {
      const float sideCm = obstacleWidthCm / 2 + halfCarCm + sideGapCm + stopOffset;
      const float cm = avoidStep == DriveOut    ? sideCm / sin(outAngle / 57.3f)
                       : avoidStep == DrivePast ? noseCm + gapCm + obstacleLengthCm + pastGapCm - sideCm / tan(outAngle / 57.3f)
                       : balance.weight >= 1    ? driveInLimitCm
                                                : firstLimitCm;
      stepMs = cm / cmPerMs + driveLagMs;
      if (avoidStep != DriveIn)
      {
        blindCm += cm;
        pastStart = now;
      }
    }
  }
  else if (mode == Following && wide && box == BeforeBox)
  {
    // Box edge: the line splits both ways. Cross it, then spin toward junctionSide.
    box = EnteringBox;
    lastSide = junctionSide;
    sideLocked = true;
    splitSide = 0;
  }
  else if (mode == Following && wide && box == AfterBox)
  {
    mode = Finished;
  }
  else if (mode == Searching && visible && (white & middleSensors) && countBits(white) <= 3)
  {
    // Back on the line: start the derivative fresh so it does not kick.
    mode = Following;
    modeStart = now;
    runStart = now;
    lastError = error;
    derivative = 0;
    if (box == EnteringBox)
    {
      box = InBox;
      sideLocked = false;
    }
  }
  else if (mode == Coasting && visible)
  {
    mode = Following;
    modeStart = now;
    lastError = error;
    derivative = 0;
  }
  else if (mode == Following && !visible)
  {
    if (!sideLocked && splitSide != 0)
    {
      lastSide = splitSide;
    }
    splitSide = 0;
    if (lastSide == 0 && rejoinTime != 0 && now - rejoinTime < cornerMs)
    {
      // Lost right behind an obstacle: a corner. The line came from the passing side, so it turns there.
      lastSide = passSide;
    }
    mode = lastSide != 0 ? Searching : Coasting;
    modeStart = now;
  }
  else if (mode == Coasting && now - modeStart >= coastMs)
  {
    mode = Stopped;
  }
  else if (mode == Searching && now - modeStart >= searchLimitMs)
  {
    mode = Stopped;
  }

  // Exit branch: inside the box, a patch appears at the outer sensor on the
  // junction side, either joined to the line under the center or as a second
  // patch beside it (when the car crosses the junction at an angle).
  if (mode == Following && box == InBox && !rejoining)
  {
    const bool joined = runs == 1 && (white & centerSensor) && !(white & otherOuter);
    const bool branch = (white & branchOuter) && (joined || runs == 2);
    branchCount = branch ? branchCount + 1 : 0;
    if (branchCount >= branchSamples)
    {
      mode = Branching;
      modeStart = now;
      splitSide = 0;
      centerCleared = false;
      boxesDone++;
      box = boxesDone < boxCount ? BeforeBox : AfterBox;
      branchCount = 0;
    }
  }

  // Past the box edge without a search (the car slid straight onto a box
  // side): once it follows a single narrow line for a moment, it is inside.
  if (mode == Following && box == EnteringBox)
  {
    narrowFrames = runs == 1 && countBits(white) <= 2 && error * junctionSide > -sideError ? narrowFrames + 1 : 0;
    if (narrowFrames >= boxNarrowFrames)
    {
      box = InBox;
      sideLocked = false;
      branchCount = 0;
    }
  }
  else
  {
    narrowFrames = 0;
  }

  // First turn around an obstacle: the line sweeps across the sensors. The time
  // it takes gives the real turn speed, whatever the battery level, so the turn
  // ends square to the line.
  if (mode == Avoiding && avoidStep == TurnOut && !sweepDone)
  {
    const float ms = now - modeStart;
    const bool outer = white & (passSide > 0 ? leftOuter : rightOuter);
    if (halfSweepMs == 0 && outer)
    {
      halfSweepMs = ms;
    }
    else if (halfSweepMs > 0 && !outer && ms > halfSweepMs + 20)
    {
      sweepDone = true;
      // Two estimates with different weak points, averaged, then averaged
      // again with the turns around earlier obstacles.
      const float left = sweepAngle(stopOffset + lineHalfCm);   // Direction now.
      const float fromSweep = 1000 * (left - sweepAngle(stopOffset - lineHalfCm)) / (ms - halfSweepMs);
      const float fromStart = 1000 * (left + stopAngle) / max(ms - motorLagMs, 50.0f);
      const float measured = constrain(sweepShare * fromSweep + (1 - sweepShare) * fromStart, 0.6f * turnRate, 1.6f * turnRate);
      turnsMeasured = min(turnsMeasured + 1, 4);
      balance.spinRate += (measured - balance.spinRate) / (turnsMeasured + expectedWeight);
      stepMs = ms + 1000 * (outAngle * turnScale - left) / balance.spinRate - turnCoastMs;
      // The turns back start and end straight.
      outTurnMs = stepMs - 1000 * stopAngle / balance.spinRate;
    }
  }

  // Meeting the box edge at an angle can leave the line on the wrong side.
  // Drive straight across it instead of following that side of the box.
  const bool wrongSide = box == EnteringBox && error * junctionSide < -sideError;

  // The side the line came from at the last corner. Not changed on the way to an
  // obstacle or around it.
  turnedAngle -= turnedAngle * dt / cornerTau;
  if (autoSide && !approaching && (mode == Following || mode == Searching) && fabs(turnedAngle) > cornerAngle)
  {
    passSide = turnedAngle > 0 ? 1 : -1;
  }

  // ---- Motor output ----
  switch (mode)
  {
    case Following:
    {
      const float rawDerivative = (error - lastError) / dt;
      lastError = error;
      derivative += (rawDerivative - derivative) * (dt / (derivativeTau + dt));

      // Obstacle ahead on a straight line: get ready for it.
      const float offTarget = passSide * approachError;
      if (goneCount >= 3 || splitSide != 0 || (approaching && fabs(error - offTarget) > approachLost))
      {
        approaching = false;
      }
      else if (!approaching && comingCount >= obstacleReadings && settledFrames >= straightFrames)
      {
        approaching = true;
        approachStart = now;
      }
      const float target = approaching ? offTarget : 0;
      // Between two sensors the reading changes about twice as fast: steer half as hard.
      const float steer = wrongSide ? 0 : (approaching ? approachGain : 1) * (kp * (error - target) + kd * derivative);
      const float slowdown = min(fabs(error) / slowdownError, 1.0f);
      float base = straightSpeed - (straightSpeed - curveSpeed) * slowdown;
      if (splitSide != 0)
      {
        base = curveSpeed;  // A sharp corner is coming: arrive slowly.
      }
      if (approaching)
      {
        base = dodgeSpeed;  // The speed around the obstacle, to measure it.
      }

      float left = base + steer + balance.trim;
      float right = base - steer - balance.trim;
      // If one wheel exceeds its limit, shift both so the turn is preserved.
      const float high = max(left, right);
      if (high > maxForward)
      {
        left -= high - maxForward;
        right -= high - maxForward;
      }
      left = constrain(left, -maxReverse, maxForward);
      right = constrain(right, -maxReverse, maxForward);
      driveBoth(left, right);

      // The steering as sent (whole PWM steps), and as the wheels follow it.
      const float sent = (round(left) - round(right)) / 2.0f;
      steerFelt += (sent - steerFelt) * dt / (motorTau + dt);
      turnedAngle += spinShare(left - balance.trim, right + balance.trim) * balance.spinRate * dt;
      if (approaching)
      {
        approach.step(dt, steerFelt, error);
      }
      else
      {
        approach = Approach();
      }
      break;
    }
    case Coasting:
      driveBoth(curveSpeed, curveSpeed);
      break;
    case Searching:
    {
      const float waited = now - modeStart;
      const float push = constrain((waited - searchPushMs) * searchPushRate / 1000, 0.0f, searchPushMax);
      const float spin = lastSide * (searchSpeed + push);
      driveBoth(spin, -spin);
      turnedAngle += spinShare(spin, -spin) * balance.spinRate * dt;
      break;
    }
    case Branching:
      if (junctionSide > 0)
      {
        drive(leftMotor, branchSpeed);
        brake(rightMotor);
      }
      else
      {
        brake(leftMotor);
        drive(rightMotor, branchSpeed);
      }
      break;
    case Halting:
      brake(leftMotor);
      brake(rightMotor);
      break;
    case Avoiding:
      if (now - modeStart >= stepMs)
      {
        brake(leftMotor);
        brake(rightMotor);
      }
      else if (avoidStep == TurnOut || avoidStep == TurnOnto)
      {
        driveBoth(passSide * avoidTurnSpeed, -passSide * avoidTurnSpeed);
      }
      else if (avoidStep == TurnParallel || avoidStep == TurnIn)
      {
        driveBoth(-passSide * avoidTurnSpeed, passSide * avoidTurnSpeed);
      }
      else
      {
        // PWM steps are whole numbers: carry the rest over to the next loop.
        const float wanted = balance.trim - passSide * sideLean + carry;
        const int whole = round(wanted);
        carry = wanted - whole;
        driveBoth(dodgeSpeed + whole, dodgeSpeed - whole);
      }
      break;
    default:
      driveBoth(0, 0);
      break;
  }

  // ---- Log, under 64 characters so 9600 baud never blocks the loop ----
  static unsigned long lastReport = 0;
  if (now - lastReport >= 250)
  {
    lastReport = now;
    for (uint8_t i = 0; i < sensorCount; i++)
    {
      Serial.print(sensorValues[i]);
      Serial.print(' ');
    }
    Serial.print(F("| "));
    if (visible)
    {
      Serial.print(error, 2);
    }
    else
    {
      Serial.print('-');
    }
    Serial.print(F(" | "));
    static const char modeLetters[] = {'W', 'F', 'C', 'S', 'B', 'X', 'E', 'H', 'A'};
    Serial.print(modeLetters[mode]);
    Serial.print(static_cast<int>(box));
    Serial.print(' ');
    Serial.print(boxesDone);
    Serial.print(F(" | "));
    Serial.print(static_cast<int>(distanceCm));
    Serial.print(F(" | "));
    Serial.println(balance.trim, 2);
  }
}
