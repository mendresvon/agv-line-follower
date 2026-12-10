// Line follower v2: a from-scratch rewrite of sketch_nov5a.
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
//      After the box, a line that crosses all five sensors is the finish bar.
//   7. An obstacle on the line (HC-SR04 ultrasonic sensor): stop, spin toward
//      avoidSide until the sensor sees past it, then arc back the other way
//      until the line sensors find the line beyond it, and follow on.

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
const float straightSpeed = 40;   // On a straight line (PWM about 95).
const float curveSpeed = 25;      // At large error (PWM about 80).
const float slowdownError = 0.5;  // Error at which the car reaches curveSpeed.
const float maxForward = 65;      // Cap for the outer wheel (PWM about 120).
const float maxReverse = 40;      // How far the inner wheel may reverse.

const float kp = 60;              // Steering per unit of error.
const float kd = 12;              // Steering per unit of error per second.
const float derivativeTau = 0.02; // Seconds of smoothing on the derivative.

const float searchSpeed = 18;     // Spin speed when the line is lost.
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
const unsigned long wideWindowMs = 60;   // All five sensors white within this time = wide line.
const float branchSpeed = 25;            // Outer wheel speed while turning into the exit branch.
const unsigned long branchLimitMs = 2000;
const uint8_t branchSamples = 2;         // Readings in a row that confirm the exit branch.

// Obstacle bypass. +1 goes around on the right, -1 on the left.
const int avoidSide = 1;
const uint16_t obstacleCm = 20;          // Closer than this while following: obstacle.
const uint16_t clearCm = 35;             // Farther than this while turning out: path is clear.
const uint8_t obstacleReadings = 2;      // Pings in a row that confirm (or clear) an obstacle.
const unsigned long pingMs = 60;         // Time between pings (the HC-SR04 needs 60 ms).
const unsigned long avoidStopMs = 400;   // Hold still before going around.
const float avoidTurnSpeed = 20;         // Spin speed while turning away from the obstacle.
const unsigned long avoidExtraMs = 250;  // Keep turning this long after the path looks clear.
const float arcInner = 12;               // Arc back toward the line: inner wheel speed.
const float arcOuter = 35;               // Outer wheel speed. Closer to arcInner = wider arc.
const uint8_t lineGoneFrames = 20;       // Dark readings before a line counts as the far side.
const unsigned long avoidLimitMs = 15000; // Give up and stop if the bypass takes longer.

const uint16_t minLineStrength = 300; // Brightest sensor must reach this (0..1000).
const uint16_t minContrast = 250;     // Brightest minus darkest sensor.
const uint16_t noiseFloor = 30;       // Ignore readings this close to the background.
const uint16_t whiteLevel = 500;      // Calibrated reading below this counts as white.

const unsigned long loopPeriodUs = 5000;
// ------------------------------------------------------------------------------

enum Mode { Waiting, Following, Coasting, Searching, Branching, Stopped, Finished, Halting, TurningOut, Arcing };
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
  whiteMask = 0;
  for (uint8_t i = 0; i < sensorCount; i++)
  {
    strength[i] = 1000 - min(sensorValues[i], static_cast<uint16_t>(1000));
    brightest = max(brightest, strength[i]);
    darkest = min(darkest, strength[i]);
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
  if (brightest < minLineStrength || brightest - darkest < minContrast)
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

const uint16_t noEchoCm = 999;

// Sends a ping every pingMs. Returns true when a new distance is ready.
// No echo (nothing in range, or the sensor unplugged) reads as noEchoCm.
bool readDistance(unsigned long now, uint16_t &cm)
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
    cm = width / 58 < noEchoCm ? width / 58 : noEchoCm;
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
  Serial.println(F("A0 A1 A2 A3 A4 | error | mode box | cm"));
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
  static BoxState box = BeforeBox;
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
  static uint16_t distanceCm = noEchoCm;
  static uint8_t nearCount = 0;
  static uint8_t farCount = 0;
  static unsigned long avoidStart = 0;
  static unsigned long clearTime = 0;
  static uint8_t darkFrames = 0;
  static bool rejoining = false;

  float error = 0;
  uint8_t white = 0;
  const bool visible = readLine(error, white);

  // Obstacle distance: count pings in a row that are near, and far.
  if (readDistance(now, distanceCm))
  {
    nearCount = distanceCm > 0 && distanceCm < obstacleCm ? min(nearCount + 1, 250) : 0;
    farCount = distanceCm > clearCm ? min(farCount + 1, 250) : 0;
  }
  // While going around: the line sensors must leave the old line (dark for a
  // moment) before a line counts as the far side. Kept once reached.
  if ((mode == TurningOut || mode == Arcing) && darkFrames < lineGoneFrames)
  {
    darkFrames = visible ? 0 : darkFrames + 1;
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
  wide = wide && countBits(white) >= 3 && !cornerSplit && !rejoining;
  // Rejoined: lined up once the car settles on the line.
  if (rejoining && settledFrames >= settleFrames)
  {
    rejoining = false;
    sideLocked = false;
  }

  // Where the line was in the last frame it was seen. Lost while centered
  // means a gap or the end of the line, not a turn. Only while following, so
  // a faint glimpse during a spin cannot cancel the spin.
  if (mode == Following && visible && !sideLocked)
  {
    lastSide = error > sideError ? 1 : error < -sideError ? -1 : 0;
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
      lastError = error;
      derivative = 0;
      centeredCount = 0;
      box = BeforeBox;
      lastSide = 0;
      sideLocked = false;
      rejoining = false;
      splitSide = 0;
      splitTime = 0;
      splitStart = 0;
      splitFrames = 0;
      settledFrames = 0;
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
    avoidStart = now;
    splitSide = 0;
  }
  else if ((mode == Halting || mode == TurningOut || mode == Arcing) && now - avoidStart >= avoidLimitMs)
  {
    mode = Stopped;
  }
  else if (mode == Halting && now - modeStart >= avoidStopMs)
  {
    mode = TurningOut;
    modeStart = now;
    clearTime = 0;
    darkFrames = 0;
  }
  else if (mode == TurningOut)
  {
    // Spin away until the sensor sees past the obstacle, then a little more
    // so the side of the car clears it too.
    if (clearTime == 0 && farCount >= obstacleReadings)
    {
      clearTime = now;
    }
    if (clearTime != 0 && now - clearTime >= avoidExtraMs)
    {
      mode = Arcing;
      modeStart = now;
      nearCount = 0;
    }
  }
  else if (mode == Arcing && nearCount >= obstacleReadings)
  {
    // Curving into the obstacle again: turn out further.
    mode = TurningOut;
    modeStart = now;
    clearTime = 0;
  }
  else if (mode == Arcing && darkFrames >= lineGoneFrames && visible && (white & centerSensor))
  {
    // The line beyond the obstacle. Around a big box the car can meet it
    // almost square, so this works like a 90 degree corner: follow on, and
    // if the line slips away, spin toward avoidSide to line up with it.
    mode = Following;
    modeStart = now;
    lastError = error;
    derivative = 0;
    lastSide = avoidSide;
    sideLocked = true;
    rejoining = true;
    splitSide = 0;
    splitTime = 0;
    splitFrames = 0;
    settledFrames = 0;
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
    lastError = error;
    derivative = 0;
    if (box == EnteringBox)
    {
      box = InBox;
      sideLocked = false;
    }
    if (rejoining)
    {
      rejoining = false;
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
  if (mode == Following && box == InBox)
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
      box = AfterBox;
      branchCount = 0;
    }
  }

#ifdef LINE_SIM
  simDebug(mode, box, lastSide, splitSide, visible, error);
#endif
  // Past the box edge without a search (the car slid straight onto a box
  // side): once it follows a single narrow line for a moment, it is inside.
  if (mode == Following && box == EnteringBox)
  {
    narrowFrames = runs == 1 && countBits(white) <= 2 ? narrowFrames + 1 : 0;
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

  // ---- Motor output ----
  switch (mode)
  {
    case Following:
    {
      const float rawDerivative = (error - lastError) / dt;
      lastError = error;
      derivative += (rawDerivative - derivative) * (dt / (derivativeTau + dt));

      const float steer = kp * error + kd * derivative;
      const float slowdown = min(fabs(error) / slowdownError, 1.0f);
      float base = straightSpeed - (straightSpeed - curveSpeed) * slowdown;
      if (splitSide != 0)
      {
        base = curveSpeed;  // A sharp corner is coming: arrive slowly.
      }

      float left = base + steer;
      float right = base - steer;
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
      break;
    }
    case Coasting:
      driveBoth(curveSpeed, curveSpeed);
      break;
    case Searching:
      driveBoth(lastSide * searchSpeed, -lastSide * searchSpeed);
      break;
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
    case TurningOut:
      driveBoth(avoidSide * avoidTurnSpeed, -avoidSide * avoidTurnSpeed);
      break;
    case Arcing:
      // Curve back toward the line, away from avoidSide.
      if (avoidSide > 0)
      {
        driveBoth(arcInner, arcOuter);
      }
      else
      {
        driveBoth(arcOuter, arcInner);
      }
      break;
    default:
      driveBoth(0, 0);
      break;
  }

  // ---- Log, kept short so 9600 baud never blocks the loop ----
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
    static const char modeLetters[] = {'W', 'F', 'C', 'S', 'B', 'X', 'E', 'H', 'T', 'A'};
    Serial.print(modeLetters[mode]);
    Serial.print(static_cast<int>(box));
    Serial.print(F(" | "));
    Serial.println(distanceCm);
  }
}
