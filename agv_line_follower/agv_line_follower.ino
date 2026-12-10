#include <QTRSensors.h>

QTRSensors qtr;

const uint8_t sensorCount = 5;
// List the sensors from left to right as seen from behind the car.
const uint8_t sensorPins[] = {A0, A1, A2, A3, A4};

uint16_t sensorValues[sensorCount];

struct Motor
{
  uint8_t input1;
  uint8_t input2;
  bool reverse;
};

// Keep both L298N enable jumpers installed. All four inputs use PWM-capable pins.
// The left motor has red at OUT3. The right motor has red at OUT2.
const Motor leftMotor = {10, 11, true};
const Motor rightMotor = {6, 9, true};
const int cruiseSpeed = 90;
const int maxSpeed = 120;
const float kp = 0.0625f;
const float kd = 1.4f;
const int lineCenter = (sensorCount - 1) * 500;
const int reacquireOffset = 500;
const int cornerAdvanceSpeed = 70;
const int pivotSpeed = 60;
const uint8_t cornerSamples = 2;
const uint8_t centeredSamples = 3;
const unsigned long cornerMemoryMs = 250;
const unsigned long minAdvanceMs = 50;
const unsigned long maxAdvanceMs = 120;
const unsigned long pivotLimitMs = 2500;
const unsigned long cornerCooldownMs = 200;
const uint16_t whiteThreshold = 500;
const uint16_t minContrast = 250;

const uint8_t leftEdge = 0b00001;
const uint8_t rightEdge = 0b10000;
const uint8_t centerSensor = 0b00100;
const uint8_t outerSensors = leftEdge | rightEdge;

enum DriveMode { Follow, Advance, Pivot, Stopped };

void setupMotor(const Motor &motor)
{
  digitalWrite(motor.input1, LOW);
  digitalWrite(motor.input2, LOW);
  pinMode(motor.input1, OUTPUT);
  pinMode(motor.input2, OUTPUT);
}

void setMotorSpeed(const Motor &motor, int speed)
{
  const bool reverse = motor.reverse != (speed < 0);
  const uint8_t activeInput = reverse ? motor.input2 : motor.input1;
  const uint8_t inactiveInput = reverse ? motor.input1 : motor.input2;
  analogWrite(inactiveInput, 0);
  analogWrite(activeInput, abs(speed));
}

void setup()
{
  setupMotor(leftMotor);
  setupMotor(rightMotor);
  Serial.begin(9600);

  // Configure five analog sensors
  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, sensorCount);

  Serial.println("Place the car on the mat. Calibration starts in 2 seconds.");
  delay(2000);
  Serial.println("Starting calibration. Slide all five sensors across white and black for 8 seconds.");

  // Calibrate at the normal driving height.
  unsigned long startTime = millis();

  while (millis() - startTime < 8000)
  {
    qtr.calibrate();
    delay(10);
  }

  Serial.println("Calibration complete. Place the white line under the sensors. Driving starts in 2 seconds.");
  delay(2000);
  Serial.println("Sensor readings | Position | Line visible | Mode");
}

void loop()
{
  qtr.readCalibrated(sensorValues);

  const unsigned long now = millis();
  static DriveMode mode = Stopped;
  static unsigned long modeStart = 0;
  static int edgeCandidate = 0;
  static uint8_t edgeCount = 0;
  static uint8_t cornerCount = 0;
  static int turnDirection = 0;
  static int lastPivotDirection = 0;
  static unsigned long lastEdge = 0;
  static bool centerCleared = false;
  static uint8_t centerCount = 0;
  static int lastOffset = 0;
  static bool hasLastOffset = false;

  // Ignore the outer sensor on the turn side briefly after a pivot so the old leg
  // of a sharp V-turn does not pull Follow back into a U-turn.
  int ignoredSensor = -1;
  if (mode == Follow && lastPivotDirection != 0 && now - modeStart < cornerCooldownMs)
  {
    ignoredSensor = lastPivotDirection < 0 ? 0 : sensorCount - 1;
  }

  // Weight only readings light enough to be part of the white line.
  uint16_t lightest = 1000;
  uint16_t darkest = 0;
  uint16_t totalWeight = 0;
  uint32_t weightedPosition = 0;
  uint8_t whiteSensors = 0;
  for (uint8_t i = 0; i < sensorCount; i++)
  {
    if (static_cast<int>(i) == ignoredSensor)
    {
      continue;
    }
    const uint16_t reading = sensorValues[i];
    lightest = min(lightest, reading);
    darkest = max(darkest, reading);
    if (reading <= whiteThreshold)
    {
      whiteSensors |= 1 << i;
      const uint16_t weight = whiteThreshold - reading + 1;
      totalWeight += weight;
      weightedPosition += static_cast<uint32_t>(weight) * i * 1000;
    }
  }

  const bool lineVisible = totalWeight > 0 && darkest - lightest >= minContrast;
  const uint16_t position = lineVisible ? weightedPosition / totalWeight : 0;
  const int offset = static_cast<int>(position) - lineCenter;
  const uint8_t edges = whiteSensors & outerSensors;
  const bool centerSeesLine = lineVisible && (whiteSensors & centerSensor);
  const bool centered = centerSeesLine && edges == 0 && abs(offset) <= reacquireOffset;
  const int edgeDirection = edges == leftEdge ? -1 : edges == rightEdge ? 1 : 0;
  // Detect 90-degree and acute zigzag corners when the center and one outer edge see white.
  const bool cornerPattern = centerSeesLine && edgeDirection != 0;

  if (mode == Follow)
  {
    if (!lineVisible)
    {
      mode = turnDirection != 0 && now - lastEdge <= cornerMemoryMs ? Pivot : Stopped;
      modeStart = now;
      centerCleared = true;
      centerCount = 0;
    }
    else
    {
      if (edgeDirection != edgeCandidate || edgeDirection == 0)
      {
        edgeCandidate = edgeDirection;
        edgeCount = 0;
        cornerCount = 0;
      }
      if (edgeDirection != 0)
      {
        if (edgeCount < cornerSamples)
        {
          edgeCount++;
        }
        if (edgeCount == cornerSamples)
        {
          turnDirection = edgeDirection;
          lastEdge = now;
        }
      }
      if (centered || edges == outerSensors ||
          (edgeDirection != 0 && edgeDirection != turnDirection))
      {
        turnDirection = 0;
      }

      if (cornerPattern && now - modeStart >= cornerCooldownMs)
      {
        cornerCount++;
        if (cornerCount == cornerSamples)
        {
          mode = Advance;
          modeStart = now;
        }
      }
      else
      {
        cornerCount = 0;
      }
    }
  }

  // The sensors reach the corner before the wheel axle.
  if (mode == Advance && ((now - modeStart >= minAdvanceMs && !centerSeesLine) ||
                          now - modeStart >= maxAdvanceMs))
  {
    mode = Pivot;
    modeStart = now;
    centerCleared = !centerSeesLine;
  }

  if (mode == Pivot)
  {
    // Wait until the center sensor leaves the corner before reacquiring the new line.
    if (!centerSeesLine)
    {
      centerCleared = true;
    }
    // Hand back to Follow when the new line reaches the sensor just before the
    // center on the turn side, so spin momentum finishes the turn instead of
    // carrying the car past the line. PD then centers it.
    const uint8_t leadingSensor = turnDirection < 0 ? 0b00010 : 0b01000;
    if (centerCleared && lineVisible && (whiteSensors & (centerSensor | leadingSensor)))
    {
      lastPivotDirection = turnDirection;
      mode = Follow;
      modeStart = now;
      turnDirection = 0;
      edgeCandidate = 0;
      edgeCount = 0;
      cornerCount = 0;
      centerCount = 0;
    }
    else if (now - modeStart >= pivotLimitMs)
    {
      lastPivotDirection = 0;
      mode = Stopped;
      modeStart = now;
      centerCount = 0;
    }
  }
  else if (mode == Stopped)
  {
    if (centered)
    {
      centerCount++;
    }
    else
    {
      centerCount = 0;
    }

    if (centerCount == centeredSamples)
    {
      mode = Follow;
      turnDirection = 0;
      edgeCandidate = 0;
      edgeCount = 0;
      cornerCount = 0;
      centerCount = 0;
    }
  }

  int leftSpeed = 0;
  int rightSpeed = 0;
  if (mode == Advance || (mode == Follow && cornerPattern))
  {
    leftSpeed = rightSpeed = cornerAdvanceSpeed;
    hasLastOffset = false;
  }
  else if (mode == Pivot)
  {
    leftSpeed = turnDirection * pivotSpeed;
    rightSpeed = -leftSpeed;
    hasLastOffset = false;
  }
  else if (mode == Follow)
  {
    const int derivative = hasLastOffset ? offset - lastOffset : 0;
    lastOffset = offset;
    hasLastOffset = true;
    const int correction = static_cast<int>(kp * offset + kd * derivative);
    leftSpeed = constrain(cruiseSpeed + correction, 0, maxSpeed);
    rightSpeed = constrain(cruiseSpeed - correction, 0, maxSpeed);
  }
  else
  {
    hasLastOffset = false;
  }

  setMotorSpeed(leftMotor, leftSpeed);
  setMotorSpeed(rightMotor, rightSpeed);

  static unsigned long lastReport = 0;
  if (now - lastReport >= 200)
  {
    lastReport = now;
    for (uint8_t i = 0; i < sensorCount; i++)
    {
      Serial.print(sensorValues[i]);
      Serial.print('\t');
    }
    Serial.print("| ");
    if (lineVisible)
    {
      Serial.print(position);
    }
    else
    {
      Serial.print('-');
    }
    Serial.print(" | ");
    Serial.print(lineVisible ? "yes" : "no");
    Serial.print(" | ");
    switch (mode)
    {
      case Follow: Serial.println("follow"); break;
      case Advance: Serial.println("advance"); break;
      case Pivot: Serial.println("pivot"); break;
      case Stopped: Serial.println("stopped"); break;
    }
  }

  delay(10);
}
