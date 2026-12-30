const bool LEFT_MOTOR_REVERSED  = true;
const bool RIGHT_MOTOR_REVERSED = true;

const uint8_t SWITCH_ACTIVE_LEVEL = HIGH;

const unsigned long SWITCH_DEBOUNCE_MS = 25UL;
const unsigned long START_HOLD_MS = 4000UL;

const unsigned long MIN_RETREAT_MS = 300UL;
const unsigned long MAX_RETREAT_MS = 1000UL;
const unsigned long TURN_DURATION_MS = 300UL;

const float MAX_ENGAGEMENT_DISTANCE_CM = 70.0f;
const float MIN_ENGAGEMENT_DISTANCE_CM = 2.0f;

const unsigned long ULTRASONIC_INTERVAL_MS = 65UL;
const unsigned long ULTRASONIC_TIMEOUT_US = 12000UL;
const unsigned long TRIGGER_PULSE_US = 12UL;

#define DEBUG_ENABLED 1
const unsigned long DEBUG_INTERVAL_MS = 300UL;

const uint8_t switchPin = 2;

const uint8_t frontLeftIRPin  = 3;
const uint8_t frontRightIRPin = 4;
const uint8_t backLeftIRPin   = 5;
const uint8_t backRightIRPin  = 12;

const uint8_t trigPin = 6;
const uint8_t echoPin = 7;

const uint8_t motorLeftPin1  = 8;
const uint8_t motorLeftPin2  = 9;
const uint8_t motorRightPin1 = 10;
const uint8_t motorRightPin2 = 11;

uint8_t safeLevelFrontLeft  = LOW;
uint8_t safeLevelFrontRight = LOW;
uint8_t safeLevelBackLeft   = LOW;
uint8_t safeLevelBackRight  = LOW;

uint8_t rawFrontLeft  = LOW;
uint8_t rawFrontRight = LOW;
uint8_t rawBackLeft   = LOW;
uint8_t rawBackRight  = LOW;

bool frontLeftBorder  = false;
bool frontRightBorder = false;
bool backLeftBorder   = false;
bool backRightBorder  = false;

bool frontEdge = false;
bool backEdge  = false;
bool leftEdge  = false;
bool rightEdge = false;
bool anyEdge   = false;

uint8_t currentIRMask = 0;

float opponentDistance = -1.0f;
bool opponentDetected = false;

bool ultrasonicHasValidReading = false;

enum UltrasonicState : uint8_t {
  US_IDLE,
  US_TRIGGER_HIGH,
  US_WAIT_FOR_RISE,
  US_WAIT_FOR_FALL
};

UltrasonicState ultrasonicState = US_IDLE;

unsigned long lastUltrasonicPingMs = 0;
unsigned long ultrasonicStateStartUs = 0;
unsigned long echoStartUs = 0;

bool algorithmEnabled = false;

bool rawSwitchActive = false;
bool stableSwitchActive = false;

unsigned long lastSwitchChangeMs = 0;

bool startTimerRunning = false;
unsigned long startTimerMs = 0;

enum EdgePhase : uint8_t {
  EDGE_IDLE,
  EDGE_RETREAT,
  EDGE_TURN,
  EDGE_BLOCKED
};

EdgePhase edgePhase = EDGE_IDLE;
unsigned long edgePhaseStartMs = 0;

bool retreatBackward = true;
bool turnClockwise = true;

bool nextFallbackTurnClockwise = true;

enum MotorState : uint8_t {
  MOTOR_STOPPED,
  MOTOR_FORWARD,
  MOTOR_BACKWARD,
  MOTOR_ROTATE_CW,
  MOTOR_ROTATE_CCW
};

MotorState motorState = MOTOR_STOPPED;

#if DEBUG_ENABLED
unsigned long lastDebugMs = 0;
#endif

void calibrateIRSensors();
void readIRSensors();
void updateSwitch();
void updateUltrasonic();
void finishUltrasonicMeasurement(unsigned long echoDurationUs);

uint8_t countActiveSensors();
uint8_t countFrontSensors();
uint8_t countRearSensors();
uint8_t countLeftSensors();
uint8_t countRightSensors();

void chooseTurnFromCurrentPattern();
void startEdgeEscape();
void switchToTurnEscape();
void updateMovement();
void enterBlockedState();

void setDrive(bool leftForward, bool rightForward);
void moveForward();
void moveBackward();
void rotateClockwise();
void rotateCounterClockwise();
void stopMotors();

#if DEBUG_ENABLED
void printDebugStatus();
#endif

void setup() {

  pinMode(switchPin, INPUT);

  pinMode(frontLeftIRPin, INPUT);
  pinMode(frontRightIRPin, INPUT);
  pinMode(backLeftIRPin, INPUT);
  pinMode(backRightIRPin, INPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);

  pinMode(motorLeftPin1, OUTPUT);
  pinMode(motorLeftPin2, OUTPUT);
  pinMode(motorRightPin1, OUTPUT);
  pinMode(motorRightPin2, OUTPUT);

  stopMotors();

#if DEBUG_ENABLED
  Serial.begin(115200);
  Serial.println(F("SUMO ROBOT READY"));
  Serial.println(F("Keep all IR sensors on SAFE floor during startup."));
#endif

  calibrateIRSensors();
  readIRSensors();

#if DEBUG_ENABLED
  Serial.print(F("SAFE RAW FL/FR/BL/BR="));
  Serial.print(safeLevelFrontLeft);
  Serial.print('/');
  Serial.print(safeLevelFrontRight);
  Serial.print('/');
  Serial.print(safeLevelBackLeft);
  Serial.print('/');
  Serial.println(safeLevelBackRight);
  Serial.println(F("D2 HIGH for 4 seconds = START; LOW = STOP"));
#endif

  rawSwitchActive =
    (digitalRead(switchPin) == SWITCH_ACTIVE_LEVEL);

  stableSwitchActive = rawSwitchActive;
  lastSwitchChangeMs = millis();
  lastUltrasonicPingMs = millis();
}

void loop() {

  readIRSensors();

  updateSwitch();

  updateUltrasonic();

  if (!algorithmEnabled) {
    edgePhase = EDGE_IDLE;
    stopMotors();
  }
  else {
    updateMovement();
  }

#if DEBUG_ENABLED
  printDebugStatus();
#endif
}

void calibrateIRSensors() {

  const uint8_t samples = 31;

  uint8_t highFL = 0;
  uint8_t highFR = 0;
  uint8_t highBL = 0;
  uint8_t highBR = 0;

  for (uint8_t i = 0; i < samples; i++) {

    if (digitalRead(frontLeftIRPin) == HIGH) highFL++;
    if (digitalRead(frontRightIRPin) == HIGH) highFR++;
    if (digitalRead(backLeftIRPin) == HIGH) highBL++;
    if (digitalRead(backRightIRPin) == HIGH) highBR++;

    delay(4);
  }

  safeLevelFrontLeft =
    (highFL > samples / 2) ? HIGH : LOW;

  safeLevelFrontRight =
    (highFR > samples / 2) ? HIGH : LOW;

  safeLevelBackLeft =
    (highBL > samples / 2) ? HIGH : LOW;

  safeLevelBackRight =
    (highBR > samples / 2) ? HIGH : LOW;
}

void readIRSensors() {

  rawFrontLeft = digitalRead(frontLeftIRPin);
  rawFrontRight = digitalRead(frontRightIRPin);
  rawBackLeft = digitalRead(backLeftIRPin);
  rawBackRight = digitalRead(backRightIRPin);

  frontLeftBorder = (rawFrontLeft != safeLevelFrontLeft);
  frontRightBorder = (rawFrontRight != safeLevelFrontRight);
  backLeftBorder = (rawBackLeft != safeLevelBackLeft);
  backRightBorder = (rawBackRight != safeLevelBackRight);

  frontEdge = frontLeftBorder || frontRightBorder;
  backEdge = backLeftBorder || backRightBorder;
  leftEdge = frontLeftBorder || backLeftBorder;
  rightEdge = frontRightBorder || backRightBorder;

  anyEdge = frontEdge || backEdge;

  currentIRMask = 0;
  if (frontLeftBorder)  currentIRMask |= 0x01;
  if (frontRightBorder) currentIRMask |= 0x02;
  if (backLeftBorder)   currentIRMask |= 0x04;
  if (backRightBorder)  currentIRMask |= 0x08;
}

uint8_t countActiveSensors() {
  uint8_t count = 0;
  if (frontLeftBorder)  count++;
  if (frontRightBorder) count++;
  if (backLeftBorder)   count++;
  if (backRightBorder)  count++;
  return count;
}

uint8_t countFrontSensors() {
  return (uint8_t)frontLeftBorder + (uint8_t)frontRightBorder;
}

uint8_t countRearSensors() {
  return (uint8_t)backLeftBorder + (uint8_t)backRightBorder;
}

uint8_t countLeftSensors() {
  return (uint8_t)frontLeftBorder + (uint8_t)backLeftBorder;
}

uint8_t countRightSensors() {
  return (uint8_t)frontRightBorder + (uint8_t)backRightBorder;
}

void updateSwitch() {

  const unsigned long now = millis();
  const bool newRawState =
    (digitalRead(switchPin) == SWITCH_ACTIVE_LEVEL);

  if (newRawState != rawSwitchActive) {
    rawSwitchActive = newRawState;
    lastSwitchChangeMs = now;
  }

  if (now - lastSwitchChangeMs >= SWITCH_DEBOUNCE_MS) {
    stableSwitchActive = rawSwitchActive;
  }

  if (!algorithmEnabled) {

    if (stableSwitchActive) {

      if (!startTimerRunning) {
        startTimerRunning = true;
        startTimerMs = now;
      }
      else if (now - startTimerMs >= START_HOLD_MS) {
        algorithmEnabled = true;
        startTimerRunning = false;
        edgePhase = EDGE_IDLE;
        stopMotors();
#if DEBUG_ENABLED
        Serial.println(F("ALGORITHM ENABLED"));
#endif
      }

    } else {
      startTimerRunning = false;
    }
  }

  else if (!stableSwitchActive) {
    algorithmEnabled = false;
    startTimerRunning = false;
    edgePhase = EDGE_IDLE;
    stopMotors();
#if DEBUG_ENABLED
    Serial.println(F("ALGORITHM DISABLED"));
#endif
  }
}

void finishUltrasonicMeasurement(unsigned long echoDurationUs) {

  if (echoDurationUs == 0) {
    opponentDistance = -1.0f;
    opponentDetected = false;
    ultrasonicHasValidReading = false;
    return;
  }

  opponentDistance = (echoDurationUs * 0.0343f) / 2.0f;
  ultrasonicHasValidReading = true;

  opponentDetected =
    (opponentDistance >= MIN_ENGAGEMENT_DISTANCE_CM &&
     opponentDistance <= MAX_ENGAGEMENT_DISTANCE_CM);
}

void updateUltrasonic() {

  const unsigned long nowUs = micros();
  const unsigned long nowMs = millis();

  switch (ultrasonicState) {

    case US_IDLE:
      if (nowMs - lastUltrasonicPingMs >= ULTRASONIC_INTERVAL_MS) {
        lastUltrasonicPingMs = nowMs;
        digitalWrite(trigPin, HIGH);
        ultrasonicStateStartUs = nowUs;
        ultrasonicState = US_TRIGGER_HIGH;
      }
      break;

    case US_TRIGGER_HIGH:
      if (nowUs - ultrasonicStateStartUs >= TRIGGER_PULSE_US) {
        digitalWrite(trigPin, LOW);
        ultrasonicStateStartUs = nowUs;
        ultrasonicState = US_WAIT_FOR_RISE;
      }
      break;

    case US_WAIT_FOR_RISE:
      if (digitalRead(echoPin) == HIGH) {
        echoStartUs = nowUs;
        ultrasonicState = US_WAIT_FOR_FALL;
      }
      else if (nowUs - ultrasonicStateStartUs >= ULTRASONIC_TIMEOUT_US) {
        finishUltrasonicMeasurement(0);
        ultrasonicState = US_IDLE;
      }
      break;

    case US_WAIT_FOR_FALL:
      if (digitalRead(echoPin) == LOW) {
        const unsigned long echoDuration = nowUs - echoStartUs;
        finishUltrasonicMeasurement(echoDuration);
        ultrasonicState = US_IDLE;
      }
      else if (nowUs - echoStartUs >= ULTRASONIC_TIMEOUT_US) {
        finishUltrasonicMeasurement(0);
        ultrasonicState = US_IDLE;
      }
      break;
  }
}

void chooseTurnFromCurrentPattern() {

  const uint8_t leftCount = countLeftSensors();
  const uint8_t rightCount = countRightSensors();

  if (leftCount > rightCount) {
    turnClockwise = true;
  }
  else if (rightCount > leftCount) {
    turnClockwise = false;
  }
  else {
    turnClockwise = nextFallbackTurnClockwise;
    nextFallbackTurnClockwise = !nextFallbackTurnClockwise;
  }
}

void enterBlockedState() {
  stopMotors();
  edgePhase = EDGE_BLOCKED;
#if DEBUG_ENABLED
  Serial.println(F("ALL FOUR IR SENSORS BLACK - SAFETY STOP"));
#endif
}

void startEdgeEscape() {

  const uint8_t activeCount = countActiveSensors();
  const uint8_t frontCount = countFrontSensors();
  const uint8_t rearCount = countRearSensors();
  const uint8_t leftCount = countLeftSensors();
  const uint8_t rightCount = countRightSensors();

  edgePhaseStartMs = millis();

  if (activeCount == 4) {
    enterBlockedState();
    return;
  }

  if (frontCount > 0 && rearCount == 0) {

    retreatBackward = true;

    if (frontLeftBorder && !frontRightBorder) {
      turnClockwise = true;
    }
    else if (frontRightBorder && !frontLeftBorder) {
      turnClockwise = false;
    }
    else {
      chooseTurnFromCurrentPattern();
    }

    edgePhase = EDGE_RETREAT;
    return;
  }

  if (rearCount > 0 && frontCount == 0) {

    retreatBackward = false;

    if (backLeftBorder && !backRightBorder) {
      turnClockwise = false;
    }
    else if (backRightBorder && !backLeftBorder) {
      turnClockwise = true;
    }
    else {
      chooseTurnFromCurrentPattern();
    }

    edgePhase = EDGE_RETREAT;
    return;
  }

  if (leftCount > rightCount) {
    turnClockwise = true;
  }
  else if (rightCount > leftCount) {
    turnClockwise = false;
  }
  else {
    chooseTurnFromCurrentPattern();
  }

  edgePhase = EDGE_TURN;
  edgePhaseStartMs = millis();
}

void switchToTurnEscape() {

  chooseTurnFromCurrentPattern();

  edgePhase = EDGE_TURN;
  edgePhaseStartMs = millis();
}

void updateMovement() {

  if (countActiveSensors() == 4) {
    if (edgePhase != EDGE_BLOCKED) {
      enterBlockedState();
    }
    else {
      stopMotors();
    }
    return;
  }

  if (edgePhase == EDGE_IDLE && anyEdge) {
    startEdgeEscape();
  }

  switch (edgePhase) {

    case EDGE_RETREAT: {

      const unsigned long elapsed = millis() - edgePhaseStartMs;

      const bool dangerousRetreatSide =
        retreatBackward ? backEdge : frontEdge;

      if (dangerousRetreatSide) {
        switchToTurnEscape();
        break;
      }

      if (retreatBackward) {
        moveBackward();
      }
      else {
        moveForward();
      }

      const bool originalEdgeSideClear =
        retreatBackward ? !frontEdge : !backEdge;

      if (elapsed >= MIN_RETREAT_MS && originalEdgeSideClear) {
        edgePhase = EDGE_TURN;
        edgePhaseStartMs = millis();
      }
      else if (elapsed >= MAX_RETREAT_MS) {
        switchToTurnEscape();
      }

      break;
    }

    case EDGE_TURN: {

      if (millis() - edgePhaseStartMs < TURN_DURATION_MS) {
        if (turnClockwise) {
          rotateClockwise();
        }
        else {
          rotateCounterClockwise();
        }
      }
      else {
        if (countActiveSensors() == 4) {
          enterBlockedState();
        }
        else if (anyEdge) {
          startEdgeEscape();
        }
        else {
          edgePhase = EDGE_IDLE;
        }
      }

      break;
    }

    case EDGE_BLOCKED:
      stopMotors();

      if (countActiveSensors() < 4) {
        edgePhase = EDGE_IDLE;
        if (anyEdge) {
          startEdgeEscape();
        }
      }
      break;

    case EDGE_IDLE:
    default:
      if (anyEdge) {
        startEdgeEscape();
      }
      else if (opponentDetected) {
        moveForward();
      }
      else {
        rotateClockwise();
      }
      break;
  }
}

void setDrive(bool leftForward, bool rightForward) {

  const bool leftElectricalForward =
    leftForward ^ LEFT_MOTOR_REVERSED;

  const bool rightElectricalForward =
    rightForward ^ RIGHT_MOTOR_REVERSED;

  digitalWrite(
    motorLeftPin1,
    leftElectricalForward ? HIGH : LOW
  );
  digitalWrite(
    motorLeftPin2,
    leftElectricalForward ? LOW : HIGH
  );

  digitalWrite(
    motorRightPin1,
    rightElectricalForward ? HIGH : LOW
  );
  digitalWrite(
    motorRightPin2,
    rightElectricalForward ? LOW : HIGH
  );

  if (leftForward && rightForward) {
    motorState = MOTOR_FORWARD;
  }
  else if (!leftForward && !rightForward) {
    motorState = MOTOR_BACKWARD;
  }
  else if (leftForward && !rightForward) {
    motorState = MOTOR_ROTATE_CW;
  }
  else {
    motorState = MOTOR_ROTATE_CCW;
  }
}

void moveForward() {
  setDrive(true, true);
}

void moveBackward() {
  setDrive(false, false);
}

void rotateClockwise() {
  setDrive(true, false);
}

void rotateCounterClockwise() {
  setDrive(false, true);
}

void stopMotors() {
  digitalWrite(motorLeftPin1, LOW);
  digitalWrite(motorLeftPin2, LOW);
  digitalWrite(motorRightPin1, LOW);
  digitalWrite(motorRightPin2, LOW);
  motorState = MOTOR_STOPPED;
}

#if DEBUG_ENABLED

void printDebugStatus() {

  if (millis() - lastDebugMs < DEBUG_INTERVAL_MS) {
    return;
  }

  if (ultrasonicState != US_IDLE) {
    return;
  }

  if (Serial.availableForWrite() < 48) {
    return;
  }

  lastDebugMs = millis();

  Serial.print(F("IR=0x"));
  Serial.print(currentIRMask, HEX);
  Serial.print(F(" US="));

  if (ultrasonicHasValidReading) {
    Serial.print(opponentDistance, 1);
    Serial.print(F("cm"));
  }
  else {
    Serial.print(F("NO_ECHO"));
  }

  Serial.print(F(" T="));
  Serial.print(opponentDetected ? 1 : 0);
  Serial.print(F(" M="));

  switch (motorState) {
    case MOTOR_FORWARD:
      Serial.println(F("FWD"));
      break;
    case MOTOR_BACKWARD:
      Serial.println(F("REV"));
      break;
    case MOTOR_ROTATE_CW:
      Serial.println(F("CW"));
      break;
    case MOTOR_ROTATE_CCW:
      Serial.println(F("CCW"));
      break;
    default:
      Serial.println(F("STOP"));
      break;
  }
}

#endif
