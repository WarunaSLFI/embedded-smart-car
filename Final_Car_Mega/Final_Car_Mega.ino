/*
############################################################
>>  Embedded Projects 1 - Final demonstration (Arduino Mega)
>>
>>  Two driving modes, switched with the joystick button (pin 19):
>>
>>    JOYSTICK mode  The car is driven with the joystick. The further
>>                   the stick is pushed, the faster the car goes.
>>                   Forward/back = Y axis, left/right = X axis.
>>
>>    ESP mode       The car follows commands from the webpage. The
>>                   ESP8266 sends them over UART (ESP TX -> Mega RX0):
>>                     Move:<cm>        -50 ... 50, negative = backwards
>>                     Turn:<deg>       -360 ... 360, relative turn,
>>                                      positive = right (clockwise)
>>                     Find:<North|East|South|West>
>>                                      turn to face that direction
>>                     Speed:<percent>  30 ... 100, driving speed
>>                     IP:<address>     ESP's IP address (shown on LCD)
>>
>>  Compass calibration: the car MUST face true North when it is
>>  switched on or reset. The first reading is used to calculate an
>>  offset, so that North = 0, East = 90, South = 180, West = 270.
>>
>>  Error handling (stuck turn), marked with // ERROR handling:
>>    If the car does not rotate during a turn, it first tries harder
>>    (more motor power), then tries the other way round, and finally
>>    stops trying. Every step is shown on the LCD.
>>
>>  The Serial baud rate MUST be the same as Serial.begin() in the
>>  ESP code. Disconnect the ESP TX -> Mega RX0 wire when uploading!
############################################################
*/

#include <Wire.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>
#include <math.h>


// ============================================================
// Settings and pins
// ============================================================

// ---- Serial / UART (must match Serial.begin() in the ESP code) ----
const unsigned long SERIAL_BAUD = 115200;

// ---- Motors ----
const byte MOTOR_FORWARD   = 1;
const byte MOTOR_BACKWARD  = 0;
const byte MOTOR_R_DIR_PIN = 7;
const byte MOTOR_L_DIR_PIN = 8;
const byte MOTOR_R_PWM_PIN = 9;
const byte MOTOR_L_PWM_PIN = 10;

// ---- Encoders ----
const byte ENCODER_L_PIN = 2;
const byte ENCODER_R_PIN = 3;
const unsigned long PULSE_DEBOUNCE_US = 500;
const float PULSES_PER_CM = 10.4;

// ---- Joystick ----
const byte JOY_X_PIN = A8;
const byte JOY_Y_PIN = A9;
const byte JOY_BUTTON_PIN = 19;               // mode switch button
const int  JOY_DEADZONE = 40;                 // ignore small movements around the centre
const bool JOY_INVERT_X = false;              // set true if left/right is the wrong way
const bool JOY_INVERT_Y = false;              // set true if forward/back is the wrong way
const int  JOY_MIN_PWM = 40;                  // below this the motors only hum
const unsigned long JOY_INTERVAL_MS = 20;
const unsigned long BUTTON_DEBOUNCE_MS = 300;

// ---- Compass (CMPS14, I2C: SDA = 20, SCL = 21) ----
const byte CMPS14_ADDRESS    = 0x60;          // datasheet 0xC0 >> 1
const byte BEARING_16BIT_REG = 0x02;          // high byte 0x02, low byte 0x03
const unsigned long I2C_TIMEOUT_US = 3000;    // a broken read gives up instead of freezing
const byte COMPASS_READ_TRIES = 3;            // motor noise can break a single read
const byte CALIBRATION_SAMPLES = 10;

// ---- Speed (Speed:<percent> from the webpage) ----
const int SPEED_MIN_PERCENT = 30;             // below this the car does not move reliably
const int SPEED_MAX_PERCENT = 100;
const int SPEED_DEFAULT_PERCENT = 80;

// ---- Drive (Move command) ----
const int   MAX_DRIVE_CM = 50;
const int   START_PWM = 70;                   // soft start
const unsigned long RAMP_TIME_MS = 800;
const int   SLOW_PWM = 130;                   // speed near the end of the drive
const long  SLOWDOWN_PULSES = 150;            // slow down for the last ~15 cm
const long  STOP_EARLY_PULSES = 8;            // the car coasts this much after the stop
const float DRIVE_KP = 1.5;                   // straight-line correction gain
const int   MAX_CORRECTION = 50;
const unsigned long DRIVE_INTERVAL_MS = 20;
const unsigned long DRIVE_STALL_MS = 1000;    // stop if the encoders do not move
const unsigned long DRIVE_SETTLE_MS = 300;    // wait for coasting before reporting

// ---- Turn (Turn and Find commands) ----
const int   MAX_RELATIVE_TURN = 360;
const int   HEADING_TOLERANCE = 4;            // aligned if within +/- 4 deg
const float COAST_ANGLE = 8.0;                // cut the motors this many degrees early
const float RAMP_ZONE = 60.0;                 // turn speed ramps down over this many degrees
const float FLIP_GUARD_ANGLE = 170.0;         // near 180 deg keep the chosen direction
const float BIG_ERROR = 25.0;                 // over this: turn again, under: nudge
const int   MIN_TURN_PWM = 120;
const int   MAX_TURN_PWM = 200;
const unsigned long SETTLE_MS = 350;
const int   NUDGE_PWM = 140;
const int   NUDGE_PWM_STEP = 15;
const int   MAX_NUDGE_PWM = 220;
const unsigned long NUDGE_MS = 50;
const bool  INVERT_TURN = false;              // set true if the car spins the wrong way
const unsigned long TURN_INTERVAL_MS = 30;
const unsigned long TURN_TIMEOUT_MS = 20000;  // safety stop for a turn that never ends

// ---- Stuck turn detection ----
const unsigned long STUCK_CHECK_MS = 1000;    // ERROR handling: how often rotation is checked
const float STUCK_MIN_DEGREES = 3.0;          // ERROR handling: less rotation than this = stuck
const int   HARDER_PWM_BOOST = 80;            // ERROR handling: extra power when trying harder

// ---- LCD ----
LiquidCrystal lcd(37, 36, 35, 34, 33, 32);
const byte LCD_COLUMNS = 20;
const char DEGREE_SYMBOL = (char)223;
const unsigned long LCD_INTERVAL_MS = 250;

// ---- Serial commands ----
const byte CMD_BUF_SIZE = 24;
const unsigned long CMD_IDLE_MS = 200;        // silence that ends a command without Enter


// ============================================================
// Program state
// ============================================================

enum Mode { MODE_JOYSTICK, MODE_ESP };
Mode mode = MODE_JOYSTICK;

enum Task { TASK_IDLE, TASK_DRIVE, TASK_TURN };
Task task = TASK_IDLE;

// ---- Encoders (changed in the interrupts) ----
volatile unsigned long pulseCountL = 0;
volatile unsigned long pulseCountR = 0;
volatile unsigned long lastPulseTimeL = 0;
volatile unsigned long lastPulseTimeR = 0;

// ---- Mode button (changed in the interrupt) ----
volatile bool modeButtonPressed = false;
volatile unsigned long lastButtonTime = 0;

// ---- Joystick ----
int joyCenterX = 512;
int joyCenterY = 512;
int joyRawX = 0;
int joyRawY = 0;
unsigned long lastJoyTime = 0;

// ---- Compass ----
bool  compassOk = false;
float compassOffset = 0;                      // added to every raw reading

// ---- Speed ----
int speedPercent = SPEED_DEFAULT_PERCENT;

// ---- Serial command ----
char cmdBuf[CMD_BUF_SIZE];
byte cmdLen = 0;
unsigned long lastRxTime = 0;

// ---- LCD ----
char statusText[LCD_COLUMNS + 1] = "";       // bottom row in ESP mode
char espIpText[LCD_COLUMNS + 1] = "";        // "IP:..." from the ESP, kept for mode switches
unsigned long lastLcdTime = 0;

// ---- Drive ----
bool  driveForwards = true;
long  targetPulses = 0;
long  slowdownPulses = 0;
long  stopEarlyPulses = 0;
int   driveBasePwm = 0;
bool  driveSettling = false;
unsigned long driveStartTime = 0;
unsigned long driveSettleStart = 0;
unsigned long lastDriveTime = 0;
unsigned long lastProgressTime = 0;
unsigned long lastAvgPulses = 0;

// ---- Turn ----
enum TurnState { TURNING, SETTLING, NUDGING };
TurnState turnState = TURNING;
int   targetHeading = 0;                      // absolute end heading 0..359
bool  relativeTurn = false;                   // true: count the real rotation (Turn:)
float requestedTurn = 0;                      // asked amount, + = right, - = left
float turnedSoFar = 0;                        // rotation counted from the compass
float lastTurnHeading = 0;
bool  turnRight = true;
bool  directionLocked = false;
bool  forceDirection = false;                 // ERROR handling: keep direction when trying the other way
int   turnMaxPwm = MAX_TURN_PWM;
int   turnPwmBoost = 0;                       // ERROR handling: extra power when trying harder
int   nudgePwm = NUDGE_PWM;
bool  nudgeRight = true;
float lastNudgeHeading = -1;
unsigned long stateStart = 0;
unsigned long turnStartTime = 0;
unsigned long lastTurnTime = 0;

// ---- Stuck turn ----
enum StuckLevel { STUCK_NONE, STUCK_TRY_HARDER, STUCK_OTHER_WAY };   // ERROR handling
StuckLevel stuckLevel = STUCK_NONE;           // ERROR handling
unsigned long stuckCheckTime = 0;             // ERROR handling
float stuckCheckHeading = 0;                  // ERROR handling


// ============================================================
// setup / loop
// ============================================================

void setup() {
  Serial.begin(SERIAL_BAUD);

  Wire.begin();
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);  // reset the I2C bus instead of freezing

  pinMode(MOTOR_L_DIR_PIN, OUTPUT);
  pinMode(MOTOR_R_DIR_PIN, OUTPUT);
  pinMode(MOTOR_L_PWM_PIN, OUTPUT);
  pinMode(MOTOR_R_PWM_PIN, OUTPUT);
  stopMotors();

  pinMode(ENCODER_L_PIN, INPUT);
  pinMode(ENCODER_R_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_L_PIN), encoderLeftISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_R_PIN), encoderRightISR, FALLING);

  pinMode(JOY_BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(JOY_BUTTON_PIN), modeButtonISR, FALLING);

  lcd.begin(LCD_COLUMNS, 4);

  calibrateJoystick();
  calibrateCompass();

  lcd.clear();
  Serial.println("Ready. Joystick mode. Press the joystick button to switch mode.");
}

void loop() {
  // Joystick button: switch between joystick and ESP mode
  if (modeButtonPressed) {
    modeButtonPressed = false;
    switchMode();
  }

  // Commands are always read, so the UART buffer never fills up
  if (readCommandLine()) handleCommand();

  if (mode == MODE_JOYSTICK) {
    runJoystick();
  } else {
    if (task == TASK_DRIVE)     runDrive();
    else if (task == TASK_TURN) runTurn();
  }

  updateLcd();
}


// ============================================================
// Start-up calibration
// ============================================================

// The joystick is not touched at start-up: its resting value is the centre
void calibrateJoystick() {
  long sumX = 0, sumY = 0;
  for (byte i = 0; i < 16; i++) {
    sumX += analogRead(JOY_X_PIN);
    sumY += analogRead(JOY_Y_PIN);
    delay(2);
  }
  joyCenterX = sumX / 16;
  joyCenterY = sumY / 16;
}

// The car faces true North at start-up. offset = 360 - initial reading,
// so that from now on North reads 0, East 90, South 180 and West 270.
void calibrateCompass() {
  lcdLine(0, "Face the car NORTH");
  lcdLine(1, "Calibrating in 3 s");
  lcdLine(2, "");
  lcdLine(3, "Do not touch!");
  delay(3000);

  // Average several readings with sin/cos, so readings around 0/360
  // (e.g. 359 and 1) average to 0 and not to 180
  float sumSin = 0, sumCos = 0;
  byte goodReadings = 0;
  for (byte i = 0; i < CALIBRATION_SAMPLES; i++) {
    int tenths = readBearing16bit();
    if (tenths >= 0) {
      float rad = (tenths / 10.0) * DEG_TO_RAD;
      sumSin += sin(rad);
      sumCos += cos(rad);
      goodReadings++;
    }
    delay(20);
  }

  lcd.clear();
  if (goodReadings == 0) {
    compassOk = false;
    lcdLine(0, "Compass not found!");
    lcdLine(1, "Turns will not work");
    Serial.println("Compass not found - turns will not work.");
    delay(2000);
    return;
  }

  float initialValue = atan2(sumSin, sumCos) * RAD_TO_DEG;
  if (initialValue < 0) initialValue += 360.0;

  compassOffset = 360.0 - initialValue;
  compassOk = true;

  lcdLine(0, "Compass calibrated");
  lcd.setCursor(0, 1);
  lcd.print("Initial: ");
  lcd.print(initialValue, 1);
  lcd.setCursor(0, 2);
  lcd.print("Offset:  ");
  lcd.print(compassOffset, 1);

  Serial.print("Compass initial value: ");
  Serial.print(initialValue, 1);
  Serial.print(" deg, offset: ");
  Serial.print(compassOffset, 1);
  Serial.println(" deg");
  delay(1500);
}


// ============================================================
// Mode switching
// ============================================================

void switchMode() {
  stopMotors();
  task = TASK_IDLE;
  resetCounts();                              // each mode starts counting from 0

  if (mode == MODE_JOYSTICK) {
    mode = MODE_ESP;
    setStatus(espIpText[0] ? espIpText : "Waiting for command");
    Serial.println("Mode: ESP");
  } else {
    mode = MODE_JOYSTICK;
    Serial.println("Mode: JOYSTICK");
  }

  lcd.clear();
  lastLcdTime = 0;                            // redraw the LCD at once
}


// ============================================================
// JOYSTICK mode
// ============================================================

// Speed and direction follow how far the stick is pushed.
// Y = forward/back speed, X = steering. Pushing only sideways
// spins the car on the spot.
void runJoystick() {
  unsigned long now = millis();
  if (now - lastJoyTime < JOY_INTERVAL_MS) return;
  lastJoyTime = now;

  joyRawX = analogRead(JOY_X_PIN);
  joyRawY = analogRead(JOY_Y_PIN);

  int x = joyRawX - joyCenterX;               // about -512 ... +512
  int y = joyRawY - joyCenterY;
  if (JOY_INVERT_X) x = -x;
  if (JOY_INVERT_Y) y = -y;

  int forwardPwm = joystickToPwm(y);
  int steerPwm   = joystickToPwm(x);

  // Differential drive: steering right speeds up the left wheel
  int leftPwm  = constrain(forwardPwm + steerPwm, -255, 255);
  int rightPwm = constrain(forwardPwm - steerPwm, -255, 255);

  setWheels(leftPwm, rightPwm);
}

// Converts one joystick axis (-512..512 around the centre) to -255..255
int joystickToPwm(int axis) {
  if (abs(axis) < JOY_DEADZONE) return 0;

  int sign = (axis > 0) ? 1 : -1;
  long amount = abs(axis) - JOY_DEADZONE;     // 0 at the edge of the dead zone
  long range = 512 - JOY_DEADZONE;
  int pwm = JOY_MIN_PWM + (int)((255L - JOY_MIN_PWM) * amount / range);
  return sign * constrain(pwm, 0, 255);
}


// ============================================================
// Serial commands from the ESP (or the Serial Monitor)
// ============================================================

// Collects characters without blocking. A line ends on Enter or after
// 200 ms of silence (so "No line ending" also works).
bool readCommandLine() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    lastRxTime = millis();

    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        cmdLen = 0;
        return true;
      }
    } else if (cmdLen < CMD_BUF_SIZE - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }

  if (cmdLen > 0 && millis() - lastRxTime >= CMD_IDLE_MS) {
    cmdBuf[cmdLen] = '\0';
    cmdLen = 0;
    return true;
  }
  return false;
}

// True if 's' starts with 'prefix' (prefix in lowercase, 's' any case)
bool hasPrefix(const char* s, const char* prefix) {
  while (*prefix) {
    if (tolower((unsigned char)*s) != *prefix) return false;
    s++;
    prefix++;
  }
  return true;
}

// Text -> whole number. False if the text is not purely a number.
bool parseNumber(const char* s, long &value) {
  char* end;
  long v = strtol(s, &end, 10);
  while (*end == ' ') end++;
  if (end == s || *end != '\0') return false;
  value = v;
  return true;
}

void handleCommand() {
  Serial.print("Received: ");
  Serial.println(cmdBuf);

  // Commands that work in both modes
  if (hasPrefix(cmdBuf, "speed:")) { handleSpeed(cmdBuf + 6); return; }
  if (hasPrefix(cmdBuf, "ip:")) {
    strncpy(espIpText, cmdBuf, LCD_COLUMNS);   // remember it, shown again after a mode switch
    espIpText[LCD_COLUMNS] = '\0';
    setStatus(espIpText);
    return;
  }

  // Driving commands only in ESP mode
  if (mode != MODE_ESP) {
    Serial.println("Ignored: car is in joystick mode");
    return;
  }

  if      (hasPrefix(cmdBuf, "move:")) handleMove(cmdBuf + 5);
  else if (hasPrefix(cmdBuf, "turn:")) handleTurn(cmdBuf + 5);
  else if (hasPrefix(cmdBuf, "find:")) handleFind(cmdBuf + 5);
  else                                 rejectCommand("Unknown command");
}

// ---- Speed:<percent> ----
void handleSpeed(const char* arg) {
  long v;
  if (!parseNumber(arg, v) || v < SPEED_MIN_PERCENT || v > SPEED_MAX_PERCENT) {
    rejectCommand("Speed must be 30-100");
    return;
  }
  speedPercent = (int)v;
  setStatus(cmdBuf);
  Serial.print("Speed set to ");
  Serial.print(speedPercent);
  Serial.println(" %");
}

// ---- Move:<cm> ----
void handleMove(const char* arg) {
  long cm;
  if (!parseNumber(arg, cm) || cm == 0 || cm < -MAX_DRIVE_CM || cm > MAX_DRIVE_CM) {
    rejectCommand("Move must be -50..50");
    return;
  }
  setStatus(cmdBuf);
  startDrive((int)cm, speedPercent);
}

// ---- Turn:<deg> ----  relative to the current heading
void handleTurn(const char* arg) {
  long deg;
  if (!parseNumber(arg, deg) || deg < -MAX_RELATIVE_TURN || deg > MAX_RELATIVE_TURN) {
    rejectCommand("Turn must be -360..360");
    return;
  }
  if (deg == 0) {
    setStatus("Turn:0 nothing to do");
    return;
  }
  if (!compassOk || readHeading() < 0) {
    rejectCommand("Compass not working");
    return;
  }
  setStatus(cmdBuf);
  startTurnBy((int)deg, speedPercent);
}

// ---- Find:<North|East|South|West> ----  turns the shortest way
void handleFind(const char* arg) {
  int heading;
  if      (hasPrefix(arg, "north")) heading = 0;
  else if (hasPrefix(arg, "east"))  heading = 90;
  else if (hasPrefix(arg, "south")) heading = 180;
  else if (hasPrefix(arg, "west"))  heading = 270;
  else {
    rejectCommand("Find: N/E/S/W only");
    return;
  }
  if (!compassOk || readHeading() < 0) {
    rejectCommand("Compass not working");
    return;
  }
  setStatus(cmdBuf);
  startTurnTo(heading, speedPercent);
}

void rejectCommand(const char* reason) {
  Serial.print("Rejected \"");
  Serial.print(cmdBuf);
  Serial.print("\": ");
  Serial.println(reason);
  setStatus(reason);
}


// ============================================================
// DRIVE: distance from the encoders, straight-line correction
// ============================================================

// Starts driving 'distanceCm' (negative = backwards) at 'speed' percent.
// The drive itself runs step by step in runDrive().
void startDrive(int distanceCm, int speed) {
  stopMotors();
  resetCounts();

  driveForwards = (distanceCm > 0);
  targetPulses  = (long)(abs(distanceCm) * PULSES_PER_CM);
  driveBasePwm  = speedToPwm(speed);

  // Short drives get a shorter slow-down zone and early stop
  slowdownPulses  = min(SLOWDOWN_PULSES,  targetPulses / 2);
  stopEarlyPulses = min(STOP_EARLY_PULSES, targetPulses / 4);

  driveSettling    = false;
  driveStartTime   = millis();
  lastDriveTime    = millis();
  lastProgressTime = millis();
  lastAvgPulses    = 0;
  task = TASK_DRIVE;

  Serial.print("Drive ");
  Serial.print(driveForwards ? "forwards " : "backwards ");
  Serial.print(abs(distanceCm));
  Serial.print(" cm at ");
  Serial.print(speed);
  Serial.println(" %");
}

void runDrive() {
  unsigned long now = millis();

  // Target reached: wait until the car has stopped coasting
  if (driveSettling) {
    if (now - driveSettleStart >= DRIVE_SETTLE_MS) finishDrive();
    return;
  }

  if (now - lastDriveTime < DRIVE_INTERVAL_MS) return;
  lastDriveTime = now;

  unsigned long l, r;
  readCounts(l, r);
  unsigned long avg = (l + r) / 2;

  // 1) Target reached? Stop a little early, the car coasts the rest.
  if ((long)avg + stopEarlyPulses >= targetPulses) {
    stopMotors();
    driveSettling = true;
    driveSettleStart = now;
    return;
  }

  // 2) Safety stop: the encoders are not counting
  if (avg > lastAvgPulses) {
    lastAvgPulses = avg;
    lastProgressTime = now;
  } else if (now - lastProgressTime > DRIVE_STALL_MS) {
    stopMotors();
    task = TASK_IDLE;
    setStatus("Stopped: no pulses");
    Serial.println("Drive stopped: no encoder pulses (check wheels/encoders)");
    return;
  }

  // 3) Base speed: soft start, then full speed, slow near the end
  long remaining = targetPulses - (long)avg;
  int base = (remaining < slowdownPulses) ? min(SLOW_PWM, driveBasePwm) : driveBasePwm;

  unsigned long sinceStart = now - driveStartTime;
  if (sinceStart < RAMP_TIME_MS) {
    int startPwm = min(START_PWM, driveBasePwm);
    int rampPwm = startPwm + (long)(driveBasePwm - startPwm) * sinceStart / RAMP_TIME_MS;
    base = min(base, rampPwm);
  }

  // 4) Keep straight: the wheel that is ahead gets less power
  long diff = (long)l - (long)r;              // > 0: left wheel is ahead
  int correction = constrain((int)(DRIVE_KP * diff), -MAX_CORRECTION, MAX_CORRECTION);

  int pwmL = constrain(base - correction, 0, 255);
  int pwmR = constrain(base + correction, 0, 255);
  if (driveForwards) setWheels(pwmL, pwmR);
  else               setWheels(-pwmL, -pwmR);
}

void finishDrive() {
  task = TASK_IDLE;

  unsigned long l, r;
  readCounts(l, r);
  float cm = ((l + r) / 2.0) / PULSES_PER_CM;

  appendStatus(" done");
  Serial.print("Drive finished. L pulses: ");
  Serial.print(l);
  Serial.print(", R pulses: ");
  Serial.print(r);
  Serial.print(", distance: ");
  Serial.print(cm, 1);
  Serial.println(" cm");
}


// ============================================================
// TURN: compass based
// ============================================================

// Relative turn: 'degrees' > 0 turns right (clockwise), < 0 left.
// The real rotation is added up from the compass, so a 270 or 360
// degree turn really goes all the way round in the asked direction.
void startTurnBy(int degrees, int speed) {
  float current = readHeading();
  relativeTurn    = true;
  requestedTurn   = degrees;
  turnedSoFar     = 0;
  lastTurnHeading = current;
  targetHeading   = normalizeHeading((int)round(current) + degrees);
  beginTurn(speed);

  Serial.print("Turn ");
  Serial.print(degrees > 0 ? "right " : "left ");
  Serial.print(abs(degrees));
  Serial.print(" deg, end heading ");
  Serial.println(targetHeading);
}

// Absolute turn to 'heading' (0 = N, 90 = E, ...) the shortest way
void startTurnTo(int heading, int speed) {
  relativeTurn  = false;
  targetHeading = normalizeHeading(heading);
  beginTurn(speed);

  Serial.print("Turn to heading ");
  Serial.println(targetHeading);
}

// Common start for both turn types
void beginTurn(int speed) {
  stopMotors();
  turnMaxPwm       = constrain(speedToPwm(speed), MIN_TURN_PWM, MAX_TURN_PWM);
  turnPwmBoost     = 0;                       // ERROR handling: normal power at the start
  forceDirection   = false;                   // ERROR handling: shortest way at the start
  stuckLevel       = STUCK_NONE;              // ERROR handling: not stuck yet
  nudgePwm         = NUDGE_PWM;
  lastNudgeHeading = -1;
  turnStartTime    = millis();
  lastTurnTime     = millis();
  task = TASK_TURN;
  enterTurnState(TURNING);
}

// One non-blocking step of the turn
void runTurn() {
  unsigned long now = millis();
  if (now - lastTurnTime < TURN_INTERVAL_MS) return;
  lastTurnTime = now;

  float current = readHeading();
  if (current < 0) {                          // safety: never spin blind
    stopMotors();
    task = TASK_IDLE;
    setStatus("Compass read failed");
    Serial.println("Turn stopped: compass read failed");
    return;
  }

  float error = remainingTurn(current);       // + = turn right, - = turn left
  float absError = fabs(error);

  if (now - turnStartTime > TURN_TIMEOUT_MS) {   // safety: a turn that never ends
    stopMotors();
    task = TASK_IDLE;
    setStatus("Turn timeout");
    Serial.println("Turn stopped: timeout");
    return;
  }

  switch (turnState) {

    case TURNING:
      if (absError <= COAST_ANGLE) {
        stopMotors();                         // coasting finishes the turn
        enterTurnState(SETTLING);
        break;
      }

      if (checkStuckTurn(now, current)) return;   // ERROR handling: gave up

      // Direction: the sign of the error. Near 180 deg compass noise could
      // flip the sign, so there the first chosen direction is kept.
      if (forceDirection) {
        // ERROR handling: trying the other way, keep that direction
      } else if (!directionLocked) {
        turnRight = (error > 0);
        directionLocked = true;
      } else if (absError < FLIP_GUARD_ANGLE) {
        turnRight = (error > 0);
      }

      spin(turnRight, turnPwm(absError));
      break;

    case SETTLING:
      stopMotors();
      if (now - stateStart < SETTLE_MS) break;

      // The car is still now, so the reading is reliable
      if (absError <= HEADING_TOLERANCE) {
        finishTurn(current, error);
      } else if (absError > BIG_ERROR) {
        enterTurnState(TURNING);
      } else {
        // Small error: short nudge. If the last nudge did nothing, push harder.
        if (lastNudgeHeading >= 0 && fabs(shortestAngle(current, lastNudgeHeading)) < 0.5) {
          nudgePwm = min(nudgePwm + NUDGE_PWM_STEP, MAX_NUDGE_PWM);
        }
        lastNudgeHeading = current;
        nudgeRight = (error > 0);
        enterTurnState(NUDGING);
      }
      break;

    case NUDGING:
      if (now - stateStart < NUDGE_MS) {
        spin(nudgeRight, nudgePwm);
      } else {
        stopMotors();
        enterTurnState(SETTLING);
      }
      break;
  }
}

// Turn speed: fast when far from the target, slower when close
int turnPwm(float absError) {
  float span = constrain(absError - COAST_ANGLE, 0, RAMP_ZONE);
  int pwm = MIN_TURN_PWM + (int)((turnMaxPwm - MIN_TURN_PWM) * span / RAMP_ZONE);
  return constrain(pwm + turnPwmBoost, 0, 255);   // ERROR handling: boost when trying harder
}

// How much is still to turn: + = right, - = left
float remainingTurn(float current) {
  if (relativeTurn) {
    // Between two control steps the car turns far less than 180 deg,
    // so the short-way difference is the real rotation
    turnedSoFar += shortestAngle(current, lastTurnHeading);
    lastTurnHeading = current;
    return requestedTurn - turnedSoFar;
  }
  return shortestAngle(targetHeading, current);
}

void enterTurnState(TurnState s) {
  turnState = s;
  stateStart = millis();
  if (s == TURNING) {
    directionLocked = false;
    stuckCheckTime = millis();                // ERROR handling: restart the stuck check
    stuckCheckHeading = readHeading();        // ERROR handling
  }
}

void finishTurn(float current, float error) {
  stopMotors();
  task = TASK_IDLE;
  relativeTurn = false;
  appendStatus(" done");

  Serial.print("Turn finished. Heading: ");
  Serial.print(current, 1);
  Serial.print(" deg, error: ");
  Serial.print(error, 1);
  Serial.println(" deg");
}

// ERROR handling: the car is told to turn but does not rotate (wheels
// stuck, car blocked). Checked once per second while turning:
//   1st time stuck -> try harder (more motor power)
//   2nd time stuck -> try the other way round
//   3rd time stuck -> stop trying
// Returns true if the turn was given up.
bool checkStuckTurn(unsigned long now, float current) {                 // ERROR handling
  if (now - stuckCheckTime < STUCK_CHECK_MS) return false;              // ERROR handling

  float rotated = fabs(shortestAngle(current, stuckCheckHeading));      // ERROR handling
  stuckCheckTime = now;                                                 // ERROR handling
  stuckCheckHeading = current;                                          // ERROR handling
  if (rotated >= STUCK_MIN_DEGREES) return false;                       // ERROR handling: moving, all good

  if (stuckLevel == STUCK_NONE) {                                       // ERROR handling
    stuckLevel = STUCK_TRY_HARDER;                                      // ERROR handling
    turnPwmBoost = HARDER_PWM_BOOST;                                    // ERROR handling: more power
    setStatus("ERR stuck:try harder");                                  // ERROR handling
    Serial.println("ERROR: turn stuck - trying harder");                // ERROR handling
    return false;                                                       // ERROR handling
  }

  if (stuckLevel == STUCK_TRY_HARDER) {                                 // ERROR handling
    stuckLevel = STUCK_OTHER_WAY;                                       // ERROR handling
    relativeTurn = false;                                               // ERROR handling: aim for the end heading
    forceDirection = true;                                              // ERROR handling
    turnRight = !turnRight;                                             // ERROR handling: the other way round
    setStatus("ERR stuck:other way");                                   // ERROR handling
    Serial.println("ERROR: turn still stuck - trying the other way");   // ERROR handling
    return false;                                                       // ERROR handling
  }

  stopMotors();                                                         // ERROR handling: stop trying
  task = TASK_IDLE;                                                     // ERROR handling
  setStatus("ERR stuck: gave up");                                      // ERROR handling
  Serial.println("ERROR: turn stuck - gave up");                        // ERROR handling
  return true;                                                          // ERROR handling
}

// Heading 0..359
int normalizeHeading(int deg) {
  return ((deg % 360) + 360) % 360;
}

// Signed shortest angle from 'current' to 'target', -180..+180.
// Positive = target is clockwise (turn right).
float shortestAngle(float target, float current) {
  float e = fmod(target - current, 360.0);
  if (e > 180)       e -= 360;
  else if (e < -180) e += 360;
  return e;
}


// ============================================================
// Motors
// ============================================================

// Speed percent (30..100) -> PWM (0..255)
int speedToPwm(int percent) {
  return (int)(255L * percent / 100);
}

// Signed PWM for each wheel: positive = forward, negative = backward
void setWheels(int leftPwm, int rightPwm) {
  digitalWrite(MOTOR_L_DIR_PIN, leftPwm  >= 0 ? MOTOR_FORWARD : MOTOR_BACKWARD);
  digitalWrite(MOTOR_R_DIR_PIN, rightPwm >= 0 ? MOTOR_FORWARD : MOTOR_BACKWARD);
  analogWrite(MOTOR_L_PWM_PIN, constrain(abs(leftPwm),  0, 255));
  analogWrite(MOTOR_R_PWM_PIN, constrain(abs(rightPwm), 0, 255));
}

// Spins the car on the spot: right = clockwise
void spin(bool right, int pwm) {
  if (INVERT_TURN) right = !right;
  if (right) setWheels(pwm, -pwm);            // left wheel forward, right wheel back
  else       setWheels(-pwm, pwm);
}

void stopMotors() {
  analogWrite(MOTOR_L_PWM_PIN, 0);
  analogWrite(MOTOR_R_PWM_PIN, 0);
}


// ============================================================
// Encoders (32-bit values are not read atomically on AVR)
// ============================================================

void readCounts(unsigned long &l, unsigned long &r) {
  noInterrupts();
  l = pulseCountL;
  r = pulseCountR;
  interrupts();
}

void resetCounts() {
  noInterrupts();
  pulseCountL = 0;
  pulseCountR = 0;
  interrupts();
}


// ============================================================
// Compass
// ============================================================

// Calibrated heading 0.0 ... 359.9 (North = 0), or -1 on failure
float readHeading() {
  int tenths = readBearing16bit();
  if (tenths < 0) return -1;
  return fmod(tenths / 10.0 + compassOffset, 360.0);
}

// Raw heading in tenths of a degree (0-3599), tried a few times. -1 on failure.
int readBearing16bit() {
  for (byte attempt = 0; attempt < COMPASS_READ_TRIES; attempt++) {
    int value = readBearingOnce();
    if (value >= 0) return value;
    Wire.clearWireTimeoutFlag();
    delay(2);
  }
  return -1;
}

int readBearingOnce() {
  Wire.beginTransmission(CMPS14_ADDRESS);
  Wire.write(BEARING_16BIT_REG);
  if (Wire.endTransmission() != 0) return -1;

  Wire.requestFrom((uint8_t)CMPS14_ADDRESS, (uint8_t)2);
  if (Wire.available() < 2) return -1;

  unsigned int high = Wire.read();
  unsigned int low  = Wire.read();
  unsigned int value = (high << 8) | low;
  if (value > 3599) return -1;                // not a real bearing
  return (int)value;
}

// 8-point compass direction for a heading
const char* directionName(float heading) {
  static const char* names[] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
  int index = (int)((heading + 22.5) / 45.0) % 8;
  return names[index];
}


// ============================================================
// LCD (20 x 4)
//   row 0: mode, compass degree and direction (+ speed in ESP mode)
//   row 1: pulse counts of both wheels
//   row 2: distance of both wheels in cm
//   row 3: joystick X/Y (joystick mode) or latest command / error (ESP)
// ============================================================

void updateLcd() {
  unsigned long now = millis();
  if (now - lastLcdTime < LCD_INTERVAL_MS) return;
  lastLcdTime = now;

  char line[LCD_COLUMNS + 1];
  char num1[10], num2[10];

  // Row 0: mode + compass
  float heading = compassOk ? readHeading() : -1;
  const char* modeName = (mode == MODE_ESP) ? "ESP" : "JOY";
  if (heading >= 0) {
    dtostrf(heading, 5, 1, num1);
    snprintf(line, sizeof(line), "%s %s%c %s", modeName, num1, DEGREE_SYMBOL, directionName(heading));
  } else {
    snprintf(line, sizeof(line), "%s Compass error", modeName);
  }
  if (mode == MODE_ESP) {
    char speedText[8];
    snprintf(speedText, sizeof(speedText), " S%d%%", speedPercent);
    strncat(line, speedText, sizeof(line) - strlen(line) - 1);
  }
  lcdLine(0, line);

  // Row 1 + 2: encoders
  unsigned long l, r;
  readCounts(l, r);
  snprintf(line, sizeof(line), "P L:%lu R:%lu", l, r);
  lcdLine(1, line);

  dtostrf(l / PULSES_PER_CM, 1, 1, num1);
  dtostrf(r / PULSES_PER_CM, 1, 1, num2);
  snprintf(line, sizeof(line), "cm L:%s R:%s", num1, num2);
  lcdLine(2, line);

  // Row 3: joystick values or the latest ESP command / error
  if (mode == MODE_JOYSTICK) {
    snprintf(line, sizeof(line), "X:%4d  Y:%4d", joyRawX, joyRawY);
    lcdLine(3, line);
  } else {
    lcdLine(3, statusText);
  }
}

// Text for the bottom row in ESP mode (cut to 20 characters)
void setStatus(const char* text) {
  strncpy(statusText, text, LCD_COLUMNS);
  statusText[LCD_COLUMNS] = '\0';
}

void appendStatus(const char* text) {
  strncat(statusText, text, LCD_COLUMNS - strlen(statusText));
}

// Prints text on one row, cut or padded to exactly 20 characters
void lcdLine(byte row, const char* text) {
  lcd.setCursor(0, row);
  bool ended = false;
  for (byte i = 0; i < LCD_COLUMNS; i++) {
    if (!ended && text[i] == '\0') ended = true;
    lcd.print(ended ? ' ' : text[i]);
  }
}


// ============================================================
// Interrupts (kept short)
// ============================================================

void encoderLeftISR() {
  unsigned long t = micros();
  if (t - lastPulseTimeL > PULSE_DEBOUNCE_US) {
    pulseCountL++;
    lastPulseTimeL = t;
  }
}

void encoderRightISR() {
  unsigned long t = micros();
  if (t - lastPulseTimeR > PULSE_DEBOUNCE_US) {
    pulseCountR++;
    lastPulseTimeR = t;
  }
}

void modeButtonISR() {
  unsigned long t = millis();
  if (t - lastButtonTime > BUTTON_DEBOUNCE_MS) {
    modeButtonPressed = true;
    lastButtonTime = t;
  }
}
