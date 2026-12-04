/* RAMPS 1.6 / Arduino Mega 2560 step and direction controller.
   Install AccelStepper (Mike McCauley) in Arduino IDE.
   Axis 0,1: CoreXY motors on E0/E1; axis 2: player 1 paddle on X; axis 3: player 2 paddle on Y.
   Host protocol: MOVE a_steps b_steps p1_steps p2_steps | HOME | STOP | STATUS
   Endstops are wired NO-to-ground and use INPUT_PULLUP (trigger reads LOW).
   Test motor direction and endstop polarity with motors mechanically disengaged first.
*/
#include <AccelStepper.h>

// Protocol order is CoreXY A, CoreXY B, Player 1 paddle, Player 2 paddle.
// RAMPS 1.6 sockets: E0, E1, X, Y.
const uint8_t STEP_PINS[4] = {26, 36, 54, 60};
const uint8_t DIR_PINS[4]  = {28, 34, 55, 61};
const uint8_t EN_PINS[4]   = {24, 30, 38, 56};
const uint8_t MIN_PINS[4]  = {3, 14, 18, 2}; // Core A/B, P1, P2 logical order; adjust to actual switch wiring.
const uint8_t JOY_PINS[2] = {64, 65}; // Mega A10/A11; spare RAMPS pins.
long maxAbsSteps = 100000L; // Updated by the host LIMITS command.
float maxSpeed = 5000.0f;
float acceleration = 1500.0f;
const float HOME_SPEED = 350.0f;
const long HOME_TRAVEL_LIMIT = 100000L;

AccelStepper axes[4] = {
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[0], DIR_PINS[0]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[1], DIR_PINS[1]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[2], DIR_PINS[2]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[3], DIR_PINS[3])
};
char lineBuf[96];
uint8_t lineLen = 0;
bool homing = false;
bool homeActive[4] = {false, false, false, false};
long homeStart[4] = {0, 0, 0, 0};
bool moveWasActive = false;
unsigned long lastHostMs = 0;
bool hostTimedOut = false;
unsigned long lastJoyMs = 0;

bool minHit(uint8_t i) { return digitalRead(MIN_PINS[i]) == LOW; }
void stopAll() {
  for (uint8_t i = 0; i < 4; ++i) axes[i].moveTo(axes[i].currentPosition());
  homing = false;
  Serial.println(F("STOPPED"));
}
void beginHome() {
  homing = true;
  moveWasActive = false;
  for (uint8_t i = 0; i < 4; ++i) {
    homeStart[i] = axes[i].currentPosition();
    homeActive[i] = !minHit(i);
    if (homeActive[i]) axes[i].setSpeed(-HOME_SPEED);
    else axes[i].setCurrentPosition(0);
  }
  Serial.println(F("HOMING"));
}
void handleLine(char *line) {
  lastHostMs = millis();
  if (!strcmp(line, "PING")) return;
  if (!strcmp(line, "STOP")) { stopAll(); return; }
  if (!strcmp(line, "HOME")) { hostTimedOut = false; beginHome(); return; }
  if (!strcmp(line, "STATUS")) {
    Serial.print(F("POS"));
    for (uint8_t i = 0; i < 4; ++i) { Serial.print(' '); Serial.print(axes[i].currentPosition()); }
    Serial.println(); return;
  }
  if (!strncmp(line, "LIMITS ", 7)) {
    long speed, accel, limit;
    if (sscanf(line + 7, "%ld %ld %ld", &speed, &accel, &limit) != 3 ||
        speed < 100 || speed > 10000 || accel < 100 || accel > 20000 || limit < 1000 || limit > 500000) {
      Serial.println(F("ERR LIMITS")); return;
    }
    maxSpeed = (float)speed;
    acceleration = (float)accel;
    maxAbsSteps = limit;
    for (uint8_t i = 0; i < 4; ++i) { axes[i].setMaxSpeed(maxSpeed); axes[i].setAcceleration(acceleration); }
    Serial.println(F("LIMITS_OK")); return;
  }
  long target[4];
  char *p = line;
  if (strncmp(p, "MOVE ", 5) != 0) { Serial.println(F("ERR COMMAND")); return; }
  p += 5;
  for (uint8_t i = 0; i < 4; ++i) {
    char *end;
    target[i] = strtol(p, &end, 10);
    if (end == p || (i < 3 && *end != ' ')) { Serial.println(F("ERR FORMAT")); return; }
    p = end;
    while (*p == ' ') ++p;
    if (target[i] < -maxAbsSteps || target[i] > maxAbsSteps) { Serial.println(F("ERR LIMIT")); return; }
  }
  if (*p != '\0' || homing) { Serial.println(F("ERR BUSY_OR_FORMAT")); return; }
  hostTimedOut = false;
  for (uint8_t i = 0; i < 4; ++i) {
    axes[i].setMaxSpeed(maxSpeed);
    axes[i].setAcceleration(acceleration);
    axes[i].moveTo(target[i]);
  }
  moveWasActive = true;
}
void setup() {
  Serial.begin(115200);
  lastHostMs = millis();
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(EN_PINS[i], OUTPUT);
    digitalWrite(EN_PINS[i], LOW); // RAMPS drivers enable is active-low.
    pinMode(MIN_PINS[i], INPUT_PULLUP);
    axes[i].setMaxSpeed(maxSpeed);
    axes[i].setAcceleration(acceleration);
  }
  pinMode(JOY_PINS[0], INPUT);
  pinMode(JOY_PINS[1], INPUT);
  Serial.println(F("READY RAMPS_HOCKEY"));
}
void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { lineBuf[lineLen] = '\0'; if (lineLen) handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = ch;
    else { lineLen = 0; Serial.println(F("ERR LINE_TOO_LONG")); }
  }
  if (millis() - lastJoyMs >= 50UL) {
    lastJoyMs = millis();
    Serial.print(F("JOY "));
    Serial.print(analogRead(JOY_PINS[0]));
    Serial.print(' ');
    Serial.println(analogRead(JOY_PINS[1]));
  }
  bool movingNow = homing;
  for (uint8_t i = 0; i < 4; ++i) if (axes[i].distanceToGo() != 0) movingNow = true;
  if (movingNow && !hostTimedOut && millis() - lastHostMs > 1000UL) {
    for (uint8_t i = 0; i < 4; ++i) axes[i].moveTo(axes[i].currentPosition());
    homing = false;
    for (uint8_t i = 0; i < 4; ++i) homeActive[i] = false;
    moveWasActive = false;
    hostTimedOut = true;
    Serial.println(F("ERR COMM_TIMEOUT"));
  }
  if (homing) {
    bool any = false;
    for (uint8_t i = 0; i < 4; ++i) {
      if (!homeActive[i]) continue;
      if (minHit(i)) {
        homeActive[i] = false;
        axes[i].setCurrentPosition(0);
      } else if (labs(axes[i].currentPosition() - homeStart[i]) >= HOME_TRAVEL_LIMIT) {
        homeActive[i] = false;
        homing = false;
        Serial.println(F("ERR HOME_TRAVEL_LIMIT"));
      } else {
        axes[i].runSpeed();
        any = true;
      }
    }
    bool remaining = false;
    for (uint8_t i = 0; i < 4; ++i) if (homeActive[i]) remaining = true;
    if (!remaining && homing) { homing = false; Serial.println(F("HOMED")); }
    (void)any;
    return;
  }
  bool active = false;
  for (uint8_t i = 0; i < 4; ++i) {
    // Stop an axis if a min switch is reached while it moves in the negative direction.
    if (minHit(i) && axes[i].distanceToGo() < 0) {
      axes[i].setCurrentPosition(0);
      axes[i].moveTo(0);
      Serial.println(F("ERR ENDSTOP"));
    }
    axes[i].run();
    if (axes[i].distanceToGo() != 0) active = true;
  }
  if (moveWasActive && !active) { moveWasActive = false; Serial.println(F("DONE")); }
}
