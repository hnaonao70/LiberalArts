/* RAMPS 1.6 / Arduino Mega 2560 step and direction controller.
   Install AccelStepper (Mike McCauley) in Arduino IDE.
   Axis 0,1: CoreXY motors on E0/E1; axis 2: player 1 paddle on X; axis 3: player 2 paddle on Y.
   Host protocol: MOVE a_steps b_steps p1_steps p2_steps | HOME | STOP | STATUS
   Digital sticks: P1 LEFT/RIGHT = Z-MIN/Z-MAX (18/19),
                   P2 LEFT/RIGHT = Y-MAX/Y-MIN (15/14), pressed = LOW.
   No endstop switches are installed; endstop checks and HOME are disabled.
   Serial Monitor: 115200 baud, Newline. RX lines show host commands;
   JOY lines show digital stick input states (0 = pressed).
*/
#include <AccelStepper.h>

// ===== RAMPSのピン割り当て =====
// Protocol order is CoreXY A, CoreXY B, Player 1 paddle, Player 2 paddle.
// RAMPS 1.6 sockets: E0, E1, X, Y.
const uint8_t STEP_PINS[4] = {26, 36, 54, 60};
const uint8_t DIR_PINS[4]  = {28, 34, 55, 61};
const uint8_t EN_PINS[4]   = {24, 30, 38, 56};
// No endstop switches are connected. 255 means no endstop assigned.
const uint8_t MIN_PINS[4]  = {255, 255, 255, 255};
const uint8_t STICK_PINS[4] = {18, 19, 15, 14}; // P1 L/R, P2 L/R; Mega digital pins.

// ===== モーターと安全上限の設定 =====
// 速度と加速度はPCからLIMITS命令で上書きされます。起動直後の仮設定も安全な値にします。
long maxAbsSteps = 100000L; // Updated by the host LIMITS command.
float maxSpeed = 5000.0f;
float acceleration = 1500.0f;
const float HOME_SPEED = 350.0f;
const long HOME_TRAVEL_LIMIT = 100000L;

// 配列の順番は、PCがMOVE命令で送る A, B, P1, P2 と必ず揃えます。
// DRIVER形式はSTEPピンとDIRピンでステップドライバーを操作します。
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

// 255は「スイッチなし」を表します。現在は全軸エンドストップ未接続です。
bool minHit(uint8_t i) { return MIN_PINS[i] != 255 && digitalRead(MIN_PINS[i]) == LOW; }

// STOP命令を受けた軸は、今いるステップ位置を目標にして減速停止させます。
void stopAll() {
  for (uint8_t i = 0; i < 4; ++i) axes[i].moveTo(axes[i].currentPosition());
  homing = false;
  Serial.println(F("STOPPED"));
}
void beginHome() {
  // スイッチがない状態で原点を探すと機構端へ衝突するため、HOMEは拒否します。
  Serial.println(F("ERR HOME_UNAVAILABLE - no endstop switches are connected"));
  return;
}

// PCから届いた1行コマンドを解析します。MOVEの数字は配列順にA,B,P1,P2です。
void handleLine(char *line) {
  Serial.print(F("RX "));
  Serial.println(line); // Show the exact host command in the Arduino Serial Monitor.
  lastHostMs = millis();
  if (!strcmp(line, "PING")) { Serial.println(F("PONG")); return; }
  if (!strcmp(line, "STOP")) { stopAll(); return; }
  if (!strcmp(line, "HOME")) { hostTimedOut = false; beginHome(); return; }
  if (!strcmp(line, "STATUS")) {
    Serial.print(F("POS"));
    for (uint8_t i = 0; i < 4; ++i) { Serial.print(' '); Serial.print(axes[i].currentPosition()); }
    Serial.println(); return;
  }
  if (!strncmp(line, "LIMITS ", 7)) {
    // LIMITSは「最大速度 加速度 ステップ絶対上限」。異常値なら適用しません。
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
  // 4つの目標値を読み、範囲内か確認してからモーターへ設定します。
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
  // Arduino起動時に各モーター出力とスティック入力を初期化します。
  // RAMPSのENはLOWで有効、スティックはINPUT_PULLUPなので押下時LOWです。
  Serial.begin(115200);
  lastHostMs = millis();
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(EN_PINS[i], OUTPUT);
    digitalWrite(EN_PINS[i], LOW); // RAMPS drivers enable is active-low.
    if (MIN_PINS[i] != 255) pinMode(MIN_PINS[i], INPUT_PULLUP);
    axes[i].setMaxSpeed(maxSpeed);
    axes[i].setAcceleration(acceleration);
  }
  for (uint8_t i = 0; i < 4; ++i) pinMode(STICK_PINS[i], INPUT_PULLUP);
  Serial.println(F("READY RAMPS_HOCKEY"));
}
void loop() {
  // USBシリアルから改行まで受け取り、完成したコマンドだけ処理します。
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { lineBuf[lineLen] = '\0'; if (lineLen) handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = ch;
    else { lineLen = 0; Serial.println(F("ERR LINE_TOO_LONG")); }
  }
  // 50msごとにスティック4方向をPCへ送信します。1=解放、0=押下です。
  if (millis() - lastJoyMs >= 50UL) {
    lastJoyMs = millis();
    Serial.print(F("JOY "));
    for (uint8_t i = 0; i < 4; ++i) {
      if (i) Serial.print(' ');
      Serial.print(digitalRead(STICK_PINS[i]));
    }
    Serial.println();
  }
  bool movingNow = homing;
  for (uint8_t i = 0; i < 4; ++i) if (axes[i].distanceToGo() != 0) movingNow = true;
  // 移動中に1秒以上PCから何も届かない場合は、通信断として全軸を止めます。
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
  // 各モーターのrun()を頻繁に呼び、AccelStepperに次のステップ時刻を処理させます。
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
