/*
  Arduino Mega2560 1台で
  ・RDS3218 サーボモータ
  ・L298N + 42BYGH48 リニアステージ
  ・原点センサ1個
  を制御するスケッチ

  【原点復帰の仕様】
  1. 電源投入直後は原点未確定。
  2. 原点未確定中は、センサ側（奥側）への移動だけ許可。
  3. 遮光板がセンサへ入り、入力が CLEAR → BLOCKED に変化した瞬間を原点とする。
  4. 原点を検出した瞬間に停止し、現在位置を0ステップにする。
  5. 原点確定後は両方向へ移動可能。
  6. 原点側へ戻って再びセンサを遮光した場合も停止して位置を0に補正する。

  現在は反対側の移動範囲を未設定としているため、上限位置による停止は無効。
  後で MAX_TRAVEL_STEPS に値を入れ、RANGE_LIMIT_ENABLED を true に変更する。

  【方向】
  現在の設定では F 命令を「奥側・原点センサ側」としている。
  実機で逆なら HOME_DIRECTION を -1 に変更する。

  【配線】
  RDS3218信号 : D11
  L298N ENA    : D9
  L298N ENB    : D10
  L298N IN1-4  : D4, D5, D6, D7
  原点センサ出力: D22
*/

#include <Servo.h>

// ---------- サーボ ----------
Servo servoMotor;
const int SERVO_PIN = 11;
const int MIN_SERVO_ANGLE = 102;
const int CENTER_SERVO_ANGLE = 132;
const int MAX_SERVO_ANGLE = 162;
const int MIN_PULSE_US = 520;
const int MAX_PULSE_US = 1852;
int currentServoAngle = CENTER_SERVO_ANGLE;
int targetServoAngle = CENTER_SERVO_ANGLE;
unsigned long lastServoStepMs = 0;
const unsigned long SERVO_STEP_INTERVAL_MS = 30;

// ---------- L298N ----------
const int ENA = 9;
const int ENB = 10;
const int IN1 = 4;
const int IN2 = 5;
const int IN3 = 6;
const int IN4 = 7;

// ---------- 原点センサ ----------
const int HOME_SENSOR_PIN = 22;

// この実機では、遮光板がセンサに入ったときHIGH、抜けたときLOWになる。
// そのためHIGHを「遮光中」として判定する。
const int SENSOR_BLOCKED_LEVEL = HIGH;

// -1 = B命令が原点側、1 = F命令が原点側
const int HOME_DIRECTION = 1;  // 1:F命令が原点側、-1:B命令が原点側

// 原点と反対側の絶対可動限界。
const bool RANGE_LIMIT_ENABLED = true;
const long MAX_TRAVEL_STEPS = 4000;

bool originEstablished = false;

// センサのチャタリング対策
bool stableHomeBlocked = false;
bool lastRawHomeBlocked = false;
bool previousHomeBlocked = false;
unsigned long homeSensorChangedAtMs = 0;
const unsigned long HOME_SENSOR_DEBOUNCE_MS = 20;

long currentPositionSteps = 0;
unsigned long lastPositionReportMs = 0;
const unsigned long POSITION_REPORT_INTERVAL_MS = 100;
bool targetedMoveActive = false;
long targetedStepsRemaining = 0;

// ---------- ステッピングモータ ----------
int linearDirection = 0;  // 1:F、-1:B、0:停止
int stepIndex = 0;
unsigned long lastStepUs = 0;
unsigned long stepIntervalUs = 4000;

const byte STEP_SEQUENCE[4][4] = {
  {HIGH, LOW,  HIGH, LOW },
  {LOW,  HIGH, HIGH, LOW },
  {LOW,  HIGH, LOW,  HIGH},
  {HIGH, LOW,  LOW,  HIGH}
};

const long BAUD_RATE = 9600;

void setup() {
  Serial.begin(BAUD_RATE);
  Serial.setTimeout(30);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(HOME_SENSOR_PIN, INPUT_PULLUP);

  bool initialHomeBlocked = readHomeSensorRaw();
  stableHomeBlocked = initialHomeBlocked;
  lastRawHomeBlocked = initialHomeBlocked;
  previousHomeBlocked = initialHomeBlocked;
  homeSensorChangedAtMs = millis();

  stopLinearMotor();

  servoMotor.attach(SERVO_PIN, MIN_PULSE_US, MAX_PULSE_US);
  writeServoAngle(CENTER_SERVO_ANGLE);

  Serial.println("READY");

  // 電源投入時点ですでに遮光中なら、その位置を原点として安全に停止する。
  if (previousHomeBlocked) {
    originEstablished = true;
    currentPositionSteps = 0;
    Serial.println("ORIGIN:SET");
    Serial.println("POSITION:0");
    Serial.println("SENSOR:HOME=BLOCKED");
    Serial.println("WARNING:HOME_SENSOR_BLOCKED_AT_START");
  } else {
    Serial.println("ORIGIN:NOT_SET");
    Serial.println("SENSOR:HOME=CLEAR");
  }
}

void loop() {
  updateHomeSensorState();
  checkHomeSensor();
  receiveCommand();
  updateServoMotor();
  updateLinearMotor();
}

void receiveCommand() {
  if (Serial.available() <= 0) return;

  String command = Serial.readStringUntil('\n');
  command.trim();
  if (command.length() == 0) return;

  if (command.charAt(0) == 'A') {
    processServoAngle(command.substring(1).toInt());
    return;
  }

  if (command == "F") {
    requestLinearMove(1);
    return;
  }

  if (command == "B") {
    requestLinearMove(-1);
    return;
  }

  if (command == "S") {
    stopWithMessage("LINEAR:STOP");
    return;
  }

  if (command == "H") {
    reportHomingState();
    return;
  }

  if (command.charAt(0) == 'M') {
    String stepText = command.substring(1);
    bool valid = stepText.length() > 0;
    unsigned int digitStart = 0;
    if (valid && (stepText.charAt(0) == '+' || stepText.charAt(0) == '-')) {
      digitStart = 1;
    }
    if (digitStart >= stepText.length()) valid = false;
    for (unsigned int i = digitStart; valid && i < stepText.length(); i++) {
      if (!isDigit(stepText.charAt(i))) valid = false;
    }

    long relativeSteps = stepText.toInt();
    if (!valid || relativeSteps == 0) {
      Serial.println("ERROR:INVALID_STEP_MOVE");
    } else {
      requestTargetedMove(relativeSteps);
    }
    return;
  }

  if (command.charAt(0) == 'V') {
    long interval = command.substring(1).toInt();
    if (interval >= 1000 && interval <= 10000) {
      stepIntervalUs = (unsigned long)interval;
      Serial.print("LINEAR:INTERVAL=");
      Serial.println(stepIntervalUs);
    } else {
      Serial.println("ERROR:INVALID_INTERVAL");
    }
    return;
  }

  bool numeric = true;
  for (unsigned int i = 0; i < command.length(); i++) {
    if (!isDigit(command.charAt(i))) {
      numeric = false;
      break;
    }
  }

  if (numeric) {
    processServoAngle(command.toInt());
    return;
  }

  Serial.print("ERROR:UNKNOWN_COMMAND:");
  Serial.println(command);
}

void requestLinearMove(int requestedDirection) {
  targetedMoveActive = false;
  targetedStepsRemaining = 0;
  bool homeBlocked = stableHomeBlocked;

  // 原点未確定中も手動のF/B移動は許可する。
  // 指定ステップ移動はrequestTargetedMove側で引き続き禁止する。

  // 遮光板が入っている間だけ、原点側への移動を禁止する。
  // 遮光板が抜けてCLEARになれば、原点確定後は再び両方向へ移動できる。
  if (originEstablished && homeBlocked && requestedDirection == HOME_DIRECTION) {
    currentPositionSteps = 0;
    stopLinearMotor();
    linearDirection = 0;
    Serial.println("MOVE_DENIED:HOME_LIMIT");
    return;
  }

  // 後で有効化する反対側のソフトリミット。
  if (originEstablished && RANGE_LIMIT_ENABLED &&
      requestedDirection == -HOME_DIRECTION &&
      currentPositionSteps >= MAX_TRAVEL_STEPS) {
    stopLinearMotor();
    linearDirection = 0;
    Serial.println("MOVE_DENIED:RANGE_LIMIT");
    return;
  }

  linearDirection = requestedDirection;
  enableLinearMotor();
  Serial.println(requestedDirection > 0 ? "LINEAR:FORWARD" : "LINEAR:BACKWARD");
}

void requestTargetedMove(long relativeSteps) {
  if (!originEstablished) {
    Serial.println("MOVE_DENIED:ORIGIN_NOT_SET");
    return;
  }

  int requestedDirection = relativeSteps > 0 ? -HOME_DIRECTION : HOME_DIRECTION;
  long requestedSteps = relativeSteps > 0 ? relativeSteps : -relativeSteps;

  // 原点から離れる方向は、4000 stepまでの残量を超えて移動しない。
  if (relativeSteps > 0 && RANGE_LIMIT_ENABLED) {
    long availableSteps = MAX_TRAVEL_STEPS - currentPositionSteps;
    if (availableSteps <= 0) {
      Serial.println("MOVE_DENIED:RANGE_LIMIT");
      return;
    }
    if (requestedSteps > availableSteps) {
      requestedSteps = availableSteps;
    }
  }

  // 原点方向は、現在位置を超えて移動しない。
  if (relativeSteps < 0) {
    if (currentPositionSteps <= 0) {
      Serial.println("MOVE_DENIED:HOME_LIMIT");
      return;
    }
    if (requestedSteps > currentPositionSteps) {
      requestedSteps = currentPositionSteps;
    }
  }

  requestLinearMove(requestedDirection);
  if (linearDirection != requestedDirection) return;

  targetedStepsRemaining = requestedSteps;
  targetedMoveActive = true;
  Serial.print("TARGET_MOVE:STEPS=");
  Serial.println(relativeSteps > 0 ? requestedSteps : -requestedSteps);
}

void checkHomeSensor() {
  bool homeBlocked = stableHomeBlocked;

  // CLEAR → BLOCKED の瞬間は、移動方向に関係なく必ず即時停止する。
  // 初回なら原点確定、2回目以降なら原点位置を0へ再補正する。
  if (homeBlocked && !previousHomeBlocked) {
    linearDirection = 0;
    targetedMoveActive = false;
    targetedStepsRemaining = 0;
    stopLinearMotor();
    currentPositionSteps = 0;

    if (!originEstablished) {
      originEstablished = true;
      Serial.println("ORIGIN:SET");
    } else {
      Serial.println("HOME_LIMIT:STOP");
    }

    Serial.println("POSITION:0");
  }

  if (homeBlocked != previousHomeBlocked) {
    Serial.println(homeBlocked ? "SENSOR:HOME=BLOCKED" : "SENSOR:HOME=CLEAR");
    previousHomeBlocked = homeBlocked;
  }
}

void updateLinearMotor() {
  if (linearDirection == 0) return;

  // 念のため毎ループでも禁止方向と限界を確認。
  // 遮光中に原点側へ進もうとした場合は停止。
  // CLEARになった後は、この条件に入らないため両方向へ調整できる。
  if (originEstablished && linearDirection == HOME_DIRECTION && stableHomeBlocked) {
    currentPositionSteps = 0;
    stopWithMessage("HOME_LIMIT:STOP");
    return;
  }

  if (originEstablished && RANGE_LIMIT_ENABLED &&
      linearDirection == -HOME_DIRECTION &&
      currentPositionSteps >= MAX_TRAVEL_STEPS) {
    currentPositionSteps = MAX_TRAVEL_STEPS;
    stopWithMessage("RANGE_LIMIT:STOP");
    return;
  }

  unsigned long now = micros();
  if (now - lastStepUs < stepIntervalUs) return;
  lastStepUs = now;

  if (linearDirection > 0) {
    stepIndex = (stepIndex + 1) % 4;
  } else {
    stepIndex--;
    if (stepIndex < 0) stepIndex = 3;
  }

  setLinearOutput(stepIndex);

  if (originEstablished) {
    // 原点から離れる方向をプラスとして数える。
    if (linearDirection == -HOME_DIRECTION) {
      currentPositionSteps++;
    } else if (currentPositionSteps > 0) {
      currentPositionSteps--;
    }

    unsigned long nowMs = millis();
    if (nowMs - lastPositionReportMs >= POSITION_REPORT_INTERVAL_MS) {
      lastPositionReportMs = nowMs;
      Serial.print("POSITION:");
      Serial.println(currentPositionSteps);
    }

    if (targetedMoveActive) {
      targetedStepsRemaining--;
      if (targetedStepsRemaining <= 0) {
        stopWithMessage("MOVE_COMPLETE");
        Serial.print("POSITION:");
        Serial.println(currentPositionSteps);
      }
    }
  }
}

bool readHomeSensorRaw() {
  return digitalRead(HOME_SENSOR_PIN) == SENSOR_BLOCKED_LEVEL;
}

void updateHomeSensorState() {
  bool rawHomeBlocked = readHomeSensorRaw();
  unsigned long nowMs = millis();

  if (rawHomeBlocked != lastRawHomeBlocked) {
    lastRawHomeBlocked = rawHomeBlocked;
    homeSensorChangedAtMs = nowMs;
  }

  if (rawHomeBlocked != stableHomeBlocked &&
      nowMs - homeSensorChangedAtMs >= HOME_SENSOR_DEBOUNCE_MS) {
    stableHomeBlocked = rawHomeBlocked;
  }
}

bool isHomeSensorBlocked() {
  return stableHomeBlocked;
}

void reportHomingState() {
  Serial.println(originEstablished ? "ORIGIN:SET" : "ORIGIN:NOT_SET");
  Serial.print("POSITION:");
  Serial.println(currentPositionSteps);
  Serial.println(stableHomeBlocked ? "SENSOR:HOME=BLOCKED" : "SENSOR:HOME=CLEAR");
}

void stopWithMessage(const char *message) {
  linearDirection = 0;
  targetedMoveActive = false;
  targetedStepsRemaining = 0;
  stopLinearMotor();
  Serial.println(message);
}

void processServoAngle(int angle) {
  if (angle < MIN_SERVO_ANGLE || angle > MAX_SERVO_ANGLE) {
    Serial.print("ERROR:INVALID_SERVO_ANGLE:");
    Serial.println(angle);
    return;
  }
  targetServoAngle = angle;
  Serial.print("SERVO:TARGET=");
  Serial.println(targetServoAngle);
}

void updateServoMotor() {
  if (currentServoAngle == targetServoAngle) return;

  unsigned long nowMs = millis();
  if (nowMs - lastServoStepMs < SERVO_STEP_INTERVAL_MS) return;
  lastServoStepMs = nowMs;

  currentServoAngle += targetServoAngle > currentServoAngle ? 1 : -1;
  writeServoAngle(currentServoAngle);

  if (currentServoAngle == targetServoAngle) {
    Serial.print("SERVO:MOVE_COMPLETE=");
    Serial.println(currentServoAngle);
  }
}

void writeServoAngle(int angle) {
  angle = constrain(angle, MIN_SERVO_ANGLE, MAX_SERVO_ANGLE);
  currentServoAngle = angle;
  int pulseWidth = map(angle, 0, 180, MIN_PULSE_US, MAX_PULSE_US);
  servoMotor.writeMicroseconds(pulseWidth);

  // 起動時のみ詳細を通知し、ゆっくり移動中の通信量は増やさない。
  if (angle == CENTER_SERVO_ANGLE && millis() < 1000) {
    Serial.print("SERVO:ANGLE=");
    Serial.print(angle);
    Serial.print(",PULSE=");
    Serial.println(pulseWidth);
  }
}

void setLinearOutput(int index) {
  digitalWrite(IN1, STEP_SEQUENCE[index][0]);
  digitalWrite(IN2, STEP_SEQUENCE[index][1]);
  digitalWrite(IN3, STEP_SEQUENCE[index][2]);
  digitalWrite(IN4, STEP_SEQUENCE[index][3]);
}

void enableLinearMotor() {
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
}

void stopLinearMotor() {
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
