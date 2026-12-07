// MG996R 서보 2개 동시 제어 (Arduino Nano, 택트 스위치 또는 시리얼)
// 배기 스위치 또는 a = 절대각 180도(home), 흡기 스위치 또는 b = 절대각 0도, s = 정지
// 두 서보가 같은 속도로 동시에 움직이고, 동시에 멈춥니다.
// 시리얼 모니터: 115200 baud, 줄 끝 설정은 아무거나 상관없음
//
// 배선
//   서보1 주황(신호) -> D9
//   서보2 주황(신호) -> D10
//   배기 택트 스위치 -> D2와 GND 사이 (누르면 연결)
//   흡기 택트 스위치 -> D3와 GND 사이 (누르면 연결)
//   두 서보 빨강(+)  -> 외부 5~6V 전원 (서보 2개이므로 4A 이상 권장, Nano 5V 핀 사용 금지)
//   두 서보 갈색(GND)-> 외부 전원 GND + Nano GND (반드시 공통 접지)

#include <Arduino.h>
#include <Servo.h>

// ---------------- 설정 ----------------
const uint8_t NUM_SERVOS = 2;
const uint8_t SERVO_PINS[NUM_SERVOS] = {9, 10};
const uint8_t EXHAUST_BUTTON_PIN = 2;
const uint8_t INTAKE_BUTTON_PIN = 3;
const unsigned long DEBOUNCE_MS = 30;

// 서로 마주보게 장착해서 반대로 돌아야 하면 해당 서보를 true로
//   예) 양쪽 팔/바퀴처럼 대칭 장착 -> {false, true}
const bool REVERSED[NUM_SERVOS] = {false, false};

const int MIN_ANGLE = 0;
const int MAX_ANGLE = 180;
const int EXHAUST_ANGLE = MAX_ANGLE;
const int INTAKE_ANGLE = MIN_ANGLE;
const int HOME_ANGLE = EXHAUST_ANGLE;  // 전원 인가 시 배기 위치로 이동

// 1도 움직이는 간격(ms). 클수록 느리고 부드러움
//   15ms -> 180도 약 2.7초 / 30ms -> 약 5.4초
const unsigned long STEP_INTERVAL_MS = 20;

// MG996R 펄스 범위(us). 끝에서 "지지직" 소리가 나며 떨면
// 기구적 한계에 닿은 것이므로 600~2400 정도로 좁히세요.
const int PULSE_MIN_US = 500;
const int PULSE_MAX_US = 2500;
// --------------------------------------

Servo servos[NUM_SERVOS];

class TactSwitch {
 public:
  explicit TactSwitch(uint8_t pin) : pin(pin) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    lastReading = stableState = digitalRead(pin);
  }

  bool justPressed(unsigned long now) {
    int reading = digitalRead(pin);
    if (reading != lastReading) {
      lastReading = reading;
      changedAt = now;
    }
    if (reading != stableState && now - changedAt >= DEBOUNCE_MS) {
      stableState = reading;
      return stableState == LOW;
    }
    return false;
  }

 private:
  const uint8_t pin;
  int lastReading = HIGH;
  int stableState = HIGH;
  unsigned long changedAt = 0;
};

TactSwitch exhaustButton(EXHAUST_BUTTON_PIN);
TactSwitch intakeButton(INTAKE_BUTTON_PIN);

int currentAngle = HOME_ANGLE;
int targetAngle  = HOME_ANGLE;
bool moving = false;
unsigned long lastStepMs = 0;

int angleToUs(int angle) {
  return map(angle, MIN_ANGLE, MAX_ANGLE, PULSE_MIN_US, PULSE_MAX_US);
}

// 모든 서보를 같은 각도로 이동 (반전 설정된 서보는 반대 방향)
void writeAll(int angle) {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    int a = REVERSED[i] ? (MAX_ANGLE + MIN_ANGLE - angle) : angle;
    servos[i].writeMicroseconds(angleToUs(a));
  }
}

void startMove(int target) {
  targetAngle = target;
  if (currentAngle == targetAngle) {
    moving = false;
    Serial.print(F("이미 "));
    Serial.print(currentAngle);
    Serial.println(F("도 위치입니다."));
    return;
  }
  moving = true;
  lastStepMs = millis();
  Serial.print(target == EXHAUST_ANGLE ? F("배기") : F("흡기"));
  Serial.print(F(" 시작: "));
  Serial.print(currentAngle);
  Serial.print(F("도 -> "));
  Serial.print(targetAngle);
  Serial.println(F("도"));
}

void stopMove() {
  if (moving) {
    moving = false;
    targetAngle = currentAngle;
    Serial.print(F("정지: "));
    Serial.print(currentAngle);
    Serial.println(F("도에서 위치 유지"));
  } else {
    Serial.println(F("이미 정지 상태입니다."));
  }
}

void handleButtons() {
  unsigned long now = millis();
  bool exhaustPressed = exhaustButton.justPressed(now);
  bool intakePressed = intakeButton.justPressed(now);
  // 같은 시점에 두 눌림이 감지되면 기존 목표를 유지
  if (exhaustPressed != intakePressed) {
    startMove(exhaustPressed ? EXHAUST_ANGLE : INTAKE_ANGLE);
  }
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;

    switch (c) {
      case 'a': case 'A': startMove(EXHAUST_ANGLE); break;
      case 'b': case 'B': startMove(INTAKE_ANGLE); break;
      case 's': case 'S': stopMove(); break;
      default:
        Serial.print(F("알 수 없는 명령: "));
        Serial.println(c);
        Serial.println(F("a=배기 180도, b=흡기 0도, s=정지"));
        break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  exhaustButton.begin();
  intakeButton.begin();

  // 두 서보가 동시에 기동하면 순간 전류가 커서 리셋될 수 있으므로 시차를 둠
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(SERVO_PINS[i], PULSE_MIN_US, PULSE_MAX_US);
    int a = REVERSED[i] ? (MAX_ANGLE + MIN_ANGLE - HOME_ANGLE) : HOME_ANGLE;
    servos[i].writeMicroseconds(angleToUs(a));
    delay(400);
  }

  Serial.println(F("MG996R x2 준비 완료 (home = 배기 180도)"));
  Serial.println(F("a=배기 180도, b=흡기 0도, s=정지"));
}

void loop() {
  handleButtons();
  handleSerial();  // 이동 중에도 계속 명령 확인 -> s 즉시 반응

  if (moving && (millis() - lastStepMs >= STEP_INTERVAL_MS)) {
    lastStepMs += STEP_INTERVAL_MS;

    if (currentAngle < targetAngle)      currentAngle++;
    else if (currentAngle > targetAngle) currentAngle--;

    writeAll(currentAngle);

    if (currentAngle == targetAngle) {
      moving = false;
      Serial.print(F("완료: "));
      Serial.print(currentAngle);
      Serial.println(F("도"));
    }
  }
}
