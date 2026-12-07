// MG996R 서보 2개 동시 제어 (Arduino Nano, 택트 스위치 또는 시리얼)
// 전원 인가 및 배기(D2 또는 a): D11은 45도, D10은 90도
// 흡기(D3 또는 b): 두 서보 모두 0도로 이동. s = 현재 위치에서 정지
// 흡기 시 시계 방향으로 돌도록 장착하며, 두 서보는 동시에 목표 위치에 도달합니다.
// 시리얼 모니터: 115200 baud, 줄 끝 설정은 아무거나 상관없음
//
// 배선
//   서보1 주황(신호) -> D11
//   서보2 주황(신호) -> D10
//   배기 택트 스위치 -> D2와 GND 사이 (누르면 연결)
//   흡기 택트 스위치 -> D3와 GND 사이 (누르면 연결)
//   두 서보 빨강(+)  -> 외부 5~6V 전원 (서보 2개이므로 4A 이상 권장, Nano 5V 핀 사용 금지)
//   두 서보 갈색(GND)-> 외부 전원 GND + Nano GND (반드시 공통 접지)

#include <Arduino.h>
#include <Servo.h>

// ---------------- 설정 ----------------
struct ServoConfig {
  uint8_t pin;
  int exhaustAngle;
  bool reversed;  // 흡기 시 반시계 방향으로 도는 서보만 true로 설정
};

const ServoConfig SERVO_CONFIG[] = {
  {11, 45, false},
  {10, 90, false}
};
const uint8_t NUM_SERVOS = sizeof(SERVO_CONFIG) / sizeof(SERVO_CONFIG[0]);
const uint8_t EXHAUST_BUTTON_PIN = 2;
const uint8_t INTAKE_BUTTON_PIN = 3;
const unsigned long DEBOUNCE_MS = 30;

// 배기와 흡기 사이를 90단계로 나눠 20ms마다 D11은 0.5도, D10은 1도씩 이동
const int INTAKE_STEP = 0;
const int EXHAUST_STEP = 90;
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

int currentStep = EXHAUST_STEP;
int targetStep = EXHAUST_STEP;
unsigned long lastStepMs = 0;

// 0.1도 단위로 계산해 D11의 0.5도 간격도 펄스에 반영
int angleTenths(uint8_t i, int step) {
  return map(step, INTAKE_STEP, EXHAUST_STEP, 0, SERVO_CONFIG[i].exhaustAngle * 10);
}

void writeServo(uint8_t i, int step) {
  int angle = angleTenths(i, step);
  if (SERVO_CONFIG[i].reversed) angle = 1800 - angle;
  servos[i].writeMicroseconds(map(angle, 0, 1800, PULSE_MIN_US, PULSE_MAX_US));
}

void printAngles(int step) {
  // 서보 기동 순서는 D11, D10이고 시리얼 표시는 D10, D11이다.
  for (int i = NUM_SERVOS - 1; i >= 0; --i) {
    if (i != NUM_SERVOS - 1) Serial.print(F(", "));
    Serial.print('D');
    Serial.print(SERVO_CONFIG[i].pin);
    Serial.print('=');
    int angle = angleTenths(i, step);
    Serial.print(angle / 10);
    if (angle % 10) {
      Serial.print('.');
      Serial.print(angle % 10);
    }
    Serial.print(F("도"));
  }
}

void startMove(int target) {
  if (targetStep == target && currentStep != target) return;
  targetStep = target;
  if (currentStep == targetStep) {
    Serial.print(F("이미 "));
    printAngles(currentStep);
    Serial.println(F(" 위치입니다."));
    return;
  }
  lastStepMs = millis();
  Serial.print(target == EXHAUST_STEP ? F("배기") : F("흡기"));
  Serial.print(F(" 시작: "));
  printAngles(currentStep);
  Serial.print(F(" -> "));
  printAngles(targetStep);
  Serial.println();
}

void stopMove() {
  if (currentStep != targetStep) {
    targetStep = currentStep;
    Serial.print(F("정지: "));
    printAngles(currentStep);
    Serial.println(F(" 위치 유지"));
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
    startMove(exhaustPressed ? EXHAUST_STEP : INTAKE_STEP);
  }
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;

    switch (c) {
      case 'a': case 'A': startMove(EXHAUST_STEP); break;
      case 'b': case 'B': startMove(INTAKE_STEP); break;
      case 's': case 'S': stopMove(); break;
      default:
        Serial.print(F("알 수 없는 명령: "));
        Serial.println(c);
        Serial.println(F("a=배기, b=흡기, s=정지"));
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
    servos[i].attach(SERVO_CONFIG[i].pin, PULSE_MIN_US, PULSE_MAX_US);
    writeServo(i, EXHAUST_STEP);
    delay(400);
  }

  Serial.print(F("MG996R x2 준비 완료 (배기): "));
  printAngles(currentStep);
  Serial.println();
  Serial.println(F("a=배기, b=흡기, s=정지"));
}

void loop() {
  handleButtons();
  handleSerial();  // 이동 중에도 계속 명령 확인 -> s 즉시 반응

  if (currentStep != targetStep && (millis() - lastStepMs >= STEP_INTERVAL_MS)) {
    lastStepMs += STEP_INTERVAL_MS;

    currentStep += (currentStep < targetStep) ? 1 : -1;
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      writeServo(i, currentStep);
    }

    if (currentStep == targetStep) {
      Serial.print(F("완료: "));
      printAngles(currentStep);
      Serial.println();
    }
  }
}
