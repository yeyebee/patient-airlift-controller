// Arduino Nano / MG996R 2개 / 에어 펌프 택트 접점 / 4핀 RGB 모듈
// D2 배기, D3 흡기: 다른 쪽은 GND. 대기 중 누르면 시작, 펌프 가동 중 누르면 정지.
// 초기화·서보 이동·안내 재생·펌프 클릭 처리 중에 누른 버튼은 버린다. 다음 조작은 새로 눌러야 한다.
// 배기·흡기 모두 펌프 시작 더블클릭 완료 후 60초가 지나면 정지 클릭을 보낸다.
// D4: 펌프 PCB 택트 신호, PCB GND는 Nano GND와 공통. 누를 때만 LOW, 평소에는 고임피던스.
// 직접 연결은 택트를 누르면 GND가 되고 해제 전압이 Nano 입력 범위인 저전압 접점용.
// D5=R, D6=G, D7=B. 기본 공통 음극(GND). 저항이 없는 모듈은 색상마다 직렬 저항 사용.
// 버튼 입력 표시: 꺼짐=처리 중, 파랑=시작 가능, 초록(배기)·빨강(흡기)=정지 가능.
// DFPlayer Mini: TX -> D8, RX <- 1kΩ <- D9, BUSY -> D12 (LOW=재생 중).
// DFPlayer VCC는 5V, GND는 Nano와 공통. 스피커는 SPK1과 SPK2 사이에 연결.
// microSD: /mp3/0001.mp3 = 동작을 시작합니다. /mp3/0002.mp3 = 동작을 종료합니다.
// 부팅·배기: D10 90도 후 detach, D11 45도 후 detach.
// 흡기: D10 90 -> 0도(시계) 후 detach, D11 45 -> 90도(반시계) 후 attach 유지.
// 흡기 후 배기를 시작할 때는 D10을 구동하기 전에 D11의 위치 유지를 해제한다.
// 시작: 서보 순차 이동 -> 시작 안내 -> 펌프 켜기.
// 운전 종료: D4 정지 클릭 1회 -> 접점 해제 즉시 종료 안내 요청 -> 대기. 서보는 마지막 설정을 유지한다.
// D4는 접점 출력만 담당한다. 모터의 가동 여부는 이 배선으로 읽을 수 없다.
// 서보는 외부 5~6V 전원으로 공급하고 Nano와 공통 접지.
// 시리얼 115200 baud: a/b는 D2/D3와 동일. s는 준비 중 취소, 대기 중에는 정지 클릭만 재전송.

#include <Arduino.h>
#include <Servo.h>
#include <SoftwareSerial.h>
#include <DFRobotDFPlayerMini.h>

const uint8_t EXHAUST_BUTTON_PIN = 2;
const uint8_t INTAKE_BUTTON_PIN = 3;
const uint8_t PUMP_BUTTON_PIN = 4;
const uint8_t RED_PIN = 5, GREEN_PIN = 6, BLUE_PIN = 7;
const bool RGB_COMMON_ANODE = false;  // 공통 양극(+5V) 모듈이면 true
const unsigned long DEBOUNCE_MS = 30;
const uint8_t DF_SERIAL_RX_PIN = 8, DF_SERIAL_TX_PIN = 9, DF_BUSY_PIN = 12;
const uint8_t DF_VOLUME = 30;  // 0~30
const uint8_t START_TRACK = 1, STOP_TRACK = 2;
const unsigned long DF_BUSY_STABLE_MS = 50;
const unsigned long SERVO_MS_PER_DEGREE = 6;  // 두 서보 공통: 60도에 약 0.36초 (MG996R 공칭 속도의 약 절반)
const unsigned long SERVO_SETTLE_MS = 1000;  // 마지막 목표각을 지시한 뒤 기다리는 안정 시간

// 펌프 PCB의 실제 클릭 인식 시간에 맞춰 조정
const unsigned long PUMP_START_PRESS_MS = 80;
const unsigned long PUMP_DOUBLE_GAP_MS = 100;  // 첫 해제부터 두 번째 누름까지
const unsigned long PUMP_COMMAND_GAP_MS = 2000;  // 별개 명령: 마지막 해제부터 다음 누름까지
const unsigned long PUMP_STOP_PRESS_MS = 160;
const uint8_t PUMP_RECOVERY_CLICKS = 2;  // 부팅 동기화와 대기 중 시리얼 s 전용
const unsigned long PUMP_RUN_TIMEOUT_MS = 60UL * 1000;

struct ServoConfig {
  uint8_t pin;
  int exhaustAngle;
  int intakeAngle;
  bool reversed;  // 장착 방향 보정이 필요하면 두 목표각을 모두 180도 기준으로 반전
};
enum ServoIndex : uint8_t { SERVO_D10, SERVO_D11, NUM_SERVOS };
const ServoConfig SERVO_CONFIG[NUM_SERVOS] = {
  {10,  90,  0, false},
  {11,  45, 90, false}
};
const ServoIndex MOVE_ORDER[NUM_SERVOS] = {SERVO_D10, SERVO_D11};
const int PULSE_MIN_US = 500;
const int PULSE_MAX_US = 2500;
Servo servos[NUM_SERVOS];

enum class Mode { Idle, Exhaust, Intake };
enum class Stage { BootSync, Homing, Idle, Positioning, StartVoice, RunPump, StopPump, StopVoice };
Stage stage = Stage::BootSync;
Mode mode = Mode::Idle;
Mode servoPosition = Mode::Exhaust;
uint8_t servoStep = NUM_SERVOS;  // NUM_SERVOS이면 순차 이동 완료
int lastServoAngle[NUM_SERVOS] = {-1, -1};  // 전원을 켠 직후에는 실제 축 각도를 알 수 없다.
unsigned long lastServoWriteMs = 0;  // 한 번에 한 서보만 이동한다.

class TactSwitch {
 public:
  explicit TactSwitch(uint8_t pin) : pin(pin) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    lastReading = digitalRead(pin);
    armed = lastReading == HIGH;
    changedAt = millis();
  }

  bool justPressed(unsigned long now, bool enabled) {
    int reading = digitalRead(pin);
    if (reading != lastReading) {
      lastReading = reading;
      changedAt = now;
    }
    // 잠긴 구간에 시작한 누름은 디바운스 도중 잠금이 풀리더라도 소비한다.
    if (!enabled && reading == LOW) armed = false;
    if (now - changedAt < DEBOUNCE_MS) return false;
    if (reading == HIGH) {
      armed = true;
      return false;
    }
    if (!armed) return false;
    armed = false;
    return true;
  }

 private:
  const uint8_t pin;
  int lastReading = HIGH;
  bool armed = false;
  unsigned long changedAt = 0;
};

TactSwitch exhaustButton(EXHAUST_BUTTON_PIN);
TactSwitch intakeButton(INTAKE_BUTTON_PIN);

// 시작 더블클릭에서만 짧은 간격을 사용한다. 정지와 재시작은 실제 D4 해제 시각을 기준으로 띄운다.
class PumpButton {
  enum Phase { OffCommandSent, FirstDown, DoubleGap, SecondDown, OnCommandSent, StopGap, StopDown };
  Phase phase = StopGap;
  unsigned long edgeMs = 0;
  uint8_t stopsRemaining = 0;

  void contact(bool pressed, Phase next) {
    // 출력 래치는 항상 LOW. INPUT에서는 내부 풀업도 꺼져 PCB가 접점 전압을 결정한다.
    pinMode(PUMP_BUTTON_PIN, pressed ? OUTPUT : INPUT);
    phase = next;
    edgeMs = millis();
  }

 public:
  void begin() {
    digitalWrite(PUMP_BUTTON_PIN, LOW);
    stopsRemaining = PUMP_RECOVERY_CLICKS;
    contact(false, StopGap);  // Nano만 재부팅되어 펌프가 이미 켜져 있는 경우에도 정지 명령을 보낸다.
  }

  void requestStop(uint8_t clicks) {
    if (stopsRemaining != 0) return;
    stopsRemaining = clicks;
    // 이미 누른 접점은 정상 길이로 해제한다. 첫 클릭 중이면 두 번째 시작 클릭은 생략한다.
    if (phase != FirstDown && phase != SecondDown) phase = StopGap;
  }

  bool stopCommandSent() const {
    return phase == OffCommandSent;
  }

  bool readyAfterStop(unsigned long now) const {
    return stopCommandSent() && now - edgeMs >= PUMP_COMMAND_GAP_MS;
  }

  bool startCommandSent() const {
    return phase == OnCommandSent;
  }

  bool runTimedOut(unsigned long now) const {
    return startCommandSent() && now - edgeMs >= PUMP_RUN_TIMEOUT_MS;
  }

  void update(bool runRequested, unsigned long now) {
    unsigned long elapsed = now - edgeMs;
    switch (phase) {
      case OffCommandSent:
        if (runRequested && elapsed >= PUMP_COMMAND_GAP_MS) contact(true, FirstDown);
        break;
      case FirstDown:
        if (elapsed >= PUMP_START_PRESS_MS) contact(false, stopsRemaining ? StopGap : DoubleGap);
        break;
      case DoubleGap:
        if (elapsed >= PUMP_DOUBLE_GAP_MS) contact(true, SecondDown);
        break;
      case SecondDown:
        if (elapsed >= PUMP_START_PRESS_MS) {
          contact(false, stopsRemaining ? StopGap : OnCommandSent);
          if (!stopsRemaining) Serial.println(F("펌프 시작 더블클릭 전송 / 버튼으로 정지 가능"));
        }
        break;
      case OnCommandSent:
        break;
      case StopGap:
        if (elapsed >= PUMP_COMMAND_GAP_MS) contact(true, StopDown);
        break;
      case StopDown:
        if (elapsed >= PUMP_STOP_PRESS_MS) {
          --stopsRemaining;
          // 마지막 해제와 동시에 음성 안내를 허용한다. 다음 D4 누름은 여전히 edgeMs 기준 2초 후다.
          contact(false, stopsRemaining ? StopGap : OffCommandSent);
          Serial.println(stopsRemaining ? F("D4 복구 클릭 전송 / 다음 클릭 대기") : F("D4 정지 클릭 전송 완료"));
        }
        break;
    }
  }
};

PumpButton pump;

SoftwareSerial dfSerial(DF_SERIAL_RX_PIN, DF_SERIAL_TX_PIN);
DFRobotDFPlayerMini dfPlayer;

class VoicePrompts {
  enum State { Idle, Queued, WaitForBusy, Playing, Complete, Failed };
  State state = Idle;
  uint8_t track = 0;
  bool initializing = true;
  unsigned long lastCommandMs = 0;
  unsigned long requestedMs = 0;
  bool rawBusy = false;
  bool stableBusy = false;
  unsigned long busyChangedMs = 0;

 public:
  void begin() {
    pinMode(DF_BUSY_PIN, INPUT);
    dfSerial.begin(9600);
    dfPlayer.begin(dfSerial, false, false);  // ACK나 리셋 응답 대기로 펌프 제어를 지연시키지 않는다.
    lastCommandMs = millis();
  }

  void request(uint8_t number) {
    track = number;
    state = Queued;
    requestedMs = millis();
  }

  void cancelUnsent() {
    if (state == Queued) state = Idle;
  }

  bool finished() const {
    return state == Idle || state == Complete || state == Failed;
  }

  bool confirmed() const {
    return state == Complete;
  }

  void update(unsigned long now) {
    const unsigned long elapsed = now - lastCommandMs;
    int event = dfPlayer.available() ? dfPlayer.readType() : -1;
    if (initializing) {
      // 전원 투입 시 카드 준비 알림을 기다린다. Nano만 재부팅된 경우에도 진행한다.
      if (event != DFPlayerCardOnline && elapsed < 5000) return;
      dfPlayer.volume(DF_VOLUME);
      initializing = false;
      lastCommandMs = millis();
      return;
    }

    if ((state == WaitForBusy || state == Playing) &&
        (event == DFPlayerError || event == DFPlayerCardRemoved)) {
      state = Failed;
      Serial.println(F("DFPlayer 오류: SD 파일 확인"));
      return;
    }
    bool busy = digitalRead(DF_BUSY_PIN) == LOW;
    if (busy != rawBusy) {
      rawBusy = busy;
      busyChangedMs = now;
    }
    if (now - busyChangedMs >= DF_BUSY_STABLE_MS) stableBusy = rawBusy;
    switch (state) {
      case Queued:
        if (!rawBusy && !stableBusy && elapsed >= 100) {
          dfPlayer.playMp3Folder(track);
          lastCommandMs = millis();
          state = WaitForBusy;
        }
        break;
      case WaitForBusy:
        if (stableBusy) {
          state = Playing;
        } else if (elapsed >= 1500) {
          state = Failed;
        }
        break;
      case Playing:
        if (!stableBusy) {
          state = Complete;
          return;
        }
        break;
      default:
        return;
    }
    // 두 안내 파일은 약 3.3초. BUSY 고정이나 파일 오류로 조작이 영구히 묶이지 않게 한다.
    if (now - requestedMs >= 15000) state = Failed;
    if (state == Failed) Serial.println(F("DFPlayer 재생 미확인: BUSY와 SD 파일 확인"));
  }
};

VoicePrompts voice;

bool modeButtonsEnabled() {
  return stage == Stage::Idle || (stage == Stage::RunPump && pump.startCommandSent());
}

void updateButtonLeds() {
  bool enabled = modeButtonsEnabled();
  uint8_t on = RGB_COMMON_ANODE ? LOW : HIGH;
  uint8_t off = RGB_COMMON_ANODE ? HIGH : LOW;
  digitalWrite(RED_PIN,   enabled && mode == Mode::Intake  ? on : off);
  digitalWrite(GREEN_PIN, enabled && mode == Mode::Exhaust ? on : off);
  digitalWrite(BLUE_PIN,  enabled && stage == Stage::Idle  ? on : off);
}

int targetAngle(uint8_t i, Mode position) {
  return position == Mode::Exhaust ? SERVO_CONFIG[i].exhaustAngle : SERVO_CONFIG[i].intakeAngle;
}

void writeServoAngle(ServoIndex i, int angle) {
  int outputAngle = SERVO_CONFIG[i].reversed ? 180 - angle : angle;
  servos[i].writeMicroseconds(map(outputAngle, 0, 180, PULSE_MIN_US, PULSE_MAX_US));
  lastServoAngle[i] = angle;
  lastServoWriteMs = millis();
}

void beginServoStep() {
  ServoIndex i = MOVE_ORDER[servoStep];
  const ServoConfig& config = SERVO_CONFIG[i];
  Servo& servo = servos[i];
  int angle = targetAngle(i, servoPosition);
  if (!servo.attached()) servo.attach(config.pin, PULSE_MIN_US, PULSE_MAX_US);
  // 최초 홈은 기준 위치를 잡고, 이후에는 마지막 지령각에서 이동을 시작한다.
  writeServoAngle(i, lastServoAngle[i] < 0 ? angle : lastServoAngle[i]);
  Serial.print('D');
  Serial.print(config.pin);
  Serial.print(F(" 이동: "));
  Serial.print(angle);
  Serial.println(F("도"));
}

void releaseServo(ServoIndex i) {
  servos[i].detach();
  digitalWrite(SERVO_CONFIG[i].pin, LOW);  // 펄스 도중 detach해도 신호선을 LOW로 마무리
}

void startServos(Mode position) {
  if (position == Mode::Exhaust && servos[SERVO_D11].attached()) {
    releaseServo(SERVO_D11);
    Serial.println(F("배기 전환 / D11 유지 해제"));
  }
  servoPosition = position;
  servoStep = 0;
  beginServoStep();
}

void updateServos(unsigned long now) {
  if (servoStep == NUM_SERVOS) return;
  ServoIndex i = MOVE_ORDER[servoStep];
  unsigned long elapsed = now - lastServoWriteMs;
  int target = targetAngle(i, servoPosition);
  int current = lastServoAngle[i];
  if (current != target) {
    if (elapsed >= SERVO_MS_PER_DEGREE) {
      writeServoAngle(i, current + (target > current ? 1 : -1));
    }
    return;
  }
  if (elapsed < SERVO_SETTLE_MS) return;
  uint8_t pin = SERVO_CONFIG[i].pin;
  bool hold = servoPosition == Mode::Intake && i == SERVO_D11;
  if (!hold) releaseServo(i);
  Serial.print('D');
  Serial.print(pin);
  Serial.println(hold ? F(" attach 유지") : F(" detach"));
  ++servoStep;
  if (servoStep < NUM_SERVOS) beginServoStep();
}

void printAngles(Mode position) {
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    if (i > 0) Serial.print(F(", "));
    Serial.print('D');
    Serial.print(SERVO_CONFIG[i].pin);
    Serial.print('=');
    Serial.print(targetAngle(i, position));
    Serial.print(F("도"));
  }
}

void stopOperation() {
  if (stage == Stage::Idle || stage == Stage::Positioning || stage == Stage::StartVoice || stage == Stage::RunPump) {
    pump.requestStop(stage == Stage::Idle ? PUMP_RECOVERY_CLICKS : 1);
    voice.cancelUnsent();
    stage = Stage::StopPump;
    updateButtonLeds();
    Serial.println(F("펌프 정지 요청 접수 / D4 단일 클릭 절차 시작"));
  }
}

void handleModePress(bool exhaust, bool intake) {
  if ((!exhaust && !intake) || !modeButtonsEnabled()) return;
  if (stage == Stage::RunPump) {
    stopOperation();
  } else if (exhaust != intake) {
    mode = exhaust ? Mode::Exhaust : Mode::Intake;
    stage = Stage::Positioning;
    updateButtonLeds();
    Serial.print(exhaust ? F("배기 시작: ") : F("흡기 시작: "));
    printAngles(servoPosition);
    Serial.print(F(" -> "));
    printAngles(mode);
    Serial.println();
    startServos(mode);
  }
}

void updateMode() {
  switch (stage) {
    case Stage::BootSync:
      if (pump.readyAfterStop(millis())) {
        startServos(Mode::Exhaust);
        stage = Stage::Homing;
      }
      break;
    case Stage::Homing:
      if (servoStep == NUM_SERVOS) {
        stage = Stage::Idle;
        Serial.print(F("대기 / 배기 홈: "));
        printAngles(servoPosition);
        Serial.println();
      }
      break;
    case Stage::Idle:
      break;
    case Stage::Positioning:
      if (servoStep == NUM_SERVOS) {
        voice.request(START_TRACK);
        stage = Stage::StartVoice;
      }
      break;
    case Stage::StartVoice:
      if (voice.finished()) {
        if (voice.confirmed()) {
          Serial.println(F("시작 안내 재생 완료"));
          stage = Stage::RunPump;
        } else {
          Serial.println(F("시작 취소: 펌프 대기"));
          stopOperation();
        }
      }
      break;
    case Stage::RunPump:
      break;
    case Stage::StopPump:
      if (mode == Mode::Idle) {  // 대기 중 시리얼 s는 기존 간격을 지켜 정지 명령만 다시 보낸다.
        if (pump.readyAfterStop(millis())) stage = Stage::Idle;
      } else if (pump.stopCommandSent() && servoStep == NUM_SERVOS && voice.finished()) {
        voice.request(STOP_TRACK);
        stage = Stage::StopVoice;
      }
      break;
    case Stage::StopVoice:
      if (voice.finished()) {
        mode = Mode::Idle;
        stage = Stage::Idle;
        Serial.print(F("정지 / 대기: "));
        printAngles(servoPosition);
        Serial.println();
      }
      break;
  }
}

void handleButtons(unsigned long now) {
  bool enabled = modeButtonsEnabled();
  bool exhaust = exhaustButton.justPressed(now, enabled);
  bool intake = intakeButton.justPressed(now, enabled);
  handleModePress(exhaust, intake);
}

void handleSerial() {
  int queued = Serial.available();
  while (queued-- > 0) {
    switch (Serial.read()) {
      case 'a': case 'A': handleModePress(true, false); break;
      case 'b': case 'B': handleModePress(false, true); break;
      case 's': case 'S': stopOperation(); break;
      case '\r': case '\n': case ' ': break;
      default: Serial.println(F("a=배기 버튼, b=흡기 버튼, s=정지")); break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pump.begin();
  voice.begin();
  exhaustButton.begin();
  intakeButton.begin();
  updateButtonLeds();
  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
}

void loop() {
  handleButtons(millis());
  handleSerial();
  unsigned long now = millis();
  bool timedOut = pump.runTimedOut(now);
  if (timedOut) stopOperation();
  pump.update(stage == Stage::RunPump, now);
  if (timedOut) Serial.println(F("펌프 작동 시간 만료 / 자동 정지"));
  updateServos(millis());
  voice.update(millis());
  updateMode();
  updateButtonLeds();  // 펌프와 시퀀스의 상태 전이를 모두 처리한 뒤 새 입력 가능 상태를 표시한다.
}
