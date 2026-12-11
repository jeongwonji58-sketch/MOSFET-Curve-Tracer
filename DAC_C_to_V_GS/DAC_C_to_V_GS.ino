
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP4728.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>

// =====================================================
// MOSFET DAC C -> V_GS 상호 영향 분석
//
// DAC B : 2.000V 고정
// DAC C : 0.980 ~ 1.020V
// 간격  : 0.005V
// 측정점: 9개
//
// 초기 안정화 : 90초
// 폐루프 제어 없음
// 영점 보정 없음
//
// 음수 V_D, V_DS는 측정값 그대로 출력
// 단, 최대 전압/전류/전력 제한은 유지
// =====================================================

// I2C
constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;

constexpr uint8_t DAC_ADDR = 0x60;
constexpr uint8_t ADS_ADDR = 0x48;

// DAC 설정
constexpr float DAC_VDD = 3.3f;

constexpr float DAC_B_FIXED = 2.000f;

constexpr float DAC_C_START = 0.980f;
constexpr float DAC_C_END = 1.020f;
constexpr float DAC_C_STEP = 0.005f;

constexpr int NUM_STEPS = 8;

// 회로 상수
constexpr float DRAIN_DIVIDER_GAIN = 4.0f;
constexpr float R_SHUNT = 1.0f;

// 측정 조건
constexpr int SAMPLE_COUNT = 20;
constexpr unsigned long SETTLE_MS = 100;

// 초기 안정화
constexpr unsigned long INITIAL_WAIT_MS = 90000UL;

// 단계적 출력 증가
constexpr float RAMP_B_STEP = 0.050f;
constexpr float RAMP_C_STEP = 0.025f;
constexpr unsigned long RAMP_WAIT_MS = 100;

// 안전 기준
constexpr float MAX_GATE_V = 3.25f;
constexpr float MAX_DRAIN_V = 4.50f;
constexpr float MAX_VGS_V = 3.20f;
constexpr float MAX_VDS_V = 4.50f;
constexpr float MAX_ID_A = 0.100f;
constexpr float MAX_POWER_W = 0.250f;

// 객체
Adafruit_MCP4728 dac;
Adafruit_ADS1115 ads;

// 실행 상태
bool running = false;
bool abortRequested = false;

// =====================================================
// DAC 제어
// =====================================================

uint16_t voltageToCode(float voltage) {

  voltage = constrain(
    voltage,
    0.0f,
    DAC_VDD
  );

  return (uint16_t)lroundf(
    voltage / DAC_VDD * 4095.0f
  );
}

float codeToVoltage(uint16_t code) {

  return code * DAC_VDD / 4095.0f;
}

void setDAC(
  MCP4728_channel_t channel,
  float voltage
) {

  dac.setChannelValue(
    channel,
    voltageToCode(voltage),
    MCP4728_VREF_VDD,
    MCP4728_GAIN_1X
  );
}

void outputsOff() {

  setDAC(MCP4728_CHANNEL_B, 0.0f);
  setDAC(MCP4728_CHANNEL_C, 0.0f);
}

// =====================================================
// ADS1115 측정
// =====================================================

float readGate() {

  int16_t raw =
    ads.readADC_SingleEnded(2);

  return ads.computeVolts(raw);
}

float readDrain() {

  int16_t raw =
    ads.readADC_SingleEnded(1);

  return ads.computeVolts(raw)
         * DRAIN_DIVIDER_GAIN;
}

float readSource() {

  int16_t raw =
    ads.readADC_Differential_0_3();

  return ads.computeVolts(raw);
}

// =====================================================
// 평균 측정
// =====================================================

void measureAverage(
  float &vg,
  float &vs,
  float &vd,
  float &vgs,
  float &vds,
  float &id_mA
) {

  float sumVG = 0.0f;
  float sumVS = 0.0f;
  float sumVD = 0.0f;

  for (int i = 0; i < SAMPLE_COUNT; i++) {

    sumVG += readGate();
    sumVS += readSource();
    sumVD += readDrain();
  }

  vg = sumVG / SAMPLE_COUNT;
  vs = sumVS / SAMPLE_COUNT;
  vd = sumVD / SAMPLE_COUNT;

  vgs = vg - vs;
  vds = vd - vs;

  id_mA = (vs / R_SHUNT) * 1000.0f;
}

// =====================================================
// 안전 검사
//
// 수정 사항:
// V_D와 V_DS의 음수 하한 검사 제거
// 음수 측정값은 그대로 기록
//
// 최대 전압, 전류, 전력 검사는 유지
// =====================================================

bool checkSafety(
  float vg,
  float vs,
  float vd,
  float vgs,
  float vds,
  float id_mA
) {

  float id_A = id_mA / 1000.0f;
  float power = vds * id_A;

  if (!isfinite(vg) ||
      !isfinite(vs) ||
      !isfinite(vd) ||
      !isfinite(vgs) ||
      !isfinite(vds) ||
      !isfinite(id_mA)) {

    Serial.println(
      "오류: 비정상적인 측정값"
    );
    return false;
  }

  if (vg < -0.02f ||
      vg > MAX_GATE_V) {

    Serial.println(
      "오류: 게이트 전압 범위 초과"
    );
    return false;
  }

  // 음수 V_D는 중단하지 않음
  if (vd > MAX_DRAIN_V) {

    Serial.println(
      "오류: 드레인 최대 전압 초과"
    );
    return false;
  }

  if (vgs < -0.05f ||
      vgs > MAX_VGS_V) {

    Serial.println(
      "오류: V_GS 범위 초과"
    );
    return false;
  }

  // 음수 V_DS는 중단하지 않음
  if (vds > MAX_VDS_V) {

    Serial.println(
      "오류: V_DS 최대 전압 초과"
    );
    return false;
  }

  if (id_A < -0.003f ||
      id_A > MAX_ID_A) {

    Serial.println(
      "오류: 드레인 전류 범위 초과"
    );
    return false;
  }

  if (power > MAX_POWER_W) {

    Serial.println(
      "오류: MOSFET 소비 전력 범위 초과"
    );
    return false;
  }

  return true;
}

// =====================================================
// 현재 상태 측정
// =====================================================

bool measureAndCheck() {

  float vg = 0.0f;
  float vs = 0.0f;
  float vd = 0.0f;
  float vgs = 0.0f;
  float vds = 0.0f;
  float id_mA = 0.0f;

  measureAverage(
    vg, vs, vd,
    vgs, vds, id_mA
  );

  if (!checkSafety(
        vg, vs, vd,
        vgs, vds, id_mA
      )) {

    Serial.print("진단 V_G = ");
    Serial.println(vg, 6);

    Serial.print("진단 V_S = ");
    Serial.println(vs, 6);

    Serial.print("진단 V_D = ");
    Serial.println(vd, 6);

    Serial.print("진단 V_GS = ");
    Serial.println(vgs, 6);

    Serial.print("진단 V_DS = ");
    Serial.println(vds, 6);

    Serial.print("진단 I_D(mA) = ");
    Serial.println(id_mA, 6);

    return false;
  }

  return true;
}

// =====================================================
// 중단 명령
// =====================================================

void checkAbort() {

  if (!Serial.available()) {
    return;
  }

  String command =
    Serial.readStringUntil('\n');

  command.trim();

  if (command.equalsIgnoreCase("STOP")) {
    abortRequested = true;
  }
}

// =====================================================
// DAC B 단계적 증가
// =====================================================

bool rampDACB(float targetVoltage) {

  Serial.println(
    "DAC B를 단계적으로 증가합니다."
  );

  for (float v = 0.0f;
       v < targetVoltage;
       v += RAMP_B_STEP) {

    checkAbort();

    if (abortRequested) {
      return false;
    }

    setDAC(MCP4728_CHANNEL_B, v);

    delay(RAMP_WAIT_MS);

    if (!measureAndCheck()) {
      return false;
    }
  }

  setDAC(
    MCP4728_CHANNEL_B,
    targetVoltage
  );

  delay(RAMP_WAIT_MS);

  return measureAndCheck();
}

// =====================================================
// DAC C 단계적 증가
// =====================================================

bool rampDACC(float targetVoltage) {

  Serial.println(
    "DAC C를 단계적으로 증가합니다."
  );

  for (float v = 0.0f;
       v < targetVoltage;
       v += RAMP_C_STEP) {

    checkAbort();

    if (abortRequested) {
      return false;
    }

    setDAC(MCP4728_CHANNEL_C, v);

    delay(RAMP_WAIT_MS);

    if (!measureAndCheck()) {
      return false;
    }
  }

  setDAC(
    MCP4728_CHANNEL_C,
    targetVoltage
  );

  delay(RAMP_WAIT_MS);

  return measureAndCheck();
}

// =====================================================
// 본 실험
// =====================================================

void runExperiment() {

  running = true;
  abortRequested = false;

  Serial.println();
  Serial.println(
    "========================================"
  );

  Serial.println(
    "DAC C가 V_GS에 미치는 영향 분석"
  );

  Serial.println(
    "========================================"
  );

  // DAC 출력 초기화
  outputsOff();

  // 90초 초기 안정화
  Serial.println(
    "[초기 안정화] DAC B/C = 0V"
  );

  Serial.println(
    "[초기 안정화] 90초 대기 시작"
  );

  unsigned long startTime = millis();

  while (millis() - startTime <
         INITIAL_WAIT_MS) {

    checkAbort();

    if (abortRequested) {

      outputsOff();

      Serial.println(
        "[중단] 초기 안정화 중단"
      );

      running = false;
      return;
    }

    delay(10);
  }

  Serial.println(
    "[초기 안정화 완료]"
  );

  // 초기 상태 측정
  if (!measureAndCheck()) {

    Serial.println(
      "초기 상태 안전 기준 초과"
    );

    outputsOff();
    running = false;
    return;
  }

  // DAC B를 2.000V까지 증가
  if (!rampDACB(DAC_B_FIXED)) {

    Serial.println(
      "DAC B 설정 중 실험 중단"
    );

    outputsOff();
    running = false;
    return;
  }

  // DAC C를 0.980V까지 증가
  if (!rampDACC(DAC_C_START)) {

    Serial.println(
      "DAC C 설정 중 실험 중단"
    );

    outputsOff();
    running = false;
    return;
  }

  Serial.println();
  Serial.println("준비 완료");
  Serial.println("DAC B = 2.000V 고정");
  Serial.println("DAC C = 0.980 ~ 1.020V");
  Serial.println();

  Serial.println(
    "DAC_B설정,DAC_C설정,DAC_C환산,"
    "V_G,V_S,V_GS,V_D,V_DS,I_D_mA"
  );

  // 9개 지점 측정
  for (int step = 0;
       step <= NUM_STEPS;
       step++) {

    checkAbort();

    if (abortRequested) {
      break;
    }

    float targetC =
      DAC_C_START +
      step * DAC_C_STEP;

    uint16_t codeC =
      voltageToCode(targetC);

    float actualC =
      codeToVoltage(codeC);

    setDAC(
      MCP4728_CHANNEL_C,
      targetC
    );

    delay(SETTLE_MS);

    float vg = 0.0f;
    float vs = 0.0f;
    float vd = 0.0f;
    float vgs = 0.0f;
    float vds = 0.0f;
    float id_mA = 0.0f;

    measureAverage(
      vg, vs, vd,
      vgs, vds, id_mA
    );

    if (!checkSafety(
          vg, vs, vd,
          vgs, vds, id_mA
        )) {

      Serial.println(
        "실험 중 안전 기준 초과"
      );

      abortRequested = true;
      break;
    }

    Serial.print(DAC_B_FIXED, 4);
    Serial.print(",");

    Serial.print(targetC, 4);
    Serial.print(",");

    Serial.print(actualC, 6);
    Serial.print(",");

    Serial.print(vg, 6);
    Serial.print(",");

    Serial.print(vs, 6);
    Serial.print(",");

    Serial.print(vgs, 6);
    Serial.print(",");

    Serial.print(vd, 6);
    Serial.print(",");

    Serial.print(vds, 6);
    Serial.print(",");

    Serial.println(id_mA, 6);
  }

  outputsOff();
  running = false;

  Serial.println();
  Serial.println(
    "========================================"
  );

  if (abortRequested) {

    Serial.println("실험 중단");

  } else {

    Serial.println(
      "9개 지점 측정 완료"
    );
  }

  Serial.println(
    "DAC B, DAC C를 0V로 설정했습니다."
  );

  Serial.println(
    "========================================"
  );
}

// =====================================================
// 초기 설정
// =====================================================

void setup() {

  Serial.begin(115200);
  Serial.setTimeout(20);

  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!dac.begin(DAC_ADDR, &Wire)) {

    Serial.println(
      "오류: MCP4728 연결 실패"
    );

    while (true) {
      delay(1000);
    }
  }

  outputsOff();

  if (!ads.begin(ADS_ADDR, &Wire)) {

    Serial.println(
      "오류: ADS1115 연결 실패"
    );

    while (true) {
      delay(1000);
    }
  }

  ads.setGain(GAIN_ONE);

  ads.setDataRate(
    RATE_ADS1115_128SPS
  );

  Serial.println();
  Serial.println(
    "========================================"
  );

  Serial.println(
    "MOSFET 상호 영향 분석 준비 완료"
  );

  Serial.println(
    "========================================"
  );

  Serial.println();
  Serial.println("실험 조건:");
  Serial.println("DAC B: 2.000V 고정");
  Serial.println("DAC C: 0.980 ~ 1.020V");
  Serial.println("DAC C 간격: 5mV");
  Serial.println("각 지점 20회 평균");
  Serial.println("초기 안정화: 90초");
  Serial.println("폐루프 제어 없음");

  Serial.println();
  Serial.println(
    "음수 드레인 측정값은 그대로 기록합니다."
  );

  Serial.println(
    "주의: 독립적인 전류 제한이 필요합니다."
  );

  Serial.println();
  Serial.println(
    "START 입력: 실험 시작"
  );

  Serial.println(
    "STOP 입력: 실험 중단"
  );
}

// =====================================================
// 메인 루프
// =====================================================

void loop() {

  if (running) {
    return;
  }

  if (Serial.available()) {

    String command =
      Serial.readStringUntil('\n');

    command.trim();

    if (command.equalsIgnoreCase("START")) {

      runExperiment();
    }

    else if (command.equalsIgnoreCase("STOP")) {

      outputsOff();

      Serial.println(
        "출력을 0V로 설정했습니다."
      );
    }

    else if (command.length() > 0) {

      Serial.println(
        "알 수 없는 명령어입니다."
      );

      Serial.println(
        "START 또는 STOP을 입력하세요."
      );
    }
  }
}
