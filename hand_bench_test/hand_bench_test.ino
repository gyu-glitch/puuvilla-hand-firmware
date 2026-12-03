// 푸빌라 손 모듈 책상 시험 (2026-11-16)
// 보드: ESP32-S3 DevKitC-1 + 단자 확장보드 (2026-11-09 확정 구성, 현장설치_구매목록안_구성_20261109.txt)
//   단자 16 -> 12V 3선 LED 띠 DIN (LED 띠 +12V/GND 는 12V 전원에서 바로, GND 는 보드 GND 와 같이 묶음)
//   단자 4 -> 태그 리더 RXI, 태그 리더 TXO -> 단자 6, GND 공통. 태그 리더 스위치 SER (m7e-swap-test 와 같은 선)
//   USB-C 두 곳 어디에 꽂아도 115200 으로 같은 글이 나오고 명령을 받음 (줄바꿈으로 명령 끝)
//   단자 17 -> 통신 모듈 RX, 통신 모듈 TX -> 단자 18, 통신 모듈 VIN = 3V3. 같은 글이 통신선으로도 나가고 짧은 명령을 받음
// 태그 리더 부분은 m7e-swap-test 를 그대로 가져옴 (태그 쓰기 없음)
#include <Arduino.h>
#include <Preferences.h>
#include <SparkFun_UHF_RFID_Reader.h>
#include "driver/gpio.h"

constexpr uint8_t RFID_RX = 6, RFID_TX = 4, LED_PIN = 16, BUS_TX = 17, BUS_RX = 18;
constexpr uint8_t FAN_PIN = 15;          // 12V 팬용 모스펫 모듈(LR7843) PWM 단자. 높음 = 팬 돔 (2026-12-02)
// 팬 모드 (2026-12-03): 자동 = 리더 온도를 보고 켜고 끔, 수동 = f 로 정한 세기 그대로. 모두 보드에 저장됨
uint8_t fanPct = 100;                    // 수동 세기 % (f 명령)
bool fanAuto = true;                     // 자동 모드 (F1 / F0). 기본 자동
uint8_t fanOnC = 72, fanOffC = 65;       // 자동: 이 온도를 넘으면 켬 (H72) / 이 온도 아래로 가면 끔 (L65)
uint16_t fanCheckS = 60;                 // 자동: 리더 온도 확인 간격 초 (T60). 태그 없을 때만 읽기를 2초쯤 끊고 물음
bool fanAutoRun = true;                  // 자동 모드에서 지금 켤지. 켜질 때와 온도를 못 읽을 땐 켬 (안전 쪽)
int16_t readerTempC = -128;              // 마지막으로 읽은 리더 온도
uint32_t readerTempAt = 0;               // 그때 millis (0 = 아직 없음)
uint8_t fanOut = 100;                    // 지금 15번으로 내보내는 세기 %
bool fanPwmOn = false;
void applyFan() {
  fanOut = fanAuto ? (fanAutoRun ? 100 : 0) : fanPct;
  if (fanOut == 0 || fanOut == 100) {
    if (fanPwmOn) { ledcDetach(FAN_PIN); fanPwmOn = false; }
    pinMode(FAN_PIN, OUTPUT); digitalWrite(FAN_PIN, fanOut ? HIGH : LOW);
  } else {
    if (!fanPwmOn) fanPwmOn = ledcAttach(FAN_PIN, 1000, 8);   // 1kHz (모듈 한계 안쪽)
    ledcWrite(FAN_PIN, uint32_t(fanOut) * 255 / 100);
  }
}
HardwareSerial busSerial(2);            // 통신 모듈 (RS485)

// USB-C 두 곳(보드 자체 USB, COM 포트 칩)과 통신선에 같은 글을 보냄. 명령은 USB 두 곳에서 받음 (통신선 명령은 loop 에서 따로)
class BothPorts : public Stream {
 public:
  size_t write(uint8_t c) override { Serial.write(c); Serial0.write(c); busSerial.write(c); return 1; }
  size_t write(const uint8_t *b, size_t n) override { Serial.write(b, n); Serial0.write(b, n); busSerial.write(b, n); return n; }
  int available() override { return Serial.available() + Serial0.available(); }
  int read() override { return Serial.available() ? Serial.read() : Serial0.read(); }
  int peek() override { return Serial.available() ? Serial.peek() : Serial0.peek(); }
  void flush() override {}
};
BothPorts io;
constexpr uint16_t MAX_PIX = 200;

// ---------------- LED 띠 (WS2811, 800kHz) ----------------
static rmt_data_t sym[MAX_PIX * 24];
static uint8_t px[MAX_PIX][3];          // 논리 색 (빨강, 초록, 파랑)
uint16_t nPix = 200;                     // 칸 수 (n 명령으로 바꿈)
uint8_t bright = 100;                    // 밝기 % (b 명령). 태그 연출 요청에 따라 기본 100%
uint8_t order = 0;                      // 색 순서 (q 명령)
const uint8_t ORD[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
const char *ORD_NAME[6] = {"RGB", "RBG", "GRB", "GBR", "BRG", "BGR"};
bool ledOk = false;

void showLeds() {
  if (!ledOk) return;
  size_t k = 0;
  for (uint16_t i = 0; i < nPix; ++i) {
    uint8_t v[3] = {uint8_t(uint16_t(px[i][0]) * bright / 100), uint8_t(uint16_t(px[i][1]) * bright / 100), uint8_t(uint16_t(px[i][2]) * bright / 100)};
    for (uint8_t c = 0; c < 3; ++c) {
      uint8_t byte = v[ORD[order][c]];
      for (int8_t bit = 7; bit >= 0; --bit) {
        bool one = byte & (1 << bit);
        sym[k].level0 = 1; sym[k].duration0 = one ? 9 : 3;   // 100ns 단위: 1 = 0.9us 높음, 0 = 0.3us 높음 (WS2811·WS2812 둘 다 범위 안)
        sym[k].level1 = 0; sym[k].duration1 = one ? 3 : 9;
        ++k;
      }
    }
  }
  rmtWrite(LED_PIN, sym, k, RMT_WAIT_FOR_EVER);
  delayMicroseconds(400);                                    // 프레임 사이 쉬는 시간
}
void fillAll(uint8_t r, uint8_t g, uint8_t b) { for (uint16_t i = 0; i < MAX_PIX; ++i) { px[i][0] = r; px[i][1] = g; px[i][2] = b; } }
void clearAll() { fillAll(0, 0, 0); }

// ---------------- 태그 리더 ----------------
HardwareSerial readerSerial(1);
RFID reader;
bool ready = false, running = false, verbose = false;
int16_t powerCdbm = 1000;
Preferences settings;
bool settingsOpen = false;
int16_t savedPowerCdbm = -1;

// ---------------- 팬 ----------------
uint32_t readerTempAge() { return readerTempAt ? (millis() - readerTempAt) / 1000 : 0; }
// 관리자 패널이 읽기 좋게 이름=값 한 줄
void fanReport() {
  io.printf("# FAN mode=%s out=%u manual=%u on=%u off=%u check=%u temp=%d temp_age=%ld\n",
            fanAuto ? "auto" : "manual", fanOut, fanPct, fanOnC, fanOffC, fanCheckS,
            readerTempAt ? int(readerTempC) : -1, readerTempAt ? long(readerTempAge()) : -1L);
}
bool fanSave() {
  if (!settingsOpen) return false;
  return settings.putUChar("fan-pct", fanPct) == 1 && settings.putUChar("fan-auto", fanAuto ? 1 : 0) == 1 &&
         settings.putUChar("fan-on", fanOnC) == 1 && settings.putUChar("fan-off", fanOffC) == 1 &&
         settings.putUShort("fan-chk", fanCheckS) == 2;
}
void loadFan() {
  const uint8_t f = settings.getUChar("fan-pct", 100);
  if (f <= 100) fanPct = f;
  fanAuto = settings.getUChar("fan-auto", 1) != 0;
  const uint8_t on = settings.getUChar("fan-on", 72), off = settings.getUChar("fan-off", 65);
  if (on >= 30 && on <= 100 && off >= 20 && off < on) { fanOnC = on; fanOffC = off; }
  const uint16_t chk = settings.getUShort("fan-chk", 60);
  if (chk >= 10 && chk <= 600) fanCheckS = chk;
  fanAutoRun = true;                     // 온도를 읽기 전에는 켜 둠
  applyFan();
  fanReport();
}
// 자동 모드 판단. 켜는 온도를 넘으면 켜고, 끄는 온도 아래로 가면 끔. 그 사이에서는 그대로
void fanDecide(const char *why) {
  if (!fanAuto) return;
  const bool was = fanAutoRun;
  const bool fresh = readerTempAt && readerTempAge() <= 2UL * fanCheckS + 15;
  if (!fresh) fanAutoRun = true;
  else if (readerTempC > fanOnC) fanAutoRun = true;
  else if (readerTempC < fanOffC) fanAutoRun = false;
  applyFan();
  if (was != fanAutoRun) {
    if (fresh) io.printf("# FAN AUTO %s: 리더 %dC (켬 %uC 초과 / 끔 %uC 미만) %s\n", fanAutoRun ? "켬" : "끔", int(readerTempC), fanOnC, fanOffC, why);
    else io.printf("# FAN AUTO 켬: 리더 온도를 %u초 넘게 못 읽어 안전하게 켬\n", unsigned(2UL * fanCheckS + 15));
  }
}
void fanTemp(int16_t c) { readerTempC = c; readerTempAt = millis() ? millis() : 1; fanDecide(""); }

void loadPower() {
  settingsOpen = settings.begin("hand-reader", false);
  if (!settingsOpen) { io.println("# POWER SAVE ERROR: storage unavailable"); return; }
  const int16_t value = settings.getShort("power-cdbm", -1);
  if (value >= 0 && value <= 2700 && value % 100 == 0) { savedPowerCdbm = value; powerCdbm = value; }
  io.printf("# POWER BOOT power=%.2f dBm saved=%s\n", powerCdbm / 100.0, savedPowerCdbm >= 0 ? "yes" : "no");
  loadFan();
}
void savePower() {
  if (!settingsOpen) { io.println("# POWER SAVE ERROR: storage unavailable"); return; }
  if (savedPowerCdbm != powerCdbm) {
    if (settings.putShort("power-cdbm", powerCdbm) != sizeof(int16_t) || settings.getShort("power-cdbm", -1) != powerCdbm) {
      io.println("# POWER SAVE ERROR: write failed"); return;
    }
    savedPowerCdbm = powerCdbm;
  }
  io.printf("# POWER SAVED power=%.2f dBm\n", savedPowerCdbm / 100.0);
}
uint32_t lastTag = 0, lastReport = 0, tagCount = 0;
bool tagPresent = false;
bool thermalPaused = false;
bool dutyCycleEnabled = true;
uint32_t lastThermalNotice = 0;
uint32_t rxFrames = 0, rxBadCrc = 0, rxTags = 0, rxThermal = 0, lastHealth = 0;
volatile uint32_t rxUartErrors = 0;
char lastEpc[64] = "";
constexpr uint16_t RF_ON_MS = 250;
// 발열 단계별 쉬는 시간. 0 = 평소(1.5초 주기), 리더가 과열 알림을 보내면 한 단계씩 길어짐
constexpr uint16_t RF_OFF_LEVELS[3] = {1250, 2750, 5750};
uint8_t thermalLevel = 0;
uint16_t rfOffMs() { return RF_OFF_LEVELS[thermalLevel]; }
// 두 주기를 놓쳐야 태그가 치워진 것으로 봄 (평소 3.5초)
uint32_t tagGoneMs() { return 2UL * (RF_ON_MS + rfOffMs()) + 500; }
uint32_t lastThermalEvent = 0, lastLevelChange = 0;
bool levelUpPending = false;
// 오래 켜둘 때 스스로 다시 살아나게 하는 감시
bool wantReading = false;                // 읽기를 원하는 상태 (x 로 멈추면 false)
bool rfFaultLatched = false;             // 안테나 보호(RF_FAULT)로 멈춘 상태. 5분 뒤 한 번씩만 다시 시도
uint32_t rfFaultAt = 0;
uint16_t rfFaultCount = 0;
constexpr uint32_t RF_FAULT_RETRY_MS = 300000;   // 다시 시도 간격의 최대값
constexpr uint32_t RF_FAULT_RETRY_FIRST_MS = 10000;  // 처음에는 10초 뒤 다시 시도, 연달아 걸리면 두 배씩 늘림
constexpr uint32_t RF_FAULT_CLEAR_MS = 120000;       // 다시 읽기 시작하고 2분 동안 안 걸리면 처음 간격으로 되돌림
uint8_t rfFaultStreak = 0;               // 연달아 걸린 횟수
uint32_t rfFaultRetryAt = 0;             // 마지막으로 다시 시도한 때 (0 = 없음)
uint32_t rfFaultWaitMs() { return RF_FAULT_RETRY_FIRST_MS; }   // 2026-11-17 사용자 지시: 간격을 늘리지 않고 계속 10초마다 다시 시도
uint32_t lastFrameMs = 0, lastWatchdogTry = 0;
constexpr uint32_t STALE_MS = 20000, WATCHDOG_RETRY_MS = 30000;
constexpr uint32_t LEVEL_UP_MIN_MS = 60000, LEVEL_DOWN_MS = 600000;

// ---------------- 연출 ----------------
// 태그 연출 색 = 폼포 LED 판(라이팅피아 9039 전구색)에 맞춤 (2026-11-30). 전구색 약 2700K 를 RGB 로 옮긴 값. 실물 대조 전
const uint8_t FX_R = 255, FX_G = 169, FX_B = 87;
bool autoFx = true;                      // 켜지면 태그 연출 자동 시작
int16_t fxLevel = 0;                     // 0..255
uint32_t lastFx = 0;
bool manual = false;                     // 색 명령을 쓰면 연출이 화면을 덮지 않게

char command[24];
size_t commandLength = 0;

bool ack(const char *step) {
  if (reader.msg[0] == ALL_GOOD && reader.msg[3] == 0 && reader.msg[4] == 0) return true;
  // msg is shared by TX and RX. On timeout it can still contain the TX CRC
  // (e.g. 1D0C for GetVersion), which is NOT a reader status response.
  if (reader.msg[0] != ALL_GOOD) {
    const char *reason = reader.msg[0] == ERROR_COMMAND_RESPONSE_TIMEOUT ? "응답 시간 초과 또는 불완전 수신" :
                         reader.msg[0] == ERROR_CORRUPT_RESPONSE ? "수신 데이터 검사 실패" : "통신 응답 오류";
    io.printf("# ERROR %s transport=%u (%s); 리더 status 판독 불가\n", step, reader.msg[0], reason);
  } else {
    io.printf("# ERROR %s transport=0 status=%02X%02X\n", step, reader.msg[3], reader.msg[4]);
  }
  ready = false;
  return false;
}
void stopRF() {
  uint8_t data[] = {0, 0, 2};
  reader.sendMessage(TMR_SR_OPCODE_MULTI_PROTOCOL_TAG_OP, data, sizeof(data), 2000, false);
  uint32_t started = millis();
  while (millis() - started < 1500) { while (readerSerial.available()) readerSerial.read(); delay(1); }
  running = false;
}
// 리더가 꺼져 있는 동안 보드가 신호선(4번)을 3.3V 로 잡고 있으면 그 전기가 리더 안으로 새어 들어가
// 리더가 켜질 때 제대로 못 깨어날 수 있음. 그래서 리더가 대답할 때만 선을 잡고, 대답이 없으면 놓음
bool readerLinesOn = false;
void readerLines(bool on) {
  if (on && !readerLinesOn) { readerSerial.setRxBufferSize(4096); readerSerial.begin(115200, SERIAL_8N1, RFID_RX, RFID_TX); readerLinesOn = true; delay(60); }
  else if (!on && readerLinesOn) { readerSerial.end(); pinMode(RFID_TX, INPUT); pinMode(RFID_RX, INPUT); readerLinesOn = false; }
}
void reportTemperature() {
  reader.sendMessage(0x72);
  if (reader.msg[0] == ALL_GOOD && reader.msg[3] == 0 && reader.msg[4] == 0 && reader.msg[1] >= 1) {
    io.printf("# READER TEMPERATURE %d C\n", int(int8_t(reader.msg[5])));
    fanTemp(int8_t(reader.msg[5]));
  }
  else io.println("# READER TEMPERATURE unavailable; reading settings unchanged");
}
// 2026-11-24 발열 줄이기: 리더가 쉬는 동안의 전력 모드. 0 = FULL(기본, 0.665W) 1 = MINSAVE(0.14W) 2 = SLEEP(0.08W)
// 켤 때는 항상 0. e1 / e2 명령으로만 바뀜 (출력 dBm 은 건드리지 않음)
uint8_t readerPowerMode = 0;
uint32_t tempLogMs = 0, lastTempLog = 0;   // t30..t999 = 그 초마다 온도 기록 (읽기를 2초쯤 끊음, 태그 없을 때만). t0 = 끔
void applyPowerMode() {
  static const uint8_t RAW[3] = {0, 1, 4};   // Mercury API: FULL 0, MINSAVE 1, SLEEP 4
  uint8_t d[] = {RAW[readerPowerMode]};
  reader.sendMessage(0x98, d, sizeof(d));
  const bool setOk = reader.msg[0] == ALL_GOOD && reader.msg[3] == 0 && reader.msg[4] == 0;
  const uint8_t s3 = reader.msg[3], s4 = reader.msg[4], tr = reader.msg[0];
  reader.sendMessage(TMR_SR_OPCODE_GET_POWER_MODE);
  const bool getOk = reader.msg[0] == ALL_GOOD && reader.msg[3] == 0 && reader.msg[4] == 0 && reader.msg[1] >= 1;
  io.printf("# READER POWER MODE want=%u set=%s(transport=%u status=%02X%02X) readback=%d\n",
            RAW[readerPowerMode], setOk ? "ok" : "FAIL", tr, s3, s4, getOk ? int(reader.msg[5]) : -1);
}
void initializeReaderInner() {
  ready = false; running = false;
  reader.begin(readerSerial, ThingMagic_M7E_HECTO);
  stopRF();
  reader.getVersion(); if (!ack("VERSION (태그 리더 응답 없음: 전원, 4번->RXI, TXO->6번, GND, 스위치 SER 확인)")) return;
  reportTemperature();
  reader.setTagProtocol(); if (!ack("GEN2")) return;
  reader.setAntennaPort(); if (!ack("ANTENNA PORT 1")) return;
  reader.setRegion(REGION_KOREA); if (!ack("KOREA 0x09")) return;
  reader.sendMessage(0x67);
  if (!ack("GET REGION") || reader.msg[1] < 1 || reader.msg[5] != REGION_KOREA) { io.println("# ERROR region readback; RF stays paused"); ready = false; return; }
  reader.setReadPower(powerCdbm); if (!ack("POWER")) return;
  reader.getReadPower(); if (!ack("GET POWER")) return;
  io.print("# GET POWER payload:");
  for (uint8_t j = 0; j < reader.msg[1]; ++j) io.printf(" %02X", reader.msg[5 + j]);
  io.println();
  // getReadPower sends option 0x00; response echoes option before the power.
  if (reader.msg[1] != 3 || reader.msg[5] != 0x00 || ((uint16_t(reader.msg[6]) << 8) | reader.msg[7]) != powerCdbm) { io.println("# ERROR power readback; RF stays paused"); ready = false; return; }
  ready = true;
  if (readerPowerMode != 0) applyPowerMode();   // 다시 연결할 때도 고른 전력 모드를 유지
  io.printf("# READER READY power=%.2f dBm\n", powerCdbm / 100.0);
  savePower();
}
void initializeReader() {
  readerLines(true);
  initializeReaderInner();
  if (!ready) { readerLines(false); io.println("# 리더 신호선을 놓음. 리더 전원을 껐다 켠 뒤 i"); }
}
void startReading() {
  if (!ready || running) return;
  reader.disableReadFilter();
  if (!ack("READ FILTER")) return;
  // Mercury API: search flag 0x0400 enables duty-cycle control. The
  // subcommand carries on-time, off-time, then the unchanged metadata mask.
  // M7E guide 5.4.2.2 recommends adding RF-off time for thermal control.
  // User requested slower reading: 250 ms on / 1250 ms off (1.5 s cycle).
  // Off-time grows by thermalLevel when the reader reports thermal protection.
  // RF power remains the verified user setting (27 dBm here).
  const uint16_t RF_OFF_MS = rfOffMs();
  uint8_t plan[] = {0x00, 0x00, 0x01, 0x22, 0x00, 0x00, 0x05, 0x09,
                    0x22, 0x10, 0x04, 0x1B, uint8_t(RF_ON_MS >> 8), uint8_t(RF_ON_MS),
                    uint8_t(RF_OFF_MS >> 8), uint8_t(RF_OFF_MS), 0x01, 0xFF};
  uint8_t continuousPlan[] = {0x00, 0x00, 0x01, 0x22, 0x00, 0x00, 0x05, 0x07,
                              0x22, 0x10, 0x00, 0x1B, 0x03, 0xE8, 0x01, 0xFF};
  if (dutyCycleEnabled) reader.sendMessage(TMR_SR_OPCODE_MULTI_PROTOCOL_TAG_OP, plan, sizeof(plan));
  else reader.sendMessage(TMR_SR_OPCODE_MULTI_PROTOCOL_TAG_OP, continuousPlan, sizeof(continuousPlan));
  if (ack("START")) {
    running = true; thermalPaused = false; lastReport = millis(); tagCount = 0; lastFrameMs = millis();
    io.println("# READING");
    if (dutyCycleEnabled) io.printf("# RF TIMING on=%ums off=%ums period=%ums level=%u; power unchanged\n", RF_ON_MS, RF_OFF_MS, RF_ON_MS + RF_OFF_MS, thermalLevel);
    else io.println("# RF TIMING continuous; power unchanged");
  } else stopRF();
}

// Manual recovery: stop a leftover continuous-read session at each supported
// speed, then require a CRC-valid version reply before reinitializing. Never
// change reader power, LED settings, reader baud settings, or nonvolatile data.
void recoverReaderLink() {
  if (running) { io.println("# RECOVER refused: stop reading first"); return; }
  ready = false;
  readerLines(false);
  const uint32_t bauds[] = {115200, 9600, 19200, 38400, 57600, 230400, 460800, 921600};
  const uint8_t version[] = {0xFF, 0x00, 0x03, 0x1D, 0x0C};
  uint8_t stop[] = {0xFF, 3, TMR_SR_OPCODE_MULTI_PROTOCOL_TAG_OP, 0, 0, 2, 0, 0};
  const uint16_t crc = reader.calculateCRC(stop + 1, 5);
  stop[6] = crc >> 8; stop[7] = crc & 0xFF;
  for (uint32_t baud : bauds) {
    readerSerial.setRxBufferSize(4096);
    readerSerial.begin(baud, SERIAL_8N1, RFID_RX, RFID_TX);
    readerLinesOn = true;
    delay(100);
    readerSerial.write(stop, sizeof(stop)); readerSerial.flush();
    uint32_t t = millis(), stopBytes = 0;
    while (millis() - t < 1500) {
      while (readerSerial.available()) { readerSerial.read(); ++stopBytes; }
      delay(1);
    }
    readerSerial.write(version, sizeof(version)); readerSerial.flush();
    uint8_t frame[262]; size_t used = 0; uint32_t total = 0;
    bool valid = false;
    t = millis();
    while (millis() - t < 1000 && !valid) {
      while (readerSerial.available() && !valid) {
        const uint8_t b = readerSerial.read(); ++total;
        if (!used && b != 0xFF) continue;
        frame[used++] = b;
        if (used >= 7 && used == size_t(frame[1]) + 7) {
          const uint16_t got = (uint16_t(frame[used - 2]) << 8) | frame[used - 1];
          valid = frame[2] == 3 && frame[3] == 0 && frame[4] == 0 &&
                  frame[1] == 20 && reader.calculateCRC(frame + 1, used - 3) == got;
          if (!valid) used = 0;
        }
      }
      delay(1);
    }
    io.printf("# RECOVER baud=%lu stop_rx=%lu version_rx=%lu valid=%u\n",
              (unsigned long)baud, (unsigned long)stopBytes, (unsigned long)total, valid);
    if (valid) {
      initializeReaderInner();
      if (ready) startReading(); else readerLines(false);
      return;
    }
    readerLines(false);
  }
  io.println("# RECOVER no valid reader reply; settings unchanged");
}

void help() {
  io.printf("# LED RMT ready=%u pixels=%u brightness=%u\n", ledOk, nPix, bright);
  io.printf("# POWER STATE current=%.2f saved=%.2f dBm\n", powerCdbm / 100.0, savedPowerCdbm / 100.0);
  io.println("# ---- LED ----  (명령 뒤에 Enter)");
  io.println("# 1 = 첫 칸만 빨강>초록>파랑 순서로 (색 순서 확인)   q0..q5 = 색 순서 바꿈 (0 RGB 1 RBG 2 GRB 3 GBR 4 BRG 5 BGR)");
  io.println("# c = 한 칸씩 흘림 (칸 수 세기)   n40 = 칸 수 40 으로   b20 = 밝기 20%");
  io.println("# r g u w = 전체 빨강 초록 파랑 흰색   o = 끔");
  io.println("# a = 태그 연출 켬/끔 (태그 올리면 켜지고 내리면 꺼짐)");
  io.println("# ---- 태그 ----");
  io.println("# i = 리더 다시 연결   s = 읽기 시작   x = 읽기 멈춤   p5..p27 = 출력 dBm   v = 읽힐 때마다 한 줄씩 보기 켬/끔");
  io.println("# e0 = 리더 쉴 때 전력 기본   e1 = 절전   e2 = 깊은 절전   t60 = 60초마다 온도 기록(t0 = 끔)");
  io.println("# ---- 팬 (15번) ---- 모두 보드에 저장됨");
  io.println("# F1 = 자동(리더 온도로 켜고 끔, 기본)   F0 = 수동   F = 팬 상태 한 줄");
  io.println("# H72 = 자동: 72도를 넘으면 켬   L65 = 자동: 65도 아래로 가면 끔   T60 = 자동: 60초마다 온도 확인(10..600)");
  io.println("# f100 = 수동 켬   f0 = 수동 끔   f60 = 수동 세기 60%  (f 를 보내면 수동으로 바뀜)");
  fanReport();
  io.printf("# 지금: 칸 %u, 밝기 %u%%, 색 순서 %s, 연출 %s, 리더 %s\n", nPix, bright, ORD_NAME[order], autoFx ? "켬" : "끔", running ? "읽는 중" : ready ? "멈춤" : "연결 안 됨");
}

void firstPixelTest() {
  const char *name[3] = {"빨강", "초록", "파랑"};
  manual = true;
  for (uint8_t c = 0; c < 3; ++c) {
    clearAll(); px[0][c] = 255; showLeds();
    io.printf("# 지금 첫 칸에 보내는 색: %s  (다른 색으로 보이면 그 색을 적어 두기)\n", name[c]);
    delay(1800);
  }
  clearAll(); showLeds();
  io.println("# 첫 칸 시험 끝. 색이 달랐으면 q0..q5 로 바꿔 다시 1");
}
void chase() {
  manual = true;
  io.printf("# 한 칸씩 %u 칸까지 흘림. 마지막으로 켜진 칸이 띠 끝보다 앞이면 n 을 키우고, 띠가 먼저 끝나면 그 번호가 칸 수\n", nPix);
  for (uint16_t i = 0; i < nPix; ++i) {
    clearAll(); px[i][0] = 255; px[i][1] = 255; px[i][2] = 255; showLeds();
    if ((i + 1) % 5 == 0 || i + 1 == nPix) io.printf("# %u 번째 칸\n", i + 1);
    delay(120);
  }
  clearAll(); showLeds();
}

// d 명령: 리더 신호선 점검. (1) 리더 TXO 선이 5번까지 살아서 오는지 (2) 명령을 보냈을 때 돌아오는 바이트
void lineDiag() {
  running = false; ready = false;
  if (readerLinesOn) readerSerial.end();
  pinMode(RFID_RX, INPUT_PULLDOWN); delay(30); const int down = digitalRead(RFID_RX);
  pinMode(RFID_RX, INPUT_PULLUP); delay(30); const int up = digitalRead(RFID_RX);
  io.printf("DIAG rx6 pulldown=%d pullup=%d  (1/1=높음, 0/0=낮음, 0/1=약한 신호 또는 연결 안 됨; 배선 정상 판정 아님)\n", down, up);
  const uint32_t bauds[] = {115200, 9600, 19200, 38400, 57600, 230400, 460800, 921600};
  const uint8_t ver[] = {0xFF, 0x00, 0x03, 0x1D, 0x0C};
  for (uint8_t b = 0; b < 8; ++b) {
    readerSerial.begin(bauds[b], SERIAL_8N1, RFID_RX, RFID_TX); delay(60);
    while (readerSerial.available()) readerSerial.read();
    readerSerial.write(ver, sizeof(ver)); readerSerial.flush();
    uint32_t t = millis(); int n = 0;
    io.printf("DIAG baud=%lu rx:", (unsigned long)bauds[b]);
    while (millis() - t < 500) { while (readerSerial.available()) { int c = readerSerial.read(); if (n < 24) io.printf(" %02X", c); ++n; } delay(1); }
    io.printf("  n=%d\n", n);
    readerSerial.end();
  }
  pinMode(RFID_TX, INPUT); pinMode(RFID_RX, INPUT); readerLinesOn = false;
  io.println("DIAG done");
}

void measureOne(uint8_t pin, const char *name) {
  pinMode(pin, INPUT);
  uint32_t open = 0; for (int i = 0; i < 16; ++i) open += analogReadMilliVolts(pin); open /= 16;
  gpio_pullup_en((gpio_num_t)pin); delay(30);
  uint32_t up = 0; for (int i = 0; i < 16; ++i) up += analogReadMilliVolts(pin); up /= 16;
  gpio_pullup_dis((gpio_num_t)pin); gpio_pulldown_en((gpio_num_t)pin); delay(30);
  uint32_t down = 0; for (int i = 0; i < 16; ++i) down += analogReadMilliVolts(pin); down /= 16;
  gpio_pulldown_dis((gpio_num_t)pin);
  io.printf("MEAS %s open=%lumV pullup=%lumV pulldown=%lumV\n", name, (unsigned long)open, (unsigned long)up, (unsigned long)down);
}
void lineMeasure() {
  running = false; ready = false;
  if (readerLinesOn) { readerSerial.end(); readerLinesOn = false; }
  measureOne(RFID_RX, "pin6(reader TXO)");
  measureOne(RFID_TX, "pin4(reader RXI)");
  pinMode(RFID_TX, INPUT); pinMode(RFID_RX, INPUT);
  io.println("MEAS done");
}

void waveProbe() {
  running = false; ready = false;
  if (readerLinesOn) { readerSerial.end(); readerLinesOn = false; }
  static uint16_t v[600];
  pinMode(RFID_RX, INPUT);
  analogReadMilliVolts(RFID_RX);                       // ADC 준비
  uint32_t idle = 0; for (int i = 0; i < 16; ++i) idle += analogReadMilliVolts(RFID_RX); idle /= 16;
  readerSerial.begin(115200, SERIAL_8N1, -1, RFID_TX);  // 보내는 쪽만 잡음
  delay(20);
  const uint8_t ver[] = {0xFF, 0x00, 0x03, 0x1D, 0x0C};
  readerSerial.write(ver, sizeof(ver)); readerSerial.flush();
  const uint32_t t0 = micros();
  for (int i = 0; i < 600; ++i) v[i] = analogReadMilliVolts(RFID_RX);
  const uint32_t dt = micros() - t0;
  readerSerial.end(); pinMode(RFID_TX, INPUT);
  uint16_t mn = 65535, mx = 0; int lo = 0, hi = 0, edges = 0; bool st = v[0] > (idle / 2 + 50);
  for (int i = 0; i < 600; ++i) {
    if (v[i] < mn) mn = v[i]; if (v[i] > mx) mx = v[i];
    bool now = v[i] > (idle / 2 + 50);
    if (now) ++hi; else ++lo;
    if (now != st) { ++edges; st = now; }
  }
  io.printf("WAVE idle=%lumV min=%umV max=%umV edges=%d low_samples=%d of 600 in %luus\n", (unsigned long)idle, mn, mx, edges, lo, (unsigned long)dt);
}

void handleCommand() {
  command[commandLength] = 0;
  const char c0 = command[0];
  long val = strtol(command + 1, nullptr, 10);
  if (c0 == '1' && commandLength == 1) firstPixelTest();
  else if (c0 == 'c' && commandLength == 1) chase();
  else if (c0 == 'n') { if (val >= 1 && val <= MAX_PIX) { clearAll(); nPix = MAX_PIX; showLeds(); nPix = uint16_t(val); io.printf("# 칸 수 %u\n", nPix); } else io.printf("# n1..n%u\n", MAX_PIX); }
  else if (c0 == 'b') { if (val >= 0 && val <= 100) { bright = uint8_t(val); showLeds(); io.printf("# 밝기 %u%%\n", bright); } else io.println("# b0..b100"); }
  else if (c0 == 'q') { if (val >= 0 && val <= 5) { order = uint8_t(val); showLeds(); io.printf("# 색 순서 %s\n", ORD_NAME[order]); } else io.println("# q0..q5"); }
  else if (commandLength == 1 && (c0 == 'r' || c0 == 'g' || c0 == 'u' || c0 == 'w' || c0 == 'o')) {
    manual = (c0 != 'o');
    if (c0 == 'r') fillAll(255, 0, 0); else if (c0 == 'g') fillAll(0, 255, 0); else if (c0 == 'u') fillAll(0, 0, 255); else if (c0 == 'w') fillAll(255, 255, 255); else { clearAll(); fxLevel = 0; }
    showLeds(); io.printf("# 전체 %s, 밝기 %u%%\n", c0 == 'r' ? "빨강" : c0 == 'g' ? "초록" : c0 == 'u' ? "파랑" : c0 == 'w' ? "흰색" : "끔", bright);
  }
  else if (c0 == 'a' && commandLength == 1) { autoFx = !autoFx; manual = false; if (!autoFx) { clearAll(); showLeds(); fxLevel = 0; } io.printf("# 태그 연출 %s\n", autoFx ? "켬" : "끔"); }
  else if (c0 == 'l' && commandLength == 1) { manual = true; fillAll(FX_R, FX_G, FX_B); showLeds(); io.println("# LED steady pompo warm white; brightness unchanged"); }
  else if (c0 == 'v' && commandLength == 1) { verbose = !verbose; io.printf("# 읽힐 때마다 보기 %s\n", verbose ? "켬" : "끔"); }
  else if (c0 == 's' && commandLength == 1) { wantReading = true; rfFaultLatched = false; lastWatchdogTry = millis(); if (!ready) initializeReader(); startReading(); }
  else if (c0 == 'x' && commandLength == 1 && !readerLinesOn) { wantReading = false; io.println("# 리더 연결 안 됨"); }
  else if (c0 == 'x' && commandLength == 1) { wantReading = false; stopRF(); reader.getVersion(); if (ack("STOP VERSION")) reportTemperature(); io.println("# 읽기 멈춤"); }
  else if (c0 == 'i' && commandLength == 1) { wantReading = true; rfFaultLatched = false; lastWatchdogTry = millis(); initializeReader(); startReading(); }
  else if (c0 == 'z' && commandLength == 1) recoverReaderLink();
  else if (c0 == 'y' && commandLength == 2 && (val == 0 || val == 1)) {
    if (readerLinesOn) stopRF();
    dutyCycleEnabled = val == 1;
    wantReading = true; rfFaultLatched = false; lastWatchdogTry = millis();
    if (!ready) initializeReader();
    startReading();
  }
  else if (c0 == 'd' && commandLength == 1) lineDiag();
  else if (c0 == 'm' && commandLength == 1) lineMeasure();
  else if (c0 == 'k' && commandLength == 1) waveProbe();
  else if (c0 == 'p') { if (val >= 0 && val <= 27 && commandLength > 1) { powerCdbm = int16_t(val * 100); wantReading = true; rfFaultLatched = false; lastWatchdogTry = millis(); initializeReader(); startReading(); } else io.println("# p0..p27"); }
  else if (c0 == 'e' && commandLength == 2 && val >= 0 && val <= 2) {
    if (!readerLinesOn || !ready) io.println("# 리더 연결 안 됨: 전력 모드는 연결된 뒤 e0..e2");
    else { const bool was = running; if (was) stopRF(); readerPowerMode = uint8_t(val); applyPowerMode(); if (was || wantReading) startReading(); }
  }
  else if (c0 == 't' && commandLength >= 2 && (val == 0 || (val >= 30 && val <= 999))) {
    tempLogMs = uint32_t(val) * 1000; lastTempLog = millis();
    io.printf("# 온도 기록 %s (%ld초마다, 태그 없을 때만 읽기를 2초쯤 끊음)\n", val ? "켬" : "끔", val);
  }
  else if (c0 == 'f' && commandLength >= 2 && val >= 0 && val <= 100) {
    fanPct = uint8_t(val); fanAuto = false; applyFan();
    io.printf("# FAN 수동 %u%% %s\n", fanPct, fanSave() ? "저장됨" : "저장 실패"); fanReport();
  }
  else if (c0 == 'F' && commandLength == 1) fanReport();
  else if (c0 == 'F' && commandLength == 2 && (val == 0 || val == 1)) {
    fanAuto = val == 1;
    if (fanAuto) { fanAutoRun = fanOut > 0; fanDecide("(자동 켬)"); lastTempLog = 0; }   // 곧바로 온도 확인
    applyFan();
    io.printf("# FAN %s %s\n", fanAuto ? "자동" : "수동", fanSave() ? "저장됨" : "저장 실패"); fanReport();
  }
  else if ((c0 == 'H' || c0 == 'L') && commandLength >= 2) {
    const bool on = c0 == 'H';
    if (on ? (val < 30 || val > 100 || val <= fanOffC) : (val < 20 || val > 95 || val >= fanOnC))
      io.printf("# FAN ERROR %s: 켜는 온도(H %u)가 끄는 온도(L %u)보다 높아야 함. H30..H100, L20..L95\n", on ? "H" : "L", fanOnC, fanOffC);
    else {
      (on ? fanOnC : fanOffC) = uint8_t(val); fanDecide("(온도 설정 바뀜)");
      io.printf("# FAN %s %ldC %s\n", on ? "켜는 온도" : "끄는 온도", val, fanSave() ? "저장됨" : "저장 실패"); fanReport();
    }
  }
  else if (c0 == 'T' && commandLength >= 3 && val >= 10 && val <= 600) {
    fanCheckS = uint16_t(val);
    io.printf("# FAN 온도 확인 %u초마다 %s\n", fanCheckS, fanSave() ? "저장됨" : "저장 실패"); fanReport();
  }
  else help();
  commandLength = 0;
}

void setup() {
  pinMode(FAN_PIN, OUTPUT); digitalWrite(FAN_PIN, HIGH);   // 켜지자마자 팬 돔 (저장값은 loadPower 에서 적용)
  readerSerial.onReceiveError([](hardwareSerial_error_t error) { ++rxUartErrors; });
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);               // 랩탑 창을 닫아도 멈추지 않게
  Serial0.begin(115200);                  // COM 포트 칩 쪽 USB-C
  busSerial.begin(115200, SERIAL_8N1, BUS_RX, BUS_TX);   // 통신 모듈
  gpio_pullup_en((gpio_num_t)BUS_RX);     // 통신 모듈을 아직 안 물렸을 때 잡음이 명령으로 안 들어오게
  ledOk = rmtInit(LED_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);
  clearAll(); uint16_t keep = nPix; nPix = MAX_PIX; showLeds(); nPix = keep;   // 켜질 때 전체 끔
  pinMode(RFID_TX, INPUT); pinMode(RFID_RX, INPUT);   // 리더 선은 initializeReader 에서 잡음
  delay(800);
  io.println("# 푸빌라 손 책상 시험. LED DIN=16번, 태그 리더 4번->RXI / TXO->6번, 통신 모듈 17번->RX / TX->18번, 팬 모듈 PWM=15번. h = 도움말");
  if (!ledOk) io.println("# ERROR LED 출력 준비 실패");
  else io.println("# LED RMT ready: original output restored");
  loadPower();
  initializeReader();
  startReading();
  wantReading = true; lastWatchdogTry = millis();   // 켜질 때 리더가 아직 대답을 못 해도 loop 에서 다시 시도
  help();
}

// 통신선으로 들어온 줄: 글자 하나 + 숫자 3자리까지만 명령으로 받음 (되돌아온 자기 글은 버림)
static char busCmd[8];
static uint8_t busLength = 0;
static bool busTooLong = false;
void pollBus() {
  while (busSerial.available()) {
    const char c = char(busSerial.read());
    if (c == '\n' || c == '\r') {
      bool ok = !busTooLong && busLength >= 1 && busLength <= 4 && strchr("1cnbqrguwoavsxiphetfFHLT", busCmd[0]) != nullptr;
      for (uint8_t i = 1; ok && i < busLength; ++i) if (busCmd[i] < '0' || busCmd[i] > '9') ok = false;
      if (ok) { memcpy(command, busCmd, busLength); commandLength = busLength; handleCommand(); }
      busLength = 0; busTooLong = false;
    } else if (busLength < sizeof(busCmd)) busCmd[busLength++] = c;
    else busTooLong = true;
  }
}

void loop() {
  pollBus();
  while (io.available()) {
    char c = io.read();
    if (c == '\n' || c == '\r') { if (commandLength) handleCommand(); }
    else if (commandLength < sizeof(command) - 1) command[commandLength++] = c;
    else { commandLength = 0; io.println("# 명령이 너무 김"); }
  }
  const uint32_t now = millis();
  if (running && reader.check()) {
    const uint16_t length = uint16_t(reader.msg[1]) + 7;
    if (length <= MAX_MSG_SIZE && length >= 7) {
      uint8_t type = reader.parseResponse();
      ++rxFrames; lastFrameMs = now;
      if (type == ERROR_CORRUPT_RESPONSE) ++rxBadCrc;
      if (type == RESPONSE_IS_TAGFOUND && length >= 35) {
        const uint16_t dataBits = (uint16_t(reader.msg[24]) << 8) | reader.msg[25];
        const uint16_t dataBytes = (dataBits + 7) / 8;
        if (29 + dataBytes <= length - 2) {
          const uint16_t epcBits = (uint16_t(reader.msg[27 + dataBytes]) << 8) | reader.msg[28 + dataBytes];
          if (epcBits >= 32 && epcBits % 8 == 0) {
            const uint16_t epcBytes = epcBits / 8 - 4, start = 31 + dataBytes;
            if (epcBytes && start + epcBytes + 4 <= length && epcBytes * 2 < sizeof(lastEpc)) {
              char epc[64]; for (uint16_t i = 0; i < epcBytes; ++i) sprintf(epc + i * 2, "%02X", reader.msg[start + i]);
              ++tagCount; lastTag = now;
              ++rxTags;
              if (thermalPaused) { thermalPaused = false; io.println("# THERMAL RECOVERED: tag reading resumed"); }
              if (!tagPresent || strcmp(epc, lastEpc) != 0) { strcpy(lastEpc, epc); tagPresent = true; io.printf("TAG_ON,%s,rssi=%d\n", epc, reader.getTagRSSI()); }
              else if (verbose) io.printf("%lu,TAG,%s,%d\n", (unsigned long)now, epc, reader.getTagRSSI());
            }
          }
        }
      } else if (type == RESPONSE_IS_TEMPTHROTTLE) {
        ++rxThermal;
        // The module itself suppresses RF while too hot and resumes after
        // cooling. Do not turn a transient protection event into a latched
        // disconnected state by issuing stopRF() and clearing ready.
        if (!thermalPaused || now - lastThermalNotice >= 5000) {
          io.println("# THERMAL WAIT: reader RF protection active; automatic resume enabled");
          lastThermalNotice = now;
        }
        thermalPaused = true;
        lastThermalEvent = now;
        // 과열 알림이 오면 쉬는 시간을 한 단계 늘려 더 식힘 (1분에 한 단계까지만)
        if (dutyCycleEnabled && thermalLevel < 2 && (lastLevelChange == 0 || now - lastLevelChange >= LEVEL_UP_MIN_MS)) levelUpPending = true;
      } else if (type == RESPONSE_IS_HIGHRETURNLOSS) {
        ++rfFaultCount;
        if (rfFaultStreak < 10) ++rfFaultStreak;
        io.printf("# RF_FAULT type=%u count=%u; 읽기 멈춤, %u초 뒤 다시 시도\n", type, rfFaultCount, unsigned(rfFaultWaitMs() / 1000));
        stopRF(); ready = false; rfFaultLatched = true; rfFaultAt = now;
      }
    }
  }
  // 발열 단계 올림: 읽기를 잠깐 멈췄다가 더 긴 쉬는 시간으로 다시 시작. 실패하면 아래 감시가 다시 살림
  if (levelUpPending && running) {
    levelUpPending = false; ++thermalLevel; lastLevelChange = now;
    io.printf("# THERMAL BACKOFF level=%u: off=%ums (출력은 그대로)\n", thermalLevel, rfOffMs());
    stopRF(); startReading();
  }
  // 10분 동안 과열 알림이 없고 태그도 없을 때 한 단계씩 원래 주기로 되돌림
  if (thermalLevel > 0 && running && !tagPresent && now - lastThermalEvent >= LEVEL_DOWN_MS && now - lastLevelChange >= LEVEL_DOWN_MS) {
    --thermalLevel; lastLevelChange = now;
    io.printf("# THERMAL BACKOFF level=%u: off=%ums 로 되돌림\n", thermalLevel, rfOffMs());
    stopRF(); startReading();
  }
  // 읽는 중인데 리더에서 아무 글도 안 오면(전원 순간 끊김 등) 멈춘 것으로 보고 다시 연결하게 함
  if (running && now - lastFrameMs >= STALE_MS) {
    io.println("# READER SILENT: 20초 동안 응답 없음, 다시 연결 시도");
    running = false; ready = false; tagPresent = false;
  }
  // 안테나 보호로 멈춘 경우: 5분 쉬고 다시 시도. 또 걸리면 다시 5분 쉼 (출력은 그대로)
  if (rfFaultStreak > 0 && running && !rfFaultLatched && rfFaultRetryAt != 0 && now - rfFaultRetryAt >= RF_FAULT_CLEAR_MS) { rfFaultStreak = 0; rfFaultRetryAt = 0; }
  if (wantReading && !running && rfFaultLatched && now - rfFaultAt >= rfFaultWaitMs()) {
    rfFaultLatched = false; lastWatchdogTry = now; rfFaultRetryAt = now ? now : 1;
    io.printf("# RF_FAULT RETRY count=%u: 리더 다시 연결\n", rfFaultCount);
    initializeReader(); startReading();
  }
  // 읽기를 원하는데 멈춰 있으면 30초마다 다시 연결 (안테나 보호로 멈춘 동안은 위에서 5분 간격으로 처리)
  if (wantReading && !running && !rfFaultLatched && now - lastWatchdogTry >= WATCHDOG_RETRY_MS) {
    lastWatchdogTry = now;
    io.println("# WATCHDOG: 리더 다시 연결");
    initializeReader(); startReading();
  }
  if (tagPresent && now - lastTag >= tagGoneMs()) { tagPresent = false; io.println("TAG_OFF"); }
  // 온도 기록(t)·자동 팬(T): 태그가 없을 때만 읽기를 잠깐 멈추고 온도를 물은 뒤 바로 다시 읽음
  uint32_t tempEvery = tempLogMs;
  if (fanAuto && (!tempEvery || uint32_t(fanCheckS) * 1000 < tempEvery)) tempEvery = uint32_t(fanCheckS) * 1000;
  if (tempEvery && ready && !running && readerLinesOn && now - lastTempLog >= tempEvery) {
    lastTempLog = now;
    reader.getVersion();
    if (reader.msg[0] == ALL_GOOD && reader.msg[3] == 0 && reader.msg[4] == 0) reportTemperature();
  }
  if (tempEvery && running && !tagPresent && now - lastTempLog >= tempEvery) {
    lastTempLog = now;
    stopRF(); reader.getVersion();
    if (reader.msg[0] == ALL_GOOD && reader.msg[3] == 0 && reader.msg[4] == 0) reportTemperature();
    else io.println("# READER TEMPERATURE unavailable; reading settings unchanged");
    startReading();
    if (!running) {                       // 11/24: 온도 읽은 직후 START 가 0405 로 거절된 적 있음 -> 설정을 다시 잡고 한 번 더
      io.println("# 온도 기록 뒤 읽기 시작 실패 -> 리더 설정 다시 잡고 시작");
      initializeReader();
      startReading();
    }
    lastFrameMs = millis();
  }
  if (fanAuto && !fanAutoRun && readerTempAge() > 2UL * fanCheckS + 15) fanDecide("");
  if (now - lastHealth >= 10000) {
    lastHealth = now;
    io.printf("# HEALTH frames=%lu bad_crc=%lu uart_errors=%lu tags=%lu thermal=%lu running=%u level=%u rf_fault=%u pmode=%u fan=%u fan_mode=%s fan_on=%u fan_off=%u temp=%d temp_age=%ld\n",
              (unsigned long)rxFrames, (unsigned long)rxBadCrc, (unsigned long)rxUartErrors,
              (unsigned long)rxTags, (unsigned long)rxThermal, running, thermalLevel, rfFaultCount, readerPowerMode, fanOut,
              fanAuto ? "auto" : "manual", fanOnC, fanOffC, readerTempAt ? int(readerTempC) : -1, readerTempAt ? long(readerTempAge()) : -1L);
  }
  if (running && now - lastReport >= 1000) {
    if (verbose) io.printf("# 1초 동안 %lu 번 읽힘\n", (unsigned long)tagCount);
    tagCount = 0; lastReport = now;
  }
  // 태그 연출: 올리면 0.6초에 걸쳐 켜지고, 내리면 꺼짐 (폼포와 같은 전구색)
  if (autoFx && !manual && now - lastFx >= 20) {
    lastFx = now;
    int16_t target = tagPresent ? 255 : 0;
    if (fxLevel != target) {
      fxLevel += (target > fxLevel) ? 8 : -8;
      if (fxLevel > 255) fxLevel = 255; if (fxLevel < 0) fxLevel = 0;
      fillAll(uint8_t(fxLevel * FX_R / 255), uint8_t(fxLevel * FX_G / 255), uint8_t(fxLevel * FX_B / 255));
      showLeds();
    }
  }
  if (!running) delay(1);
  // Also refresh steady/off frames so powering the strip on later cannot
  // leave it waiting indefinitely for the next tag transition.

}
