// 푸빌라 손 — RC522(13.56 MHz NFC) 리더 판 (2026-11-30)
// M7E(UHF) 발열 때문에 리더를 RC522 로 바꾼 판. LED·통신선·브리지로 가는 글 형식은 hand_bench_test 와 같음
// 배선 (RC522 는 3.3V 만. 5V 넣지 말 것)
//   RC522 3.3V -> 보드 3V3, GND -> GND
//   RC522 SCK -> 4번, MISO -> 5번, MOSI -> 6번, SDA -> 7번, RST -> 15번, IRQ 는 비움
//   (11/30 사용자 요청: M7E 때 단자에 물려 있던 4번·6번 선과 GND 선을 그대로 씀. 11/3 rc522-magnet-test 와 같은 핀)
//   LED DIN 16번, 통신 모듈 17번->RX / TX->18번 은 그대로
// 태그 = NFC(MIFARE·NTAG). 태그 UID 를 TAG_ON,<UID>,rssi=0 으로 보냄 (RC522 는 세기 값이 없어서 0)
// 읽기 처리·자동 복구는 rc522-magnet-test v2.0 (11/3~4 시험판)에서 가져옴
#include <Arduino.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Preferences.h>

constexpr uint8_t RC_SCK = 4, RC_MISO = 5, RC_MOSI = 6, RC_SS = 7, RC_RST = 15;
constexpr uint8_t LED_PIN = 16, BUS_TX = 17, BUS_RX = 18;
HardwareSerial busSerial(2);            // 통신 모듈 (RS485)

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

// ---------------- LED 띠 (WS2811) — hand_bench_test 와 같음 ----------------
static rmt_data_t sym[MAX_PIX * 24];
static uint8_t px[MAX_PIX][3];
uint16_t nPix = 200;
uint8_t bright = 100;
uint8_t order = 0;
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
        sym[k].level0 = 1; sym[k].duration0 = one ? 9 : 3;
        sym[k].level1 = 0; sym[k].duration1 = one ? 3 : 9;
        ++k;
      }
    }
  }
  rmtWrite(LED_PIN, sym, k, RMT_WAIT_FOR_EVER);
  delayMicroseconds(400);
}
void fillAll(uint8_t r, uint8_t g, uint8_t b) { for (uint16_t i = 0; i < MAX_PIX; ++i) { px[i][0] = r; px[i][1] = g; px[i][2] = b; } }
void clearAll() { fillAll(0, 0, 0); }

// ---------------- RC522 ----------------
MFRC522 rfid(RC_SS, RC_RST);
Preferences prefs;                       // 이름공간 "hand-rc522" (M7E 의 "hand-reader" 는 건드리지 않음)
constexpr uint32_t INTERVAL_MS = 100;    // 0.1초마다 한 번 묻기
constexpr uint32_t TAG_GONE_MS = 1500;   // 1.5초 동안 안 읽히면 치워진 것으로 봄
constexpr uint32_t HEALTH_EVERY = 50;    // 약 5초마다 설정 풀림 확인
constexpr uint32_t IDLE_REINIT = 1200;   // 약 2분 안 읽히면 한 번 다시 초기화
bool running = true, verbose = false;
uint32_t attempts = 0, reads = 0, readerErrors = 0, reinits = 0, missStreak = 0, nextSample = 0;
uint32_t lastTag = 0;
bool tagPresent = false;
char lastUid[24] = "";
byte factoryCw = 0x20, factoryGsN = 0x88, version = 0;

// 송신 세기 단계 (g0..g4, 저장됨). 0 = 기판 원래 값, 1 = 송신 최대(기본), 2~4 = 송신 최대 + 수신 증폭 38/43/48 dB
constexpr uint8_t RANGE_LEVELS = 5, RANGE_DEFAULT = 1;
const byte RANGE_GAIN[RANGE_LEVELS] = {MFRC522::RxGain_33dB, MFRC522::RxGain_33dB, MFRC522::RxGain_38dB, MFRC522::RxGain_43dB, MFRC522::RxGain_48dB};
uint8_t rangeLevel = RANGE_DEFAULT;

const MFRC522::PCD_Register WATCHED[] = {MFRC522::TModeReg, MFRC522::TPrescalerReg, MFRC522::TReloadRegH, MFRC522::TReloadRegL,
  MFRC522::TxASKReg, MFRC522::ModeReg, MFRC522::TxModeReg, MFRC522::RxModeReg, MFRC522::ModWidthReg,
  MFRC522::CWGsPReg, MFRC522::GsNReg, MFRC522::RFCfgReg};
const char *const WATCHED_NAMES[] = {"TMode", "TPrescaler", "TReloadH", "TReloadL", "TxASK", "Mode", "TxMode", "RxMode", "ModWidth", "CWGsP", "GsN", "RFCfg"};
constexpr size_t WATCHED_COUNT = sizeof(WATCHED) / sizeof(WATCHED[0]);
constexpr size_t WATCHED_BASE = 9;
byte watchedExpected[WATCHED_COUNT];

void applyRange(uint8_t level) {
  rangeLevel = level;
  const byte cw = level == 0 ? factoryCw : 0x3F;
  const byte gsn = level == 0 ? factoryGsN : (factoryGsN & 0x0F) | 0xF0;
  rfid.PCD_WriteRegister(MFRC522::CWGsPReg, cw);
  rfid.PCD_WriteRegister(MFRC522::GsNReg, gsn);
  rfid.PCD_SetAntennaGain(RANGE_GAIN[level]);
  const bool ok = (rfid.PCD_ReadRegister(MFRC522::CWGsPReg) & 0x3F) == (cw & 0x3F) && rfid.PCD_ReadRegister(MFRC522::GsNReg) == gsn &&
                  rfid.PCD_GetAntennaGain() == RANGE_GAIN[level];
  const uint8_t db[] = {33, 33, 38, 43, 48};
  io.printf("# RC522 RANGE level=%u tx=%s rx=%udB verified=%s\n", level, level ? "max" : "default", db[level], ok ? "yes" : "NO");
  for (size_t i = WATCHED_BASE; i < WATCHED_COUNT; i++) watchedExpected[i] = rfid.PCD_ReadRegister(WATCHED[i]);
}

void initReader() {
  pinMode(RC_RST, OUTPUT); digitalWrite(RC_RST, LOW); delay(10); digitalWrite(RC_RST, HIGH); delay(50);
  rfid.PCD_Init();
  pinMode(RC_RST, OUTPUT); digitalWrite(RC_RST, HIGH);   // 라이브러리가 RST 를 떠 있게 두는 것 막음 (11/4 설정 풀림 원인 후보)
  delay(50);
  for (size_t i = 0; i < WATCHED_BASE; i++) watchedExpected[i] = rfid.PCD_ReadRegister(WATCHED[i]);
}

void reinitReader(const char *reason) {
  initReader();
  applyRange(rangeLevel);
  reinits++;
  io.printf("# RC522 REINIT count=%lu reason=%s\n", (unsigned long)reinits, reason);
}

const char *registerDrift() {
  static char why[48];
  for (size_t i = 0; i < WATCHED_COUNT; i++) {
    const byte v = rfid.PCD_ReadRegister(WATCHED[i]);
    if (v != watchedExpected[i]) { snprintf(why, sizeof(why), "%s=%02X_expected_%02X", WATCHED_NAMES[i], v, watchedExpected[i]); return why; }
  }
  if ((rfid.PCD_ReadRegister(MFRC522::TxControlReg) & 0x03) != 0x03) return "antenna_off";
  return nullptr;
}

void reportVersion() {
  version = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  const char *kind = version == 0x91 ? "정품 v1.0" : version == 0x92 ? "정품 v2.0" : version == 0x88 ? "호환칩 FM17522" :
                     version == 0x82 ? "호환칩 0x82 (11/3 시험에서 잘 안 읽힌 종류)" : (version == 0x00 || version == 0xFF) ? "응답 없음: 3.3V·GND·SPI 선 확인" : "모르는 버전";
  io.printf("# RC522 VERSION 0x%02X %s\n", version, kind);
}

// 한 번 묻기: 깨우기 -> UID 읽기 -> 쉬게 하기. 읽으면 true
bool pollOnce(char *uid) {
  byte atqa[2] = {}; byte atqaSize = sizeof(atqa);
  bool selected = false;
  MFRC522::StatusCode halt = MFRC522::STATUS_ERROR;
  const MFRC522::StatusCode wake = rfid.PICC_WakeupA(atqa, &atqaSize);
  if (wake == MFRC522::STATUS_OK || wake == MFRC522::STATUS_COLLISION) {
    if (rfid.PICC_Select(&rfid.uid) == MFRC522::STATUS_OK) {
      selected = true;
      for (byte i = 0; i < rfid.uid.size && i < 10; i++) sprintf(uid + 2 * i, "%02X", rfid.uid.uidByte[i]);
      halt = rfid.PICC_HaltA();
    }
  }
  rfid.PCD_StopCrypto1();
  if (!selected || halt != MFRC522::STATUS_OK) { rfid.PCD_AntennaOff(); delay(5); rfid.PCD_AntennaOn(); delay(5); }
  return selected;
}

// ---------------- 연출 — hand_bench_test 와 같음 ----------------
const uint8_t FX_R = 255, FX_G = 169, FX_B = 87;
bool autoFx = true;
int16_t fxLevel = 0;
uint32_t lastFx = 0, lastHealth = 0;
bool manual = false;
// 리더 자리 표시 (2026-11-30): 평소엔 띠 한쪽 끝 markN 칸만 켜 둠(깜빡임 없음),
// 태그가 읽히면 그 끝에서 반대쪽으로 약 0.6초에 번져 전체가 켜지고, 떼면 약 1.2초에 표시 칸으로 줄어듦
uint16_t markN = 20;                     // m0..m200 (저장). 0 = 평소 전부 끔
bool markAtEnd = true;                   // k1 = 띠 끝 쪽(마지막 칸), k0 = 처음 쪽(첫 칸)
int32_t reach = 0;                       // 표시 끝에서부터 켜진 칸 수 x 16 (가장자리를 부드럽게)
bool fxDirty = true;
void drawReach() {
  const int32_t full = reach / 16, frac = reach % 16;
  for (uint16_t j = 0; j < nPix; ++j) {
    const uint16_t i = markAtEnd ? nPix - 1 - j : j;   // j = 표시 끝에서 센 거리
    const uint16_t lvl = j < full ? 16 : j == full ? frac : 0;
    px[i][0] = FX_R * lvl / 16; px[i][1] = FX_G * lvl / 16; px[i][2] = FX_B * lvl / 16;
  }
  for (uint16_t i = nPix; i < MAX_PIX; ++i) { px[i][0] = px[i][1] = px[i][2] = 0; }
  showLeds();
}

char command[24];
size_t commandLength = 0;

void help() {
  io.printf("# LED RMT ready=%u pixels=%u brightness=%u\n", ledOk, nPix, bright);
  io.printf("# RC522 STATE version=0x%02X range=%u reinits=%lu\n", version, rangeLevel, (unsigned long)reinits);
  io.println("# ---- LED ----  1 = 첫 칸 색 순서   q0..q5 = 색 순서   c = 한 칸씩   n200 = 칸 수   b100 = 밝기");
  io.println("# r g u w = 전체 빨강 초록 파랑 흰색   o = 색 끄고 표시로 돌아감   a = 태그 연출 켬/끔   l = 연출 색으로 켬");
  io.printf("# 리더 자리 표시: m20 = 한쪽 끝 20칸(지금 %u, m0 = 끔)   k1 = 끝 쪽 / k0 = 처음 쪽(지금 %s)   둘 다 저장됨\n", markN, markAtEnd ? "끝" : "처음");
  io.println("# ---- 태그(RC522) ----  s = 읽기 시작   x = 멈춤   i = 리더 다시 초기화   g0..g4 = 송신 세기 단계(저장)   v = 읽힐 때마다 보기");
  io.printf("# 지금: 칸 %u, 밝기 %u%%, 색 순서 %s, 연출 %s, 리더 %s\n", nPix, bright, ORD_NAME[order], autoFx ? "켬" : "끔", running ? "읽는 중" : "멈춤");
}

void firstPixelTest() {
  const char *name[3] = {"빨강", "초록", "파랑"};
  manual = true;
  for (uint8_t c = 0; c < 3; ++c) { clearAll(); px[0][c] = 255; showLeds(); io.printf("# 지금 첫 칸에 보내는 색: %s\n", name[c]); delay(1800); }
  clearAll(); showLeds();
}
void chase() {
  manual = true;
  for (uint16_t i = 0; i < nPix; ++i) {
    clearAll(); px[i][0] = 255; px[i][1] = 255; px[i][2] = 255; showLeds();
    if ((i + 1) % 5 == 0 || i + 1 == nPix) io.printf("# %u 번째 칸\n", i + 1);
    delay(120);
  }
  clearAll(); showLeds();
}

void handleCommand() {
  command[commandLength] = 0;
  const char c0 = command[0];
  long val = strtol(command + 1, nullptr, 10);
  if (c0 == '1' && commandLength == 1) firstPixelTest();
  else if (c0 == 'c' && commandLength == 1) chase();
  else if (c0 == 'n') { if (val >= 1 && val <= MAX_PIX) { clearAll(); nPix = MAX_PIX; showLeds(); nPix = uint16_t(val); fxDirty = true; io.printf("# 칸 수 %u\n", nPix); } else io.printf("# n1..n%u\n", MAX_PIX); }
  else if (c0 == 'b') { if (val >= 0 && val <= 100) { bright = uint8_t(val); showLeds(); io.printf("# 밝기 %u%%\n", bright); } else io.println("# b0..b100"); }
  else if (c0 == 'q') { if (val >= 0 && val <= 5) { order = uint8_t(val); showLeds(); io.printf("# 색 순서 %s\n", ORD_NAME[order]); } else io.println("# q0..q5"); }
  else if (commandLength == 1 && (c0 == 'r' || c0 == 'g' || c0 == 'u' || c0 == 'w' || c0 == 'o')) {
    manual = (c0 != 'o');
    if (c0 == 'r') fillAll(255, 0, 0); else if (c0 == 'g') fillAll(0, 255, 0); else if (c0 == 'u') fillAll(0, 0, 255); else if (c0 == 'w') fillAll(255, 255, 255); else { clearAll(); fxDirty = true; }   // o = 색 명령 끝내고 표시·연출로 돌아감
    showLeds(); io.printf("# 전체 %s, 밝기 %u%%\n", c0 == 'r' ? "빨강" : c0 == 'g' ? "초록" : c0 == 'u' ? "파랑" : c0 == 'w' ? "흰색" : "끔", bright);
  }
  else if (c0 == 'g' && commandLength == 2 && val >= 0 && val < RANGE_LEVELS) { applyRange(uint8_t(val)); prefs.putUChar("range", rangeLevel); }
  else if (c0 == 'm' && commandLength >= 2) {
    if (val >= 0 && val <= MAX_PIX) { markN = uint16_t(val); prefs.putUShort("mark", markN); manual = false; fxDirty = true; io.printf("# 리더 자리 표시 %u칸 (%s 쪽), 저장됨\n", markN, markAtEnd ? "끝" : "처음"); }
    else io.printf("# m0..m%u\n", MAX_PIX);
  }
  else if (c0 == 'k' && commandLength == 2 && (val == 0 || val == 1)) { markAtEnd = val == 1; prefs.putBool("markEnd", markAtEnd); manual = false; fxDirty = true; io.printf("# 리더 자리 표시 %s 쪽, 저장됨\n", markAtEnd ? "끝" : "처음"); }
  else if (c0 == 'a' && commandLength == 1) { autoFx = !autoFx; manual = false; fxDirty = true; if (!autoFx) { clearAll(); showLeds(); reach = 0; } io.printf("# 태그 연출 %s\n", autoFx ? "켬" : "끔"); }
  else if (c0 == 'l' && commandLength == 1) { manual = true; fillAll(FX_R, FX_G, FX_B); showLeds(); io.println("# LED steady pompo warm white; brightness unchanged"); }
  else if (c0 == 'v' && commandLength == 1) { verbose = !verbose; io.printf("# 읽힐 때마다 보기 %s\n", verbose ? "켬" : "끔"); }
  else if (c0 == 's' && commandLength == 1) { running = true; io.println("# READING"); }
  else if (c0 == 'x' && commandLength == 1) { running = false; io.println("# 읽기 멈춤"); }
  else if (c0 == 'i' && commandLength == 1) { reinitReader("manual"); reportVersion(); running = true; }
  else if (c0 == 'e' || c0 == 't' || c0 == 'p') io.println("# RC522 판: 출력·전력 모드·온도 명령 없음 (M7E 전용)");
  else help();
  commandLength = 0;
}

static char busCmd[8];
static uint8_t busLength = 0;
static bool busTooLong = false;
void pollBus() {
  while (busSerial.available()) {
    const char c = char(busSerial.read());
    if (c == '\n' || c == '\r') {
      bool ok = !busTooLong && busLength >= 1 && busLength <= 4 && strchr("1cnbqrguwoavsxiphetglmk", busCmd[0]) != nullptr;
      for (uint8_t i = 1; ok && i < busLength; ++i) if (busCmd[i] < '0' || busCmd[i] > '9') ok = false;
      if (ok) { memcpy(command, busCmd, busLength); commandLength = busLength; handleCommand(); }
      busLength = 0; busTooLong = false;
    } else if (busLength < sizeof(busCmd)) busCmd[busLength++] = c;
    else busTooLong = true;
  }
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  Serial0.begin(115200);
  busSerial.begin(115200, SERIAL_8N1, BUS_RX, BUS_TX);
  gpio_pullup_en((gpio_num_t)BUS_RX);
  ledOk = rmtInit(LED_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);
  clearAll(); uint16_t keep = nPix; nPix = MAX_PIX; showLeds(); nPix = keep;
  delay(800);
  io.println("# 푸빌라 손 RC522 판. LED DIN=16번, RC522 SCK=4 MISO=5 MOSI=6 SDA=7 RST=15 (3.3V), 통신 모듈 17번->RX / TX->18번. h = 도움말");
  if (!ledOk) io.println("# ERROR LED 출력 준비 실패");
  prefs.begin("hand-rc522", false);
  rangeLevel = prefs.getUChar("range", RANGE_DEFAULT);
  if (rangeLevel >= RANGE_LEVELS) rangeLevel = RANGE_DEFAULT;
  markN = prefs.getUShort("mark", 20); if (markN > MAX_PIX) markN = 20;
  markAtEnd = prefs.getBool("markEnd", true);
  SPI.begin(RC_SCK, RC_MISO, RC_MOSI, RC_SS);
  initReader();
  reportVersion();
  if (version != 0x00 && version != 0xFF) { factoryCw = rfid.PCD_ReadRegister(MFRC522::CWGsPReg); factoryGsN = rfid.PCD_ReadRegister(MFRC522::GsNReg); }
  applyRange(rangeLevel);
  io.println("# READING");
  help();
  nextSample = millis();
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
  if (running && int32_t(now - nextSample) >= 0) {
    nextSample = now + INTERVAL_MS;
    ++attempts;
    const byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
    if (v == 0x00 || v == 0xFF) {
      ++readerErrors;
      if (attempts % HEALTH_EVERY == 0) { io.println("# ERROR RC522 응답 없음 (3.3V·GND·SPI 선 확인)"); reinitReader("version_00_ff"); }
    } else {
      char uid[24] = "";
      if (pollOnce(uid)) {
        ++reads; missStreak = 0; lastTag = millis();
        if (!tagPresent || strcmp(uid, lastUid) != 0) { strcpy(lastUid, uid); tagPresent = true; io.printf("TAG_ON,%s,rssi=0\n", uid); }
        else if (verbose) io.printf("%lu,TAG,%s\n", (unsigned long)now, uid);
      } else ++missStreak;
      const char *drift = attempts % HEALTH_EVERY == 0 ? registerDrift() : nullptr;
      if (drift) reinitReader(drift);
      else if (missStreak && missStreak % IDLE_REINIT == 0) reinitReader("idle_2min");
    }
  }
  if (tagPresent && millis() - lastTag >= TAG_GONE_MS) { tagPresent = false; io.println("TAG_OFF"); }
  if (now - lastHealth >= 10000) {
    lastHealth = now;
    // 브리지·모니터가 읽는 형식 유지: frames = 묻기 횟수, tags = 읽힘 횟수. thermal·level·pmode 는 RC522 에 없어서 0
    io.printf("# HEALTH frames=%lu bad_crc=0 uart_errors=%lu tags=%lu thermal=0 running=%u level=0 rf_fault=0 pmode=0 reinits=%lu reader=rc522\n",
              (unsigned long)attempts, (unsigned long)readerErrors, (unsigned long)reads, running, (unsigned long)reinits);
  }
  if (autoFx && !manual && now - lastFx >= 20) {
    lastFx = now;
    const int32_t target = int32_t(tagPresent ? nPix : min(markN, nPix)) * 16;
    if (reach != target || fxDirty) {
      const int32_t up = max<int32_t>(16, int32_t(nPix) * 16 / 30), down = max<int32_t>(8, int32_t(nPix) * 16 / 60);
      if (reach < target) reach = min(target, reach + up); else if (reach > target) reach = max(target, reach - down);
      fxDirty = false;
      drawReach();
    }
  }
  delay(1);
}
