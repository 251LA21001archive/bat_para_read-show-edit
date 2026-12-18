/* ==========================================================================
 * AK POWER MONITOR V2
 * ESP32 + ST7735 128x128 TFT + JBD Smart BMS over NimBLE
 * --------------------------------------------------------------------------
 * Retro-futurist industrial instrument UI. 4 pages:
 *   MAIN / TELEMETRY / BATTERY / SYSTEM  (auto-cycle + optional button nav)
 *
 * Design rules honored:
 *   - NO drawing inside BLE callbacks (ring buffer -> parse in loop)
 *   - Checksum + length + field-offset validated JBD frames only
 *   - Non-blocking millis() scheduling, partial redraws, static allocation
 *   - Real telemetry only: unsupported fields render as "--"
 *
 * Hardware config PRESERVED exactly from esp32_c3_pacman_ui.ino:
 *   TFT_CS=5 TFT_RST=4 TFT_DC=2 TFT_BLK=3, HW SPI (SCL=18 SDA=23 VSPI)
 *   JBD service ff00 (fallback fff0), rx ff02, tx ff01
 * ========================================================================== */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <NimBLEDevice.h>
#include "ui_assets.h"

// ---------------------------------------------------------------------------
// HARDWARE CONFIG (unchanged from original firmware)
// ---------------------------------------------------------------------------
#define TFT_CS    5
#define TFT_RST   4
#define TFT_DC    2
#define TFT_BLK   3
// SCL -> GPIO18, SDA -> GPIO23 (Hardware VSPI)

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

// Optional future button navigation. -1 = disabled (compile-time removed).
// Wire button to GND; short press = next page, long press = toggle auto-cycle.
#define BTN_PIN          0

// ---------------------------------------------------------------------------
// TUNING
// ---------------------------------------------------------------------------
#define PAGE_COUNT        4
#define PAGE_DWELL_MS     7000     // auto-advance interval
#define AUTO_RESUME_MS    20000    // resume auto-cycle after manual input
#define UI_TICK_MS        100      // animation / partial-refresh tick
#define POLL_BASIC_MS     1000     // cmd 0x03 basic info
#define POLL_CELL_MS      8000     // cmd 0x04 cell voltages
#define POLL_RSSI_MS      5000
#define STALE_MS          6000     // data-freshness watchdog
#define SCAN_RESTART_MS   6500     // scan watchdog
#define RXBUF_SIZE        512      // BLE byte ring buffer
#define MAX_FRAME         100      // DD CMD ST LEN DATA[..] CHK CHK 77
#define HIST_N            48       // trend samples (~48 s window)

// ---------------------------------------------------------------------------
// PALETTE  (deep navy / charcoal + cyan / teal + amber, aerospace console)
// ---------------------------------------------------------------------------
#define RGB565(r,g,b) ((uint16_t)(((r)&0xF8)<<8)|(((g)&0xFC)<<3)|(((b)&0xF8)>>3))

#define C_BG        RGB565(11, 18, 32)    // deep navy background
#define C_PANEL     RGB565(19, 28, 46)    // charcoal-navy panel
#define C_INNER     RGB565( 8, 12, 22)    // instrument well / graph bg
#define C_LINE      RGB565(31, 46, 71)    // technical border
#define C_CYAN      RGB565( 0,229,255)    // primary accent
#define C_TEAL      RGB565(20,184,166)    // secondary accent
#define C_AMBER     RGB565(255,176,  0)   // warning / power accent
#define C_RED       RGB565(255, 77, 77)   // fault
#define C_GREEN     RGB565(61,220,132)    // charging / OK
#define C_GREEN_DIM RGB565(20,120, 60)    // charge pulse low phase
#define C_TEXT      RGB565(232,238,247)   // primary text
#define C_DIM       RGB565(90,107,133)    // labels / muted text
#define C_ALERTBG   RGB565(52, 12, 20)    // alert banner backdrop

// ---------------------------------------------------------------------------
// DATA MODEL
// ---------------------------------------------------------------------------
struct BatteryData {
  float    voltage   = 0.0f;
  float    current   = 0.0f;
  int      soc       = 0;
  uint16_t remCap    = 0;      // mAh
  uint16_t fullCap   = 0;      // mAh
  uint16_t cycles    = 0;
  uint8_t  prot      = 0;      // protection status bits (cmd 0x03, byte 10)
  uint8_t  version   = 0;
  uint8_t  mos       = 0;      // bit0 charge FET, bit1 discharge FET
  uint8_t  cellCount = 0;
  uint8_t  ntcCount  = 0;
  float    temps[4]  = {0,0,0,0};
  uint8_t  tempCount = 0;
  uint16_t cells[16] = {0};    // mV per cell (cmd 0x04)
  uint8_t  cellCountRx = 0;
  uint32_t lastBasicMs = 0;
  uint32_t lastCellMs  = 0;
  bool     basicValid = false;
  bool     cellValid  = false;
};
BatteryData bat;

struct Diagnostics {
  uint32_t packetsOk  = 0;
  uint32_t chkErr     = 0;
  uint32_t badFmt     = 0;
  uint32_t drops      = 0;
  uint32_t disconnects = 0;
  uint32_t reconnects  = 0;
  int      rssi       = 0;
} diag;

// Ring buffer written by NimBLE task, consumed by loop()
volatile uint16_t rxHead = 0, rxTail = 0;
uint8_t  rxBuf[RXBUF_SIZE];

// Trend history (ring, one sample per valid basic-info packet)
float   histV[HIST_N], histI[HIST_N], histW[HIST_N];
uint8_t histIdx = 0, histCount = 0;

// ---------------------------------------------------------------------------
// BLE STATE
// ---------------------------------------------------------------------------
static NimBLEUUID serviceUUID("ff00");
static NimBLEUUID rxUUID("ff02");
static NimBLEUUID txUUID("ff01");

NimBLEClient*             pClient  = nullptr;
NimBLERemoteCharacteristic* pRxChar = nullptr;
const NimBLEAdvertisedDevice* myDevice = nullptr;

volatile bool doConnect  = false;   // set by scan callback
volatile bool doRescan   = false;   // set by disconnect callback
bool connected = false;

enum BleState : uint8_t { BLE_SCAN, BLE_BACKOFF, BLE_CONNECTING, BLE_CONN };
uint8_t  bleState   = BLE_SCAN;
uint32_t stateMs    = 0;
uint32_t backoffMs  = 1000;
uint8_t  attempts   = 0;
uint32_t lastBasicPoll = 0, lastCellPoll = 0, lastRssiPoll = 0;

// Frame parser state machine
enum : uint8_t { PS_HDR, PS_CMD, PS_ST, PS_LEN, PS_DATA, PS_CHKH, PS_CHKL, PS_TAIL };
uint8_t  psState = PS_HDR, psIdx = 0, psDataLen = 0, psChkH = 0;
uint8_t  psFrame[MAX_FRAME];
uint16_t psSum = 0;

// ---------------------------------------------------------------------------
// UI STATE
// ---------------------------------------------------------------------------
uint8_t  page = 0;
bool     autoCycle = true;
uint32_t pageStartMs = 0, lastInputMs = 0, lastUiMs = 0;
float    displaySoc = 0.0f;         // eased gauge value
bool     fullRedraw = true;
int      lastAlertCode = -1;
bool     lastUiConnected = false;
bool     alertWasDrawn = false;
uint32_t splashMs = 0;
bool     inSplash = true;

const char* PAGE_NAMES[PAGE_COUNT] = { "MAIN", "TELEMETRY", "BATTERY", "SYSTEM" };

// ---------------------------------------------------------------------------
// FUNCTION DECLARATIONS
// ---------------------------------------------------------------------------
void drawSprite(const Sprite& sp, int16_t x, int16_t y, uint16_t color, uint8_t scale = 1);
void panel(int16_t x, int16_t y, int16_t w, int16_t h);
void drawHeader(); void drawHeaderDynamic(); void drawFooter();
void drawAll(bool full); void drawPage(uint8_t p, bool full);
void drawMainPage(bool full); void drawTelemetryPage(bool full);
void drawBatteryPage(bool full); void drawSystemPage(bool full);
void drawGauge(int16_t x, int16_t y, int16_t w, int16_t h, float socf);
void drawSparkline(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color, uint8_t sel);
int  alertCode(); void drawAlert(uint32_t now);
void gotoPage(uint8_t p); void runTransition();
uint16_t socColor(int s, bool charging);
bool isChargingNow(); bool isDischargingNow(); bool dataStale(uint32_t now);
void startScan(); void tryConnect(); void sendCmd(uint8_t cmd);
void bleTask(uint32_t now); void processRx(); void feedByte(uint8_t b);
void parseBasicInfo(uint8_t* d, uint8_t len); void parseCellInfo(uint8_t* d, uint8_t len);
void historyAppend(float v, float i, float w); float histGet(uint8_t sel, int i);
inline uint16_t u16be(const uint8_t* p) { return ((uint16_t)p[0] << 8) | p[1]; }
void drawSplash();
#if BTN_PIN >= 0
void buttonTask(uint32_t now);
#endif

// ---------------------------------------------------------------------------
// JBD PACKET PARSING  (called from loop context only — never from BLE task)
// ---------------------------------------------------------------------------
void historyAppend(float v, float i, float w) {
  histV[histIdx] = v; histI[histIdx] = i; histW[histIdx] = w;
  histIdx = (histIdx + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}
float histGet(uint8_t sel, int i) {
  int idx = (histIdx - histCount + i + HIST_N * 2) % HIST_N;
  return sel == 0 ? histV[idx] : histI[idx];
}

void parseBasicInfo(uint8_t* d, uint8_t len) {
  // Minimum: bytes 0..14 (voltage..ntcCount). SOC offset depends on ntcCount.
  if (len < 15) { diag.badFmt++; return; }
  uint8_t ntc = d[14];

  bat.voltage   = u16be(d + 0) / 100.0f;
  bat.current   = (int16_t)u16be(d + 2) / 100.0f;   // sign convention preserved from original fw
  bat.remCap    = u16be(d + 4);
  bat.fullCap   = u16be(d + 6);
  bat.cycles    = u16be(d + 8);
  bat.prot      = d[10];
  bat.version   = d[11];
  bat.mos       = d[12];
  bat.cellCount = d[13];
  bat.ntcCount  = ntc;

  int avail = (len - 15) / 2;
  int use = ntc < avail ? ntc : avail; if (use > 4) use = 4;
  bat.tempCount = use;
  for (int i = 0; i < use; i++)
    bat.temps[i] = u16be(d + 15 + 2 * i) / 10.0f - 273.1f;   // 0.1 K -> degC

  // SOC sits immediately after the NTC block: offset = 15 + 2*ntc (validated!)
  if (len >= 16 + 2 * (uint16_t)ntc) {
    bat.soc = d[15 + 2 * ntc];
  } else if (bat.fullCap > 0) {
    // Fallback derived from real reported capacities (never simulated):
    bat.soc = (int)((uint32_t)bat.remCap * 100 / bat.fullCap);
  }

  bat.basicValid  = true;
  bat.lastBasicMs = millis();
  diag.packetsOk++;
  historyAppend(bat.voltage, bat.current, bat.voltage * bat.current);
}

void parseCellInfo(uint8_t* d, uint8_t len) {
  // JBD 0x04 response: repeating [cellNo(1), mV(2)] groups
  if (len == 0 || (len % 3) != 0) { diag.badFmt++; return; }
  uint8_t n = len / 3; if (n > 16) n = 16;
  for (uint8_t i = 0; i < n; i++)
    bat.cells[i] = u16be(d + 3 * i + 1);
  bat.cellCountRx = n;
  bat.cellValid   = true;
  bat.lastCellMs  = millis();
}

void feedByte(uint8_t b) {
  switch (psState) {
    case PS_HDR:
      if (b == 0xDD) { psFrame[0] = b; psSum = 0; psState = PS_CMD; }
      break;
    case PS_CMD: psFrame[1] = b; psSum += b; psState = PS_ST;  break;
    case PS_ST:  psFrame[2] = b; psSum += b; psState = PS_LEN; break;
    case PS_LEN:
      psFrame[3] = b; psSum += b; psDataLen = b; psIdx = 0;
      if ((uint16_t)psDataLen + 7 > MAX_FRAME) { psState = PS_HDR; diag.badFmt++; }
      else psState = psDataLen ? PS_DATA : PS_CHKH;
      break;
    case PS_DATA:
      psFrame[4 + psIdx++] = b; psSum += b;
      if (psIdx == psDataLen) psState = PS_CHKH;
      break;
    case PS_CHKH: psChkH = b; psState = PS_CHKL; break;
    case PS_CHKL: psFrame[4 + psDataLen + 1] = b; psState = PS_TAIL; break;
    case PS_TAIL: {
      psState = PS_HDR;
      if (b != 0x77) { diag.badFmt++; break; }
      uint16_t recv = ((uint16_t)psChkH << 8) | psFrame[4 + psDataLen + 1];
      uint16_t calc = (uint16_t)(0x10000 - psSum);          // over CMD..DATA
      if (recv != calc) { diag.chkErr++; break; }
      if (psFrame[2] != 0x00) { diag.badFmt++; break; }      // BMS error status
      if (psFrame[1] == 0x03)      parseBasicInfo(psFrame + 4, psDataLen);
      else if (psFrame[1] == 0x04) parseCellInfo(psFrame + 4, psDataLen);
      break;
    }
  }
}

void processRx() {
  int budget = 160;                       // bounded work per loop pass
  while (rxTail != rxHead && budget--) {
    uint8_t b = rxBuf[rxTail];
    rxTail = (rxTail + 1) % RXBUF_SIZE;
    feedByte(b);
  }
}

// ---------------------------------------------------------------------------
// BLE LAYER
// ---------------------------------------------------------------------------
void sendCmd(uint8_t cmd) {
  if (!connected || !pRxChar) return;
  uint8_t req[7];
  uint16_t chk = (uint16_t)(0x10000 - (cmd + 0x00));   // JBD read request checksum
  req[0] = 0xDD; req[1] = 0xA5; req[2] = cmd; req[3] = 0x00;
  req[4] = chk >> 8; req[5] = chk & 0xFF; req[6] = 0x77;
  pRxChar->writeValue(req, sizeof(req), false);
}

void notifyCallback(NimBLERemoteCharacteristic*, uint8_t* pData, size_t length, bool) {
  // ISR-like context: ONLY enqueue. No parsing, no drawing.
  for (size_t i = 0; i < length; i++) {
    uint16_t next = (rxHead + 1) % RXBUF_SIZE;
    if (next == rxTail) { diag.drops++; break; }
    rxBuf[rxHead] = pData[i];
    rxHead = next;
  }
}

class MyClientCallback : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient*) override {
    connected = true;
    rxHead = rxTail = 0; psState = PS_HDR;
    Serial.println("[BLE] Connected to BMS");
  }
  void onDisconnect(NimBLEClient*, int reason) override {
    connected = false;
    doRescan = true;
    diag.disconnects++;
    Serial.printf("[BLE] Disconnected (reason %d), will re-scan\n", reason);
  }
};
static MyClientCallback s_clientCb;

class MyScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* adv) override {
    bool match = false;
    if (adv->haveName() && adv->getName().find("CE024AA005260138") != std::string::npos)
      match = true;                                        // filter preserved
    else if (adv->haveServiceUUID() &&
             (adv->isAdvertisingService(NimBLEUUID("ff00")) ||
              adv->isAdvertisingService(NimBLEUUID("fff0"))))
      match = true;
    if (match) {
      NimBLEDevice::getScan()->stop();
      myDevice  = adv;
      doConnect = true;
    }
  }
};
static MyScanCallbacks s_scanCb;

void startScan() {
  NimBLEScan* s = NimBLEDevice::getScan();
  s->stop();
  s->start(5, false);
  bleState = BLE_SCAN;
  stateMs  = millis();
}

void tryConnect() {
  bleState = BLE_CONNECTING;
  Serial.println("[BLE] Connecting to BMS...");
  if (pClient) { NimBLEDevice::deleteClient(pClient); pClient = nullptr; }
  pClient = NimBLEDevice::createClient();
  pClient->setClientCallbacks(&s_clientCb);

  bool ok = myDevice && pClient->connect(myDevice);
  if (ok) {
    NimBLERemoteService* svc = pClient->getService(serviceUUID);
    if (!svc) svc = pClient->getService(NimBLEUUID("fff0"));
    if (svc) {
      NimBLERemoteCharacteristic* tx = svc->getCharacteristic(txUUID);
      pRxChar = svc->getCharacteristic(rxUUID);
      if (tx && tx->canNotify() && pRxChar) {
        tx->subscribe(true, notifyCallback);
        connected = true;
        bleState  = BLE_CONN;
        stateMs   = millis();
        attempts  = 0;
        diag.reconnects++;
        lastBasicPoll = lastCellPoll = lastRssiPoll = 0;
        sendCmd(0x03);
        sendCmd(0x04);
        Serial.println("[BLE] Subscribed + initial poll sent");
        return;
      }
    }
    pClient->disconnect();
    ok = false;
  }
  connected = false;
  bleState  = BLE_BACKOFF;
  stateMs   = millis();
  backoffMs = 1000UL << (attempts < 3 ? attempts : 3);   // 1..8 s exponential
  attempts++;
  Serial.printf("[BLE] Connect failed, backoff %u ms\n", (unsigned)backoffMs);
}

void bleTask(uint32_t now) {
  if (doConnect) { doConnect = false; tryConnect(); }

  if (doRescan) {
    doRescan = false;
    if (!connected) {
      bleState  = BLE_BACKOFF;
      stateMs   = now;
      backoffMs = 1000UL << (attempts < 3 ? attempts : 3);
      attempts++;
    }
  }

  switch (bleState) {
    case BLE_SCAN:
      if (now - stateMs > SCAN_RESTART_MS) startScan();     // watchdog restart
      break;
    case BLE_BACKOFF:
      if (now - stateMs >= backoffMs) startScan();
      break;
    case BLE_CONN: {
      if (!connected) break;
      if (now - lastBasicPoll >= POLL_BASIC_MS) { sendCmd(0x03); lastBasicPoll = now; }
      if (now - lastCellPoll  >= POLL_CELL_MS)  { sendCmd(0x04); lastCellPoll  = now; }
      if (now - lastRssiPoll  >= POLL_RSSI_MS)  {
        lastRssiPoll = now;
        diag.rssi = pClient->getRssi();
      }
      break;
    }
    default: break;
  }
}

// ---------------------------------------------------------------------------
// GRAPHICS PRIMITIVES & ASSETS
// ---------------------------------------------------------------------------
void drawSprite(const Sprite& sp, int16_t x, int16_t y, uint16_t color, uint8_t scale) {
  for (uint8_t r = 0; r < sp.h; r++)
    for (uint8_t c = 0; c < sp.w; c++) {
      char px = (char)pgm_read_byte(sp.art + r * sp.w + c);
      if (px == '.') continue;
      tft.fillRect(x + c * scale, y + r * scale, scale, scale, color);
    }
}

void panel(int16_t x, int16_t y, int16_t w, int16_t h) {
  tft.fillRoundRect(x, y, w, h, 3, C_PANEL);
  tft.drawRoundRect(x, y, w, h, 3, C_LINE);
}

uint16_t socColor(int s, bool charging) {
  if (charging)  return C_GREEN;
  if (s <= 15)   return C_RED;
  if (s <= 35)   return C_AMBER;
  return C_CYAN;
}
bool isChargingNow()    { return connected && bat.basicValid && bat.current > 0.05f; }
bool isDischargingNow() { return connected && bat.basicValid && bat.current < -0.05f; }
bool dataStale(uint32_t now) {
  return connected && bat.basicValid && (now - bat.lastBasicMs > STALE_MS);
}

// ---------------------------------------------------------------------------
// CHROME: header / footer / alert banner
// ---------------------------------------------------------------------------
void drawHeader() {
  tft.fillRect(0, 0, 128, 12, C_PANEL);
  tft.drawFastHLine(0, 11, 128, C_LINE);
  tft.setTextSize(1);
  tft.setTextColor(C_CYAN);
  tft.setCursor(2, 2);
  tft.print(PAGE_NAMES[page]);
  // HUD tick marks under header
  for (int x = 2; x < 100; x += 8) tft.drawFastVLine(x, 9, 2, C_LINE);
  drawHeaderDynamic();
}

void drawHeaderDynamic() {
  tft.fillRect(100, 0, 28, 11, C_PANEL);
  tft.drawFastHLine(100, 11, 28, C_LINE);
  uint32_t now = millis();
  uint16_t btCol = connected ? C_CYAN : C_DIM;
  drawSprite(SPR_BT_MINI, 104, 1, btCol);
  uint16_t dot;
  if (!connected)            dot = ((now / 500) & 1) ? C_RED : C_ALERTBG;
  else if (dataStale(now))   dot = ((now / 500) & 1) ? C_AMBER : C_ALERTBG;
  else if (now - bat.lastBasicMs < 3000) dot = C_GREEN;
  else                                   dot = C_AMBER;
  tft.fillRect(114, 4, 3, 3, dot);
  if (connected && diag.rssi != 0) {
    tft.setTextColor(C_DIM); tft.setTextSize(1);
    tft.setCursor(120, 2);
    tft.print((diag.rssi > -60) ? "H" : (diag.rssi > -75 ? "M" : "L"));
  }
}

void drawFooter() {
  tft.fillRect(0, 120, 128, 8, C_BG);
  tft.drawFastHLine(0, 120, 128, C_LINE);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(2, 121);
  tft.print("AK-V2");
  char pn[6]; sprintf(pn, "%u/%u", page + 1, PAGE_COUNT);
  tft.setCursor(108, 121);
  tft.print(pn);
  int x0 = (128 - (PAGE_COUNT * 3 + (PAGE_COUNT - 1) * 5)) / 2;
  for (int i = 0; i < PAGE_COUNT; i++) {
    int dx = x0 + i * 8;
    if (i == page) tft.fillRect(dx, 122, 3, 3, C_AMBER);
    else           tft.fillRect(dx, 122, 3, 3, C_LINE);
  }
}

int alertCode() {
  uint32_t now = millis();
  if (connected && bat.basicValid && bat.prot) return 0x100 | bat.prot;
  if (!connected)                              return 2;
  if (dataStale(now))                          return 3;
  if (bat.basicValid && bat.soc <= 10 && isDischargingNow()) return 4;
  return 0;
}

void drawAlert(uint32_t now) {
  int code = alertCode();
  if (code == 0) {
    if (alertWasDrawn) { tft.fillRect(0, 108, 128, 12, C_BG); alertWasDrawn = false; }
    return;
  }
  alertWasDrawn = true;
  tft.fillRect(0, 108, 128, 12, C_ALERTBG);
  tft.drawFastHLine(0, 108, 128, (code >= 0x100 || code == 2) ? C_RED : C_AMBER);
  bool flashOn = (now / 400) & 1;
  drawSprite(SPR_WARNING, 2, 108, flashOn ? C_RED : C_AMBER);
  char msg[22];
  switch (code) {
    case 2: snprintf(msg, sizeof(msg), "BMS LINK LOST"); break;
    case 3: snprintf(msg, sizeof(msg), "DATA STALE"); break;
    case 4: snprintf(msg, sizeof(msg), "LOW BATTERY %d%%", bat.soc); break;
    default: snprintf(msg, sizeof(msg), "PROTECTION 0x%02X", code & 0xFF); break;
  }
  tft.setTextSize(1);
  tft.setTextColor((code == 3 || code == 4) ? C_AMBER : C_RED);
  tft.setCursor(19, 110);
  tft.print(msg);
}

// ---------------------------------------------------------------------------
// PAGE 0 — MAIN
// ---------------------------------------------------------------------------
void drawGauge(int16_t x, int16_t y, int16_t w, int16_t h, float socf) {
  bool chg = isChargingNow(), dis = isDischargingNow();
  tft.fillRect(x + w, y + h / 2 - 4, 4, 8, C_LINE);                 // terminal
  tft.drawRoundRect(x, y, w, h, 3, C_LINE);
  tft.fillRoundRect(x + 1, y + 1, w - 2, h - 2, 3, C_INNER);
  int ix = x + 3, iy = y + 3, iw = w - 6, ih = h - 6;
  if (socf < 0) socf = 0; if (socf > 100) socf = 100;
  int fillW = (int)(iw * socf / 100.0f);
  uint16_t col = socColor((int)(socf + 0.5f), chg);
  if (chg && ((millis() / 400) & 1)) col = C_GREEN_DIM;             // charge pulse
  if (fillW > 0) tft.fillRect(ix, iy, fillW, ih, col);
  for (int s = 1; s < 10; s++)                                      // segment ticks
    tft.fillRect(ix + (int)((int32_t)s * iw / 10), iy, 1, ih, C_INNER);
  if (chg && fillW > 8) {                                           // L->R energy sweep
    int sx = ix + (int)((millis() / 18) % (uint32_t)(iw + 10)) - 5;
    if (sx >= ix && sx < ix + fillW - 2)
      tft.fillRect(sx, iy, 3, ih, RGB565(120, 255, 160));
  } else if (dis && fillW > 8) {                                    // R->L drain sweep
    int sx = ix + iw - (int)((millis() / 22) % (uint32_t)(iw + 10));
    if (sx >= ix && sx < ix + fillW - 2)
      tft.fillRect(sx, iy, 3, ih, RGB565(255, 140, 140));
  }
}

void drawMainPage(bool full) {
  if (full) {
    tft.fillRect(0, 12, 128, 96, C_BG);
    // HUD corner brackets around SOC readout
    tft.drawFastHLine(6, 12, 6, C_LINE);   tft.drawFastVLine(6, 12, 6, C_LINE);
    tft.drawFastHLine(116, 12, 6, C_LINE); tft.drawFastVLine(121, 12, 6, C_LINE);
    tft.drawFastHLine(6, 50, 6, C_LINE);   tft.drawFastVLine(6, 45, 6, C_LINE);
    tft.drawFastHLine(116, 50, 6, C_LINE); tft.drawFastVLine(121, 45, 6, C_LINE);
    const int mx[3] = { 2, 44, 86 };
    const char* lbl[3] = { "VOLT", "CURR", "PWR" };
    for (int k = 0; k < 3; k++) {
      panel(mx[k], 91, 40, 16);
      tft.setTextSize(1); tft.setTextColor(C_DIM);
      tft.setCursor(mx[k] + 3, 92);
      tft.print(lbl[k]);
    }
  }

  // --- Large SOC ---
  tft.fillRect(12, 14, 104, 35, C_BG);
  char num[6];
  uint16_t col;
  if (bat.basicValid && connected) { sprintf(num, "%d", bat.soc); col = socColor(bat.soc, isChargingNow()); }
  else                             { sprintf(num, "--");          col = C_DIM; }
  int len = strlen(num);
  int totalW = len * 24 + 2 + 12;
  int x = (128 - totalW) / 2;
  tft.setTextSize(4); tft.setTextColor(col);
  tft.setCursor(x, 16); tft.print(num);
  tft.setTextSize(2);
  tft.setCursor(x + len * 24 + 2, 32); tft.print("%");

  // --- Animated battery gauge ---
  drawGauge(12, 52, 98, 22, displaySoc);

  // --- Status badge ---
  tft.fillRect(8, 77, 112, 12, C_BG);
  const char* txt; uint16_t bc; bool hasIcon = true;
  if (bat.prot && connected)       { txt = "PROTECTION";  bc = ((millis()/400)&1) ? C_RED : C_AMBER; }
  else if (isChargingNow())        { txt = "CHARGING";    bc = C_GREEN; }
  else if (isDischargingNow())     { txt = "DISCHARGING"; bc = C_RED;   }
  else if (!connected)             { txt = "NO BMS LINK"; bc = C_DIM;   hasIcon = false; }
  else                             { txt = "IDLE";        bc = C_DIM;   hasIcon = false; }
  int tw = strlen(txt) * 6;
  int bx = (128 - (hasIcon ? 7 + 3 + tw : tw)) / 2;
  tft.setTextSize(1); tft.setTextColor(bc);
  if (hasIcon) {
    if (bat.prot && connected) drawSprite(SPR_WARNING, bx - 3, 78, bc);
    else                       drawSprite(SPR_BOLT, bx, 79, bc);
    bx += 10;
  }
  tft.setCursor(bx, 80); tft.print(txt);

  // --- Metric values ---
  const int mx[3] = { 2, 44, 86 };
  char v[3][10]; uint16_t vc[3];
  if (bat.basicValid && connected) {
    float p = bat.voltage * bat.current;
    sprintf(v[0], "%5.2fV", bat.voltage);                vc[0] = C_TEXT;
    sprintf(v[1], "%c%4.2fA", bat.current >= 0 ? '+' : '-',
            fabsf(bat.current));                         vc[1] = isChargingNow() ? C_GREEN : (isDischargingNow() ? C_RED : C_TEXT);
    sprintf(v[2], "%4.1fW", fabsf(p));                   vc[2] = C_AMBER;
  } else {
    strcpy(v[0], "  --  "); strcpy(v[1], "  --  "); strcpy(v[2], "  -- ");
    vc[0] = vc[1] = vc[2] = C_DIM;
  }
  for (int k = 0; k < 3; k++) {
    tft.fillRect(mx[k] + 1, 99, 38, 8, C_PANEL);
    tft.setTextSize(1); tft.setTextColor(vc[k]);
    tft.setCursor(mx[k] + (40 - (int)strlen(v[k]) * 6) / 2, 99);
    tft.print(v[k]);
  }
}

// ---------------------------------------------------------------------------
// PAGE 1 — TELEMETRY (power, V/I, rolling trend graphs)
// ---------------------------------------------------------------------------
void drawSparkline(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color, uint8_t sel) {
  tft.fillRect(x, y, w, h, C_INNER);
  if (histCount < 2) {
    tft.setTextSize(1); tft.setTextColor(C_DIM);
    tft.setCursor(x + w / 2 - 33, y + h / 2 - 3);
    tft.print("ACQUIRING");
    return;
  }
  float mn = 1e9f, mx = -1e9f;
  for (int i = 0; i < histCount; i++) {
    float v = histGet(sel, i);
    if (v < mn) mn = v; if (v > mx) mx = v;
  }
  float range = mx - mn;
  if (range < 0.01f) { mn -= 0.01f; mx += 0.01f; range = 0.02f; }
  for (int gx = x; gx < x + w; gx += 4) tft.drawFastHLine(gx, y + h / 2, 2, C_LINE);
  int px = x, py = 0;
  for (int i = 0; i < histCount; i++) {
    float v = histGet(sel, i);
    int xx = x + (int)((int32_t)i * (w - 1) / (HIST_N - 1));
    int yy = y + h - 1 - (int)((v - mn) / range * (h - 1));
    if (i > 0) tft.drawLine(px, py, xx, yy, color);
    px = xx; py = yy;
  }
  tft.fillCircle(px, py, 1, C_TEXT);
}

void drawTelemetryPage(bool full) {
  if (full) {
    tft.fillRect(0, 12, 128, 96, C_BG);
    panel(2, 13, 124, 18);
    tft.setTextSize(1); tft.setTextColor(C_DIM);
    tft.setCursor(4, 18); tft.print("POWER");
    panel(2, 32, 61, 17);  panel(65, 32, 61, 17);
    tft.setCursor(5, 34);  tft.print("VOLTAGE");
    tft.setCursor(68, 34); tft.print("CURRENT");
    panel(2, 51, 124, 27);
    tft.setCursor(4, 53); tft.setTextColor(C_TEAL); tft.print("VOLTAGE TREND");
    tft.setTextColor(C_DIM); tft.setCursor(90, 53); tft.print("48s WIN");
    panel(2, 79, 124, 27);
    tft.setCursor(4, 81); tft.setTextColor(C_TEAL); tft.print("CURRENT TREND");
    tft.setTextColor(C_DIM); tft.setCursor(90, 81); tft.print("48s WIN");
  }
  char b[12];
  bool ok = connected && bat.basicValid;

  tft.fillRect(48, 14, 76, 16, C_PANEL);
  if (ok) sprintf(b, "%5.1fW", fabsf(bat.voltage * bat.current)); else strcpy(b, "  --.-W");
  tft.setTextSize(2); tft.setTextColor(ok ? C_AMBER : C_DIM);
  tft.setCursor(122 - (int)strlen(b) * 12, 14); tft.print(b);

  tft.fillRect(3, 33, 59, 15, C_PANEL);
  tft.setTextSize(1); tft.setTextColor(C_DIM); tft.setCursor(5, 34); tft.print("VOLTAGE");
  if (ok) sprintf(b, "%6.2fV", bat.voltage); else strcpy(b, "  --.--V");
  tft.setTextColor(ok ? C_TEXT : C_DIM);
  tft.setCursor(60 - (int)strlen(b) * 6, 41); tft.print(b);

  tft.fillRect(66, 33, 59, 15, C_PANEL);
  tft.setTextColor(C_DIM); tft.setCursor(68, 34); tft.print("CURRENT");
  if (ok) sprintf(b, "%c%5.2fA", bat.current >= 0 ? '+' : '-', fabsf(bat.current));
  else strcpy(b, "  --.--A");
  tft.setTextColor(!ok ? C_DIM : (isChargingNow() ? C_GREEN : (isDischargingNow() ? C_RED : C_TEXT)));
  tft.setCursor(123 - (int)strlen(b) * 6, 41); tft.print(b);

  drawSparkline(4, 61, 120, 15, C_CYAN, 0);
  drawSparkline(4, 89, 120, 15, C_TEAL, 1);
}

// ---------------------------------------------------------------------------
// PAGE 2 — BATTERY (cells, temps, capacity, cycles, protection)
// ---------------------------------------------------------------------------
void drawBatteryPage(bool full) {
  if (full) {
    tft.fillRect(0, 12, 128, 96, C_BG);
    panel(2, 13, 124, 51);
    tft.setTextSize(1); tft.setTextColor(C_TEAL);
    tft.setCursor(4, 15); tft.print("CELL VOLTAGES");
    tft.drawFastHLine(4, 23, 118, C_LINE);
    panel(2, 66, 124, 15);
    panel(2, 83, 124, 11);
    panel(2, 95, 124, 12);
  }
  char b[24];

  // Cells: up to 8 shown (2 cols x 4 rows), delta + series count always
  tft.fillRect(4, 24, 120, 39, C_PANEL);
  tft.setTextSize(1);
  if (bat.cellValid) {
    uint8_t n = bat.cellCountRx > 8 ? 8 : bat.cellCountRx;
    uint16_t lo = 65535, hi = 0;
    for (uint8_t i = 0; i < bat.cellCountRx; i++) {
      if (bat.cells[i] < lo) lo = bat.cells[i];
      if (bat.cells[i] > hi) hi = bat.cells[i];
    }
    for (uint8_t i = 0; i < n; i++) {
      int cx = (i < 4) ? 6 : 68;
      int cy = 25 + (i % 4) * 8;
      sprintf(b, "C%u %u.%03u", i + 1, bat.cells[i] / 1000, bat.cells[i] % 1000);
      tft.setTextColor(bat.cells[i] == lo ? C_AMBER : C_TEXT);
      tft.setCursor(cx, cy); tft.print(b);
    }
    if (bat.cellCountRx > 8) { tft.setTextColor(C_DIM); tft.setCursor(68, 49); tft.print("+MORE"); }
    uint16_t delta = hi - lo;
    sprintf(b, "DELTA %03umV", delta);
    tft.setTextColor(delta <= 50 ? C_GREEN : C_AMBER);
    tft.setCursor(6, 57); tft.print(b);
    sprintf(b, "%uS", bat.cellCountRx);
    tft.setTextColor(C_DIM); tft.setCursor(104, 57); tft.print(b);
  } else {
    tft.setTextColor(C_DIM);
    tft.setCursor(28, 38); tft.print(connected ? "POLLING CELLS..." : "NO BMS LINK");
  }

  // Temperatures
  tft.fillRect(3, 67, 122, 13, C_PANEL);
  drawSprite(SPR_THERMO, 4, 67, bat.tempCount ? C_AMBER : C_DIM);
  tft.setTextSize(1);
  if (bat.tempCount >= 1) { sprintf(b, "T1 %5.1fC", bat.temps[0]); tft.setTextColor(C_TEXT); }
  else strcpy(b, "T1  --.-C"), tft.setTextColor(C_DIM);
  tft.setCursor(14, 70); tft.print(b);
  if (bat.tempCount >= 2) { sprintf(b, "T2 %5.1fC", bat.temps[1]); tft.setTextColor(C_TEXT); }
  else strcpy(b, "T2  --.-C"), tft.setTextColor(C_DIM);
  tft.setCursor(72, 70); tft.print(b);

  // Capacity
  tft.fillRect(3, 84, 122, 9, C_PANEL);
  if (connected && bat.basicValid)
    sprintf(b, "CAP %u/%umAh", bat.remCap, bat.fullCap);
  else strcpy(b, "CAP  ----/----mAh");
  tft.setTextColor(connected && bat.basicValid ? C_TEXT : C_DIM);
  tft.setCursor((128 - (int)strlen(b) * 6) / 2, 85); tft.print(b);

  // Cycles + MOS FET state
  tft.fillRect(3, 96, 122, 10, C_PANEL);
  if (connected && bat.basicValid) {
    sprintf(b, "CYC %u", bat.cycles);
    tft.setTextColor(C_TEXT); tft.setCursor(5, 98); tft.print(b);
    bool cOn = bat.mos & 0x01, dOn = bat.mos & 0x02;
    sprintf(b, "MOS C%c D%c", cOn ? '+' : '-', dOn ? '+' : '-');
    tft.setTextColor((cOn || dOn) ? C_GREEN : C_AMBER);
    tft.setCursor(70, 98); tft.print(b);
  } else {
    tft.setTextColor(C_DIM); tft.setCursor(5, 98); tft.print("CYC ---   MOS --");
  }
}

// ---------------------------------------------------------------------------
// PAGE 3 — SYSTEM (BLE, freshness, BMS status, diagnostics)
// ---------------------------------------------------------------------------
void drawSystemPage(bool full) {
  if (full) {
    tft.fillRect(0, 12, 128, 96, C_BG);
    panel(2, 13, 124, 42);
    tft.setTextSize(1); tft.setTextColor(C_TEAL);
    tft.setCursor(4, 15); tft.print("BLE LINK");
    tft.drawFastHLine(4, 24, 118, C_LINE);
    panel(2, 57, 124, 35);
    tft.setCursor(4, 59); tft.print("DATA / DIAGNOSTICS");
    tft.drawFastHLine(4, 67, 118, C_LINE);
    panel(2, 94, 124, 13);
  }
  char b[24];
  uint32_t now = millis();

  // LINK panel rows
  tft.fillRect(4, 25, 120, 26, C_PANEL);
  tft.setTextSize(1);
  const char* st = (bleState == BLE_CONN) ? "CONNECTED" :
                   (bleState == BLE_CONNECTING) ? "CONNECTING" :
                   (bleState == BLE_BACKOFF) ? "RETRY WAIT" : "SCANNING";
  sprintf(b, "STATE %s", st);
  tft.setTextColor(connected ? C_GREEN : (((now / 500) & 1) ? C_AMBER : C_DIM));
  tft.setCursor(6, 26); tft.print(b);
  if (connected) sprintf(b, "RSSI %ddBm RC%u", diag.rssi, (unsigned)diag.reconnects);
  else           sprintf(b, "RSSI ----   RC%u", (unsigned)diag.reconnects);
  tft.setTextColor(C_TEXT); tft.setCursor(6, 34); tft.print(b);
  tft.setTextColor(C_DIM); tft.setCursor(6, 42);
  tft.print("DEV   CE024AA005260138");

  // DATA panel rows
  tft.fillRect(4, 68, 120, 24, C_PANEL);
  if (bat.basicValid) {
    float age = (now - bat.lastBasicMs) / 1000.0f;
    sprintf(b, "AGE %4.1fs  OK %lu", age, (unsigned long)diag.packetsOk);
  } else strcpy(b, "AGE ----.-  OK 0");
  tft.setTextColor(dataStale(now) ? C_AMBER : C_TEXT);
  tft.setCursor(6, 69); tft.print(b);
  sprintf(b, "CHKERR %lu  BAD %lu", (unsigned long)diag.chkErr, (unsigned long)diag.badFmt);
  tft.setTextColor((diag.chkErr || diag.badFmt) ? C_AMBER : C_TEXT);
  tft.setCursor(6, 77); tft.print(b);
  uint32_t up = now / 1000;
  sprintf(b, "UPTIME %02u:%02u:%02u", (unsigned)(up / 3600), (unsigned)(up / 60 % 60), (unsigned)(up % 60));
  tft.setTextColor(C_TEXT); tft.setCursor(6, 85); tft.print(b);

  // DEVICE row
  tft.fillRect(4, 95, 120, 11, C_PANEL);
  if (bat.basicValid)
    sprintf(b, "BMS V%u.%u %uS", bat.version >> 4, bat.version & 0x0F, bat.cellCount);
  else strcpy(b, "BMS --.-- --");
  tft.setTextColor(C_TEXT); tft.setCursor(5, 97); tft.print(b);
  sprintf(b, "HEAP %uK", (unsigned)(ESP.getFreeHeap() / 1024));
  tft.setTextColor(C_DIM); tft.setCursor(78, 97); tft.print(b);
}

// ---------------------------------------------------------------------------
// PAGE MANAGER
// ---------------------------------------------------------------------------
void drawPage(uint8_t p, bool full) {
  switch (p) {
    case 0: drawMainPage(full); break;
    case 1: drawTelemetryPage(full); break;
    case 2: drawBatteryPage(full); break;
    case 3: drawSystemPage(full); break;
  }
}

void drawAll(bool full) {
  if (full) { drawHeader(); drawFooter(); }
  else      { drawHeaderDynamic(); }
  drawPage(page, full);
  drawAlert(millis());
}

void runTransition() {
  for (int i = 0; i < 96; i += 12) {          // scanline wipe, ~70 ms
    tft.fillRect(0, 12 + i, 128, 12, C_PANEL);
    delay(7);
  }
  tft.fillRect(0, 12, 128, 96, C_BG);
}

void gotoPage(uint8_t p) {
  runTransition();
  page = p % PAGE_COUNT;
  pageStartMs = millis();
  lastAlertCode = alertCode();
  drawAll(true);
}

// ---------------------------------------------------------------------------
// SPLASH
// ---------------------------------------------------------------------------
void drawSplash() {
  tft.fillScreen(C_BG);
  tft.drawRect(2, 2, 124, 124, C_LINE);
  tft.drawRect(4, 4, 120, 120, C_LINE);
  tft.setTextSize(1);
  tft.setTextColor(C_CYAN);  tft.setCursor(16, 36); tft.print("AK POWER MONITOR");
  tft.setTextColor(C_DIM);   tft.setCursor(22, 48); tft.print("V2.0 - JBD BMS");
  drawSprite(SPR_BOLT, 57, 60, C_AMBER, 2);
  tft.setTextColor(C_DIM);   tft.setCursor(10, 96); tft.print("INITIALIZING BLE...");
  tft.drawFastHLine(10, 108, 108, C_LINE);
}

// ---------------------------------------------------------------------------
// UI TASK
// ---------------------------------------------------------------------------
void uiTask(uint32_t now) {
  if (now - lastUiMs < UI_TICK_MS) return;
  lastUiMs = now;

  if (inSplash) {
    if (now - splashMs > 1800) { inSplash = false; fullRedraw = true; }
    else return;
  }

  // Ease gauge toward true SOC
  float target = (connected && bat.basicValid) ? (float)bat.soc : displaySoc;
  displaySoc += (target - displaySoc) * 0.18f;
  if (fabsf(target - displaySoc) < 0.5f) displaySoc = target;

  // Auto page cycling (paused 20 s after manual input)
  if (autoCycle && now - lastInputMs > AUTO_RESUME_MS && now - pageStartMs > PAGE_DWELL_MS)
    { gotoPage((page + 1) % PAGE_COUNT); return; }

  // Structural change detection -> full repaint
  int code = alertCode();
  if (code != lastAlertCode || connected != lastUiConnected) {
    lastAlertCode = code; lastUiConnected = connected;
    fullRedraw = true;
  }

  if (fullRedraw) { fullRedraw = false; drawAll(true); }
  else            { drawAll(false); }
}

// ---------------------------------------------------------------------------
// OPTIONAL BUTTON NAVIGATION (future hardware)
// ---------------------------------------------------------------------------
#if BTN_PIN >= 0
void buttonTask(uint32_t now) {
  static bool pressed = false;
  static uint32_t downMs = 0, lastChange = 0;
  bool raw = (digitalRead(BTN_PIN) == LOW);
  if (now - lastChange < 40) return;             // debounce guard
  if (raw != pressed) {
    lastChange = now;
    if (raw) { downMs = now; pressed = true; }
    else {
      pressed = false;
      lastInputMs = now;
      if (now - downMs > 800) autoCycle = !autoCycle;
      else gotoPage((page + 1) % PAGE_COUNT);
    }
  }
}
#endif

// ---------------------------------------------------------------------------
// SETUP / LOOP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(TFT_BLK, OUTPUT);
  analogWrite(TFT_BLK, 128);                     // 50% brightness (preserved)
  tft.initR(INITR_144GREENTAB);
  tft.setRotation(0);
  tft.setSPISpeed(40000000);
  drawSplash();
  splashMs = millis();

#if BTN_PIN >= 0
  pinMode(BTN_PIN, INPUT_PULLUP);
#endif

  NimBLEDevice::init("");
  NimBLEScan* s = NimBLEDevice::getScan();
  s->setScanCallbacks(&s_scanCb);
  s->setInterval(100);
  s->setWindow(99);
  s->setActiveScan(true);
  startScan();

  pageStartMs = millis();
  Serial.println("AK POWER MONITOR V2 boot complete");
}

void loop() {
  uint32_t now = millis();
  bleTask(now);
  processRx();
  uiTask(now);
#if BTN_PIN >= 0
  buttonTask(now);
#endif
  delay(2);
}