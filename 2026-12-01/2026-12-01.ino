/*
 * ============================================================================
 * PAC-BATTERY :: Clean Electric LFPGo400 Smart BMS Monitor
 * Date: 2026-12-01
 * Target Hardware: NodeMCU-32S (ESP32-WROOM-32, COM12) + 1.44" ST7735 128x128 TFT
 *
 * Wiring (preserved from esp32_c3_pacman_ui.ino):
 *   TFT_CS  -> GPIO 5
 *   TFT_RST -> GPIO 4
 *   TFT_DC  -> GPIO 2
 *   TFT_BLK -> GPIO 3  (PWM Backlight)
 *   TFT_SCL -> GPIO 18 (VSPI SCK)
 *   TFT_SDA -> GPIO 23 (VSPI MOSI)
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <NimBLEDevice.h>
#include <Fonts/FreeSerifBold12pt7b.h>
#include <Fonts/Org_01.h>
#include "ui_bitmaps.h"

// ----------------------------------------------------------------------------
// PIN CONFIG - ST7735 on NodeMCU-32S (Hardware VSPI: SCK=18, MOSI=23)
// ----------------------------------------------------------------------------
#define TFT_CS   5
#define TFT_RST  4
#define TFT_DC   2
#define TFT_BLK  3

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

// ----------------------------------------------------------------------------
// COLOR PALETTE (RGB565 - matched to UI.txt Lopaka export)
// ----------------------------------------------------------------------------
#define COL_BG           0x0000
#define COL_FRAME_CYAN   0x037C
#define COL_ACCENT_LINE  0x61D6
#define COL_PAC_YELLOW   0xE561
#define COL_WHITE        0xFFFF
#define COL_SILVER       0xBDF7
#define COL_AH_UNIT      0xEF7D
#define COL_VA_UNIT      0xED25
#define COL_PCT_ORANGE   0xF523
#define COL_GHOST_RED    0xF206
#define COL_GHOST_ORANGE 0xF523
#define COL_GHOST_CYAN   0x05FA
#define COL_GHOST_PINK   0xF558
#define COL_BOLT_GREEN   0x07E0
#define COL_DIM_GREY     0x632C

const int SCREEN_W = 128;
const int SCREEN_H = 128;

// Pellet track X coordinates from UI.txt
const int PELLET_COUNT = 10;
const int PELLET_X[PELLET_COUNT] = { 37, 45, 53, 61, 69, 76, 84, 91, 98, 105 };
const int PELLET_Y = 61;

// ----------------------------------------------------------------------------
// BLE CONFIG - JBD BMS
// ----------------------------------------------------------------------------
static NimBLEUUID serviceUUID("ff00");
static NimBLEUUID rxUUID("ff02"); // Write characteristic (falsely advertises Read-only)
static NimBLEUUID txUUID("ff01"); // Notify characteristic

NimBLEClient* pClient = nullptr;
NimBLERemoteCharacteristic* pRxChar = nullptr;
NimBLERemoteCharacteristic* pTxChar = nullptr;
NimBLEAddress batteryAddress;
bool haveBatteryAddress = false;

volatile bool doConnect = false;
volatile bool doScan    = true;
volatile bool connected = false;

uint32_t lastRequestTime = 0;

// Thread-safe BLE RX ring buffer (written in NimBLE callback, parsed in loop)
#define RX_BUF_SIZE 256
volatile uint16_t rxHead = 0;
volatile uint16_t rxTail = 0;
uint8_t rxBuf[RX_BUF_SIZE];

#define MAX_PACKET_LEN 96
uint8_t packetBuffer[MAX_PACKET_LEN];
int packetLen = 0;

const uint8_t reqBasicInfo[] = { 0xDD, 0xA5, 0x03, 0x00, 0xFF, 0xFD, 0x77 };

// ----------------------------------------------------------------------------
// TELEMETRY & UI DIRTY-TRACKING STATE
// ----------------------------------------------------------------------------
enum StatusMode : uint8_t {
    MODE_IDLE = 0,
    MODE_IDLE_LOW,
    MODE_CHARGING,
    MODE_DRAINING,
    MODE_ALARM
};

struct Telemetry {
    float packVoltage   = 0.0f;
    float packCurrent   = 0.0f;
    float remainingAh   = 0.0f;
    float totalAh       = 100.0f;
    uint16_t protect    = 0;
    int soc             = 0;
    bool isCharging     = false;
    bool isDischarging  = false;
    bool hasValidData   = false;
} bms;

bool mouthOpen = true;
unsigned long lastAnimMs = 0;
unsigned long lastScanUiMs = 0;
uint8_t scanDotPhase = 0;

// Cached previous display state for flicker-free partial redraws
bool staticFrameDrawn = false;
bool prevConnected    = false;
int  prevSoc          = -1;
uint16_t prevSocCol   = 0;
int  prevPelletSoc    = -1;
bool prevPelletMouth  = false;
uint8_t prevPelletMode = 255;
int  prevRemAh10      = -1;
int  prevTotAh10      = -1;
uint8_t prevAhMode    = 255;
uint8_t prevStatusMode = 255;
int  prevVolt10       = -1;
int  prevCurr10       = -99999;
uint8_t prevVcMode    = 255;

// Forward declarations
void resetUiCache();
void drawStaticFrame();
void drawScanningOverlay(bool fullClear);
void drawSocSection();
void drawPelletBar();
void drawAhRow();
void drawStatusSection();
void drawVoltageCurrent();
void drawPacmanIcon(int cx, int cy, int r, bool open);
void drawMiniGhost(int cx, int cy, int r, uint16_t color);
StatusMode getStatusMode();
uint16_t getModeColor(StatusMode mode);

// ----------------------------------------------------------------------------
// JBD PACKET PARSING (runs in loop() context only)
// ----------------------------------------------------------------------------
static inline uint16_t u16be(const uint8_t* p) {
    return ((uint16_t)p[0] << 8) | p[1];
}

void parsePacket(const uint8_t* buf, size_t len) {
    if (len < 28) return;
    if (buf[0] != 0xDD || buf[1] != 0x03 || buf[2] != 0x00) return;

    uint8_t dataLen = buf[3];
    if ((size_t)(dataLen + 7) != len) return;

    // Verify JBD frame checksum: 0x10000 - sum(STATUS, LEN, DATA...)
    uint16_t sum = 0;
    for (size_t i = 2; i < (size_t)(4 + dataLen); i++) {
        sum += buf[i];
    }
    uint16_t calcChk = (uint16_t)(0x10000 - sum);
    uint16_t recvChk = u16be(buf + 4 + dataLen);
    if (calcChk != recvChk) {
        Serial.printf("[BMS] Checksum mismatch: calc=0x%04X recv=0x%04X\n", calcChk, recvChk);
        return;
    }

    const int offset = 4;
    bms.packVoltage = u16be(buf + offset + 0) / 100.0f;

    int16_t rawCurr = (int16_t)u16be(buf + offset + 2);
    bms.packCurrent = rawCurr / 100.0f;

    bms.remainingAh = u16be(buf + offset + 4) / 100.0f;
    bms.totalAh     = u16be(buf + offset + 6) / 100.0f;
    bms.protect     = u16be(buf + offset + 12);
    bms.soc         = constrain((int)buf[offset + 19], 0, 100);

    bms.isCharging    = (bms.packCurrent > 0.05f);
    bms.isDischarging = (bms.packCurrent < -0.05f);
    bms.hasValidData  = true;
}

void processRxBuffer() {
    int budget = 128;
    while (rxTail != rxHead && budget--) {
        uint8_t b = rxBuf[rxTail];
        rxTail = (rxTail + 1) % RX_BUF_SIZE;

        if (packetLen == 0 && b != 0xDD) continue;

        if (packetLen < MAX_PACKET_LEN) {
            packetBuffer[packetLen++] = b;
        } else {
            packetLen = 0;
            continue;
        }

        if (packetLen >= 4 && b == 0x77) {
            uint8_t dataLength = packetBuffer[3];
            int expectedLen = 4 + dataLength + 2 + 1;
            if (packetLen == expectedLen) {
                parsePacket(packetBuffer, packetLen);
                packetLen = 0;
            } else if (packetLen > expectedLen || expectedLen > MAX_PACKET_LEN) {
                packetLen = 0;
            }
        }
    }
}

// ----------------------------------------------------------------------------
// BLE CALLBACKS & CONNECTION
// ----------------------------------------------------------------------------
void notifyCallback(NimBLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
    for (size_t i = 0; i < length; i++) {
        uint16_t next = (rxHead + 1) % RX_BUF_SIZE;
        if (next == rxTail) break; // drop if buffer full
        rxBuf[rxHead] = pData[i];
        rxHead = next;
    }
}

class MyClientCallback : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient* pclient) override {
        connected = true;
        rxHead = rxTail = 0;
        packetLen = 0;
        Serial.println(F("[BLE] Connected to BMS."));
    }

    void onDisconnect(NimBLEClient* pclient, int reason) override {
        connected = false;
        bms.hasValidData = false;
        haveBatteryAddress = false;
        doScan = true;
        Serial.printf("[BLE] Disconnected (reason %d). Rescanning...\n", reason);
    }
};
static MyClientCallback clientCallbacks;

class MyScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
        bool match = false;
        if (advertisedDevice->haveName() &&
            advertisedDevice->getName().find("CE024AA005260138") != std::string::npos) {
            match = true;
        } else if (advertisedDevice->haveServiceUUID() &&
                   (advertisedDevice->isAdvertisingService(NimBLEUUID("ff00")) ||
                    advertisedDevice->isAdvertisingService(NimBLEUUID("fff0")))) {
            match = true;
        }

        if (match) {
            NimBLEDevice::getScan()->stop();
            batteryAddress = advertisedDevice->getAddress();
            haveBatteryAddress = true;
            doConnect = true;
            doScan = false;
            Serial.printf("[BLE] Found BMS: %s (%s)\n",
                          advertisedDevice->haveName() ? advertisedDevice->getName().c_str() : "Unknown",
                          batteryAddress.toString().c_str());
        }
    }
};
static MyScanCallbacks scanCallbacks;

bool connectToServer() {
    if (!haveBatteryAddress) return false;
    Serial.printf("[BLE] Connecting to %s...\n", batteryAddress.toString().c_str());

    if (pClient) {
        NimBLEDevice::deleteClient(pClient);
        pClient = nullptr;
    }

    pClient = NimBLEDevice::createClient();
    pClient->setClientCallbacks(&clientCallbacks, false);

    if (!pClient->connect(batteryAddress)) {
        Serial.println(F("[BLE] Connection failed."));
        NimBLEDevice::deleteClient(pClient);
        pClient = nullptr;
        haveBatteryAddress = false;
        return false;
    }

    NimBLERemoteService* pRemoteService = pClient->getService(serviceUUID);
    if (pRemoteService == nullptr) {
        pRemoteService = pClient->getService(NimBLEUUID("fff0"));
    }
    if (pRemoteService == nullptr) {
        Serial.println(F("[BLE] Target service not found."));
        pClient->disconnect();
        return false;
    }

    pRxChar = pRemoteService->getCharacteristic(rxUUID);
    pTxChar = pRemoteService->getCharacteristic(txUUID);

    if (pTxChar && pTxChar->subscribe(true, notifyCallback)) {
        Serial.println(F("[BLE] Subscribed to TX notifications."));
        if (pRxChar) {
            // Bypass canWrite() check (JBD GATT falsely reports ff02 as Read-only)
            pRxChar->writeValue(reqBasicInfo, sizeof(reqBasicInfo), false);
            lastRequestTime = millis();
        }
        return true;
    }

    Serial.println(F("[BLE] Failed to subscribe to TX notifications."));
    pClient->disconnect();
    return false;
}

void startBleScan() {
    NimBLEScan* pBLEScan = NimBLEDevice::getScan();
    if (!pBLEScan->isScanning()) {
        Serial.println(F("[BLE] Starting continuous scan..."));
        // NimBLE-Arduino 2.x uses milliseconds; 0 = scan continuously until stop()
        pBLEScan->start(0, false);
    }
}

// ----------------------------------------------------------------------------
// SETUP & LOOP
// ----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);

    pinMode(TFT_BLK, OUTPUT);
    analogWrite(TFT_BLK, 128); // 50% PWM backlight for thermal management

    tft.initR(INITR_144GREENTAB);
    tft.setRotation(0);
    tft.setTextWrap(false);

    drawStaticFrame();
    drawScanningOverlay(true);

    NimBLEDevice::init("");
    NimBLEScan* pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setScanCallbacks(&scanCallbacks, false);
    pBLEScan->setInterval(80);
    pBLEScan->setWindow(60);
    pBLEScan->setActiveScan(true); // Mandatory: BMS broadcasts name in Scan Response
    doScan = true;
    startBleScan();
}

void loop() {
    unsigned long now = millis();

    // 1. BLE connection / polling / scanning state machine
    if (doConnect) {
        doConnect = false;
        if (!connectToServer()) {
            doScan = true;
        }
    }

    if (connected) {
        if (now - lastRequestTime >= 500) { // 2 Hz live telemetry polling
            lastRequestTime = now;
            if (pRxChar) {
                pRxChar->writeValue(reqBasicInfo, sizeof(reqBasicInfo), false);
            }
        }
    } else if (doScan) {
        startBleScan();
        doScan = false;
    }

    // 2. Parse any incoming BLE frames safely in loop context
    processRxBuffer();

    // 3. Handle connection state transitions cleanly
    if (connected != prevConnected) {
        prevConnected = connected;
        if (connected) {
            drawStaticFrame();
            resetUiCache();
        } else {
            drawStaticFrame();
            drawScanningOverlay(true);
        }
    }

    // 4. UI rendering & animation
    if (!connected) {
        if (now - lastScanUiMs >= 450) {
            lastScanUiMs = now;
            scanDotPhase = (scanDotPhase + 1) & 0x03;
            drawScanningOverlay(false);
        }
    } else {
        if (now - lastAnimMs >= 250) {
            lastAnimMs = now;
            mouthOpen = !mouthOpen;
        }

        if (bms.hasValidData) {
            drawSocSection();
            drawPelletBar();
            drawAhRow();
            drawStatusSection();
            drawVoltageCurrent();
        }
    }

    delay(10);
}

// ----------------------------------------------------------------------------
// UI HELPER FUNCTIONS
// ----------------------------------------------------------------------------
void resetUiCache() {
    prevSoc        = -1;
    prevSocCol     = 0;
    prevPelletSoc  = -1;
    prevPelletMouth = !mouthOpen;
    prevPelletMode = 255;
    prevRemAh10    = -1;
    prevTotAh10    = -1;
    prevAhMode     = 255;
    prevStatusMode = 255;
    prevVolt10     = -1;
    prevCurr10     = -99999;
    prevVcMode     = 255;
}

StatusMode getStatusMode() {
    if (bms.protect != 0)  return MODE_ALARM;
    if (bms.isCharging)    return MODE_CHARGING;
    if (bms.isDischarging) return MODE_DRAINING;
    if (bms.soc <= 35)     return MODE_IDLE_LOW;
    return MODE_IDLE;
}

uint16_t getModeColor(StatusMode mode) {
    switch (mode) {
        case MODE_CHARGING: return COL_BOLT_GREEN;
        case MODE_DRAINING: return COL_GHOST_RED;
        case MODE_ALARM:    return COL_GHOST_RED;
        case MODE_IDLE_LOW: return COL_GHOST_ORANGE;
        default:            return COL_GHOST_CYAN;
    }
}

void drawStaticFrame() {
    tft.fillScreen(COL_BG);

    // Top & bottom dashed cyan borders (y=2 and y=126)
    for (int x = 0; x < SCREEN_W; x += 12) {
        int xEnd = min(x + 10, SCREEN_W - 1);
        tft.drawLine(x, 2, xEnd, 2, COL_FRAME_CYAN);
        tft.drawLine(x, 126, xEnd, 126, COL_FRAME_CYAN);
    }

    // Left & right vertical cyan borders
    tft.drawLine(2, 2, 2, 125, COL_FRAME_CYAN);
    tft.drawLine(125, 3, 125, 126, COL_FRAME_CYAN);

    // PAC-BATTERY title banner (83x11)
    tft.drawRGBBitmap(24, 4, image_PAC_BATTERY_TITLE_pixels, image_PAC_BATTERY_TITLE_mask, 83, 11);

    // SOC top & bottom cyan bracket frames + inner vertical ticks
    tft.drawRGBBitmap(5, 15, image_paint_79_1_pixels, image_paint_79_1_mask, 119, 13);
    tft.drawRGBBitmap(5, 42, image_paint_79_pixels,   image_paint_79_mask,   119, 13);
    tft.drawLine(14, 29, 14, 40, COL_ACCENT_LINE);
    tft.drawLine(111, 29, 111, 40, COL_ACCENT_LINE);

    // AH row top cyan bracket frame
    tft.drawRGBBitmap(5, 67, image_paint_79_1_pixels, image_paint_79_1_mask, 119, 13);

    staticFrameDrawn = true;
}

void drawScanningOverlay(bool fullClear) {
    if (fullClear) {
        tft.fillRect(4, 16, 120, 108, COL_BG);
        tft.setFont(nullptr);
        tft.setTextSize(1);
        tft.setTextColor(COL_FRAME_CYAN);
        tft.setCursor(22, 42);
        tft.print("SCANNING BMS");

        tft.setTextColor(COL_SILVER);
        tft.setCursor(16, 56);
        tft.print("CE024AA005260138");

        // Waiting ghost & Pacman preview
        drawMiniGhost(44, 82, 5, COL_GHOST_CYAN);
        drawPacmanIcon(72, 82, 5, true);
    }

    // Animated scanning dots
    tft.fillRect(96, 42, 24, 8, COL_BG);
    tft.setFont(nullptr);
    tft.setTextSize(1);
    tft.setTextColor(COL_PAC_YELLOW);
    tft.setCursor(96, 42);
    for (uint8_t i = 0; i < scanDotPhase; i++) {
        tft.print(".");
    }
}

void drawSocSection() {
    uint16_t numCol = COL_WHITE;
    if (bms.protect != 0 || bms.soc <= 15) {
        numCol = COL_GHOST_RED;
    } else if (bms.soc <= 35) {
        numCol = COL_PCT_ORANGE;
    } else if (bms.isCharging) {
        numCol = COL_BOLT_GREEN;
    }

    if (bms.soc == prevSoc && numCol == prevSocCol) return;
    prevSoc = bms.soc;
    prevSocCol = numCol;

    // Clear interior of SOC frame without touching brackets or vertical accent lines
    tft.fillRect(17, 19, 93, 30, COL_BG);

    char socStr[6];
    snprintf(socStr, sizeof(socStr), "%d", bms.soc);

    // Right-align digits immediately left of '%' at x=92 (matches x=20 for "100")
    tft.setFont(nullptr);
    tft.setTextSize(4);
    int digits = strlen(socStr);
    int textW = digits * 24 - 4;
    int cursorX = 88 - textW;
    if (cursorX < 18) cursorX = 18;

    tft.setTextColor(numCol);
    tft.setCursor(cursorX, 20);
    tft.print(socStr);

    // '%' icon at (92, 27), size 3
    tft.setTextColor(COL_PCT_ORANGE);
    tft.setTextSize(3);
    tft.setCursor(92, 27);
    tft.print("%");
}

void drawPelletBar() {
    StatusMode mode = getStatusMode();
    if (bms.soc == prevPelletSoc && mouthOpen == prevPelletMouth && (uint8_t)mode == prevPelletMode) {
        return;
    }
    prevPelletSoc   = bms.soc;
    prevPelletMouth = mouthOpen;
    prevPelletMode  = (uint8_t)mode;

    // Clear pellet track row (y=55..66) between side borders
    tft.fillRect(4, 55, 120, 12, COL_BG);

    int filledPellets = constrain((bms.soc + 5) / 10, 0, PELLET_COUNT);
    int eatenPellets  = PELLET_COUNT - filledPellets;

    // Draw remaining pellets
    for (int i = eatenPellets; i < PELLET_COUNT; i++) {
        tft.fillCircle(PELLET_X[i], PELLET_Y, 2, COL_WHITE);
    }

    // Pacman advances as pellets are eaten (starts at x=24 matching UI.txt ellipse_81)
    int pacX = (eatenPellets == 0) ? 24 : PELLET_X[eatenPellets - 1];
    drawPacmanIcon(pacX, 60, 4, mouthOpen);

    // Chasing mini ghost appears behind Pacman once >1 pellet is eaten
    if (eatenPellets > 1) {
        drawMiniGhost(12, 60, 4, getModeColor(mode));
    }
}

void drawAhRow() {
    int rem10 = (int)roundf(bms.remainingAh * 10.0f);
    int tot10 = (int)roundf(bms.totalAh * 10.0f);
    StatusMode mode = getStatusMode();

    if (rem10 == prevRemAh10 && tot10 == prevTotAh10 && (uint8_t)mode == prevAhMode) {
        return;
    }
    prevRemAh10 = rem10;
    prevTotAh10 = tot10;
    prevAhMode  = (uint8_t)mode;

    // Clear inside the AH bracket opening (x=17..110, y=70..81)
    tft.fillRect(17, 70, 94, 12, COL_BG);

    uint16_t ahCol = (mode == MODE_IDLE || mode == MODE_IDLE_LOW) ? COL_SILVER : getModeColor(mode);

    char remStr[8];
    char totStr[8];
    if (bms.remainingAh < 9.95f) {
        snprintf(remStr, sizeof(remStr), "%.1f", bms.remainingAh);
    } else {
        snprintf(remStr, sizeof(remStr), "%.0f", bms.remainingAh);
    }
    snprintf(totStr, sizeof(totStr), "%.0f", bms.totalAh);

    tft.setFont(&Org_01);

    // Static "AH" labels matching UI.txt coordinates
    tft.setTextSize(1);
    tft.setTextColor(COL_AH_UNIT);
    tft.setCursor(49, 77);
    tft.print("AH");
    tft.setCursor(96, 77);
    tft.print("AH");

    // Right-align REMAINING_AH before x=47
    int16_t x1, y1;
    uint16_t w, h;
    tft.setTextSize(2);
    tft.setTextColor(ahCol);
    tft.getTextBounds(remStr, 0, 80, &x1, &y1, &w, &h);
    int remX = 47 - (int)w - x1;
    if (remX < 18) remX = 18;
    tft.setCursor(remX, 80);
    tft.print(remStr);

    // Right-align TOTAL_AH before x=94
    tft.getTextBounds(totStr, 0, 80, &x1, &y1, &w, &h);
    int totX = 94 - (int)w - x1;
    if (totX < 64) totX = 64;
    tft.setCursor(totX, 80);
    tft.print(totStr);

    tft.setFont(nullptr);
}

void drawStatusSection() {
    StatusMode mode = getStatusMode();
    if ((uint8_t)mode == prevStatusMode) return;
    prevStatusMode = (uint8_t)mode;

    // Clear status icon + label band (y=84..102)
    tft.fillRect(4, 84, 120, 19, COL_BG);

    const char* label = "IDLE";
    uint16_t col = getModeColor(mode);
    int textX = 42;

    switch (mode) {
        case MODE_CHARGING:
            // Green ghost (12x14) at (9, 87)
            tft.drawRGBBitmap(9, 87, image_ghost_green_pixels, image_paint_102_mask, 12, 14);
            label = "CHARGING";
            textX = 25;
            break;

        case MODE_DRAINING:
            // Red ghost (12x14) at (9, 87)
            tft.drawRGBBitmap(9, 87, image_paint_102_pixels, image_paint_102_mask, 12, 14);
            label = "DRAINING";
            textX = 25;
            break;

        case MODE_ALARM:
            // Red ghost (12x14) at (9, 87)
            tft.drawRGBBitmap(9, 87, image_paint_102_pixels, image_paint_102_mask, 12, 14);
            label = "ALARM!";
            textX = 32;
            break;

        case MODE_IDLE_LOW:
            // Orange ghost (12x14) at (9, 87)
            tft.drawRGBBitmap(9, 87, image_paint_102_1_pixels, image_paint_102_1_mask, 12, 14);
            label = "IDLE";
            textX = 44;
            break;

        case MODE_IDLE:
        default:
            // Cyan ghost (12x13) at (9, 87)
            tft.drawRGBBitmap(9, 87, image_paint_114_pixels, image_paint_114_mask, 12, 13);
            label = "IDLE";
            textX = 44;
            break;
    }

    tft.setFont(nullptr);
    tft.setTextSize(2);
    tft.setTextColor(col);
    tft.setCursor(textX, 87);
    tft.print(label);
}

void drawVoltageCurrent() {
    int v10 = (int)roundf(bms.packVoltage * 10.0f);
    int c10 = (int)roundf(fabsf(bms.packCurrent) * 10.0f);
    StatusMode mode = getStatusMode();

    if (v10 == prevVolt10 && c10 == prevCurr10 && (uint8_t)mode == prevVcMode) {
        return;
    }
    prevVolt10 = v10;
    prevCurr10 = c10;
    prevVcMode = (uint8_t)mode;

    // Clear Voltage/Current band (y=104..123) safely above bottom dashed line (y=126)
    tft.fillRect(4, 104, 120, 20, COL_BG);

    // Draw "V" and "A" unit labels at exact UI.txt coordinates
    tft.setFont(nullptr);
    tft.setTextSize(1);
    tft.setTextColor(COL_VA_UNIT);
    tft.setCursor(50, 115);
    tft.print("V");
    tft.setCursor(116, 115);
    tft.print("A");

    char vStr[10];
    char cStr[10];
    snprintf(vStr, sizeof(vStr), "%.1f", bms.packVoltage);

    float absCurr = fabsf(bms.packCurrent);
    if (absCurr >= 99.95f) {
        snprintf(cStr, sizeof(cStr), "%.0f", absCurr);
    } else {
        snprintf(cStr, sizeof(cStr), "%.1f", absCurr);
    }

    uint16_t currCol = (mode == MODE_IDLE || mode == MODE_IDLE_LOW) ? COL_SILVER : getModeColor(mode);

    int16_t x1, y1;
    uint16_t w, h;
    tft.setFont(&FreeSerifBold12pt7b);
    tft.setTextSize(1);

    // Right-align Voltage before "V" (x=48)
    tft.setTextColor(COL_SILVER);
    tft.getTextBounds(vStr, 0, 122, &x1, &y1, &w, &h);
    int vX = 48 - (int)w - x1;
    if (vX < 4) vX = 4;
    tft.setCursor(vX, 122);
    tft.print(vStr);

    // Right-align Current before "A" (x=114)
    tft.setTextColor(currCol);
    tft.getTextBounds(cStr, 0, 121, &x1, &y1, &w, &h);
    int cX = 114 - (int)w - x1;
    if (cX < 59) cX = 59;
    tft.setCursor(cX, 121);
    tft.print(cStr);

    tft.setFont(nullptr);
}

// ----------------------------------------------------------------------------
// MINI SPRITES FOR PELLET BAR & SCANNING SCREEN
// ----------------------------------------------------------------------------
void drawPacmanIcon(int cx, int cy, int r, bool open) {
    tft.fillCircle(cx, cy, r, COL_PAC_YELLOW);
    if (open) {
        tft.fillTriangle(cx, cy,
                         cx + r + 1, cy - r / 2 - 1,
                         cx + r + 1, cy + r / 2 + 1,
                         COL_BG);
    }
    tft.fillCircle(cx - r / 3, cy - r / 2, max(1, r / 5), COL_BG);
}

void drawMiniGhost(int cx, int cy, int r, uint16_t color) {
    tft.fillCircle(cx, cy - r / 3, r, color);
    tft.fillRect(cx - r, cy - r / 3, r * 2, r, color);
    int footW = (r * 2) / 3;
    for (int i = 0; i < 3; i++) {
        int fx = cx - r + i * footW;
        tft.fillTriangle(fx, cy + r / 2,
                         fx + footW / 2, cy + r,
                         fx + footW, cy + r / 2,
                         color);
    }
    tft.fillCircle(cx - r / 3, cy - r / 3, max(1, r / 4), COL_WHITE);
    tft.fillCircle(cx + r / 3, cy - r / 3, max(1, r / 4), COL_WHITE);
    tft.fillCircle(cx - r / 3, cy - r / 3, max(1, r / 6), COL_BG);
    tft.fillCircle(cx + r / 3, cy - r / 3, max(1, r / 6), COL_BG);
}
