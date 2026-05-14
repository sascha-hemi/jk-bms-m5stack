// BMS Monitor für M5Stack FIRE
// Unterstützt: JK BMS (Service FFE0) und JBD/DGJBD BMS (Service FF00)

#include <M5Stack.h>
#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <WiFi.h>
#include <string>

// ─── SK6812 LEDs (Seitenleiste M5Stack FIRE) ─────────────────────────────────
#define NUM_LEDS     10
#define LED_DATA_PIN 15
Adafruit_NeoPixel strip(NUM_LEDS, LED_DATA_PIN, NEO_GRB + NEO_KHZ800);

// ─── Konfiguration ────────────────────────────────────────────────────────────
#define FIXED_BLE_ADDRESS   ""
#define STALE_MS            15000

// ─── Einstellungen (NVS-gespeichert) ─────────────────────────────────────────
Preferences prefs;
uint8_t  cfgBrightness = 150;
uint16_t cfgInterval   = 2000;
uint8_t  cfgScanSec    = 12;
uint8_t  cfgLedBright  = 110;
uint16_t cfgDimTimeout = 60;
uint8_t  cfgDimBright  = 20;    // Helligkeit im gedimmten Zustand
uint8_t  settingsSel   = 0;

void loadPrefs() {
    prefs.begin("bms", true);
    cfgBrightness = prefs.getUChar ("brightness", 150);
    cfgInterval   = prefs.getUShort("interval",   2000);
    cfgScanSec    = prefs.getUChar ("scansec",    12);
    cfgLedBright  = prefs.getUChar ("ledbright",  110);
    cfgDimTimeout = prefs.getUShort("dimtimeout", 60);
    cfgDimBright  = prefs.getUChar ("dimbright",  20);
    prefs.end();
}
void savePrefs() {
    prefs.begin("bms", false);
    prefs.putUChar ("brightness", cfgBrightness);
    prefs.putUShort("interval",   cfgInterval);
    prefs.putUChar ("scansec",    cfgScanSec);
    prefs.putUChar ("ledbright",  cfgLedBright);
    prefs.putUShort("dimtimeout", cfgDimTimeout);
    prefs.putUChar ("dimbright",  cfgDimBright);
    prefs.end();
}

// ─── BMS-Typ ──────────────────────────────────────────────────────────────────
enum BmsType { BMS_UNKNOWN, BMS_JK, BMS_JBD };
BmsType bmsType = BMS_UNKNOWN;

// BLE-Profile
static BLEUUID JK_SVC    ("0000FFE0-0000-1000-8000-00805F9B34FB");
static BLEUUID JK_CHR    ("0000FFE1-0000-1000-8000-00805F9B34FB");
static BLEUUID JBD_SVC   ((uint16_t)0xFF00);
static BLEUUID JBD_NOTIFY((uint16_t)0xFF01);
static BLEUUID JBD_WRITE ((uint16_t)0xFF02);

// ─── JK-Kommandos ─────────────────────────────────────────────────────────────
static const uint8_t JK_ACTIVATE[]  = {0xAA, 0x55, 0x90, 0xEB};
static const uint8_t JK_CELL_INFO[] = {
    0x4E, 0x57, 0x00, 0x13, 0x00, 0x00, 0x00, 0x00,
    0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x68, 0x00, 0x00, 0x01, 0x29
};

// ─── JBD-Kommandos ────────────────────────────────────────────────────────────
static const uint8_t JBD_BASIC_INFO[] = {0xDD, 0xA5, 0x03, 0x00, 0xFF, 0xFD, 0x77};
static const uint8_t JBD_CELL_VOLT [] = {0xDD, 0xA5, 0x04, 0x00, 0xFF, 0xFC, 0x77};

// ─── Display-Konstanten ───────────────────────────────────────────────────────
#define LCD_W    320
#define LCD_H    240
#define TITLE_H   22
#define BTN_H     26
#define CONT_Y   (TITLE_H + 2)
#define CONT_H   (LCD_H - TITLE_H - BTN_H - 4)

#define C_BG     TFT_BLACK
#define C_TITLE  TFT_CYAN
#define C_WHITE  TFT_WHITE
#define C_GRAY   0x7BEF
#define C_GREEN  TFT_GREEN
#define C_YELLOW TFT_YELLOW
#define C_RED    TFT_RED
#define C_CYAN   0x07FF
#define C_ORANGE 0xFD20
#define C_DKGRAY 0x2104
#define C_SEL    0x0318  // Auswahlhintergrund (dunkelblau)

// ─── Sprite ───────────────────────────────────────────────────────────────────
TFT_eSprite spr = TFT_eSprite(&M5.Lcd);

// ─── Gefundene BLE-Geräte (für Geräteliste) ───────────────────────────────────
#define MAX_FOUND 8
struct FoundDevice {
    std::string addr;
    std::string name;
    BmsType     type;
};
FoundDevice foundDevices[MAX_FOUND];
uint8_t     nFound    = 0;
int8_t      listSel   = 0;

// ─── Akkudaten ────────────────────────────────────────────────────────────────
#define MAX_CELLS 24
#define MAX_TEMPS  8

struct BattData {
    float    voltage    = 0;
    float    current    = 0;
    float    power      = 0;
    uint8_t  soc        = 0;
    float    remainAh   = 0;
    float    totalAh    = 0;
    uint32_t cycles     = 0;
    uint8_t  nTemps     = 0;
    float    temps[MAX_TEMPS] = {};
    uint8_t  nCells     = 0;
    float    cells[MAX_CELLS] = {};
    float    cellAvg    = 0;
    float    cellDelta  = 0;
    uint8_t  maxCellIdx = 0;
    uint8_t  minCellIdx = 0;
    bool     chargeMOS  = false;
    bool     dischMOS   = false;
    uint16_t protStatus = 0;
    bool     valid      = false;
    uint32_t ts         = 0;
} batt;

// ─── BLE-Zustand ──────────────────────────────────────────────────────────────
BLEClient*               pClient = nullptr;
BLERemoteCharacteristic* pChrRW  = nullptr;
bool connected  = false;
bool doScan     = true;
bool doConnect  = false;
std::string foundAddr;
std::string foundName;

uint8_t           rxBuf[600];
volatile uint16_t rxLen    = 0;
uint16_t          rxExpect = 0;
volatile bool     rxReady  = false;

bool     jbdAskCells = false;
uint32_t lastReq     = 0;

// ─── UI ───────────────────────────────────────────────────────────────────────
uint8_t  curScreen  = 0;
uint32_t lastDraw   = 0;
bool     needRedraw = true;
char     statusMsg[96] = "Starte...";

// ─── Auto-Dim ─────────────────────────────────────────────────────────────────
uint32_t lastActivityMs = 0;
bool     isDimmed       = false;
bool     ledTorchMode   = false;
bool     btnBLongFired  = false;

// ─── LED-Animation ────────────────────────────────────────────────────────────
uint32_t lastLedMs  = 0;
uint8_t  ledAnimPos = 0;

// ─── Hilfsfunktionen ──────────────────────────────────────────────────────────
uint16_t socColor(uint8_t s)   { return s > 60 ? C_GREEN : s > 25 ? C_YELLOW : C_RED; }
uint16_t tempColor(float t)    { return (t>50||t<0) ? C_RED : (t>42||t<3) ? C_YELLOW : C_GREEN; }
uint16_t deltaColor(float dmV) { return dmV > 50 ? C_RED : dmV > 20 ? C_YELLOW : C_GREEN; }

// ─── BLE-Callbacks ────────────────────────────────────────────────────────────
class ClientCB : public BLEClientCallbacks {
    void onConnect(BLEClient*) override { connected=true; needRedraw=true; }
    void onDisconnect(BLEClient*) override {
        connected=false; pChrRW=nullptr; batt.valid=false;
        doScan=true; needRedraw=true;
        Serial.println("[BLE] Getrennt – neuer Scan");
    }
};

// Scan-Callback: sammelt ALLE benannten Geräte (kein frühzeitiger Stop)
class ScanCB : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice dev) override {
        std::string name = dev.getName();
        std::string addr = dev.getAddress().toString();
        if (name.empty()) return;  // namenlose Geräte überspringen

        // Duplikate prüfen
        for (uint8_t i = 0; i < nFound; i++)
            if (foundDevices[i].addr == addr) return;

        if (nFound >= MAX_FOUND) return;

        bool isJK  = (dev.haveServiceUUID() && dev.isAdvertisingService(JK_SVC))
                  || (name.length() >= 2 && name.substr(0,2) == "JK");
        bool isJBD =  dev.haveServiceUUID() && dev.isAdvertisingService(JBD_SVC);

        BmsType t = isJK ? BMS_JK : (isJBD ? BMS_JBD : BMS_UNKNOWN);
        foundDevices[nFound] = {addr, name, t};
        nFound++;
        Serial.printf("[SCAN] +%s '%s' [%s]\n", addr.c_str(), name.c_str(),
                      t==BMS_JK?"JK":t==BMS_JBD?"JBD":"?");
    }
};

void notifyCB(BLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
    if (bmsType == BMS_JK) {
        if (len >= 4 && data[0] == 0x4E && data[1] == 0x57) {
            rxLen    = 0;
            rxExpect = 2u + (((uint16_t)data[2] << 8) | data[3]);
        }
        if (rxLen + len > sizeof(rxBuf)) { rxLen = 0; return; }
        memcpy(rxBuf + rxLen, data, len);
        rxLen += len;
        if (rxExpect > 0 && rxLen >= rxExpect) rxReady = true;
    } else {
        if (len >= 4 && data[0] == 0xDD) {
            rxLen    = 0;
            uint8_t dLen = data[3];
            rxExpect = 4u + dLen + 3u;
        }
        if (rxLen + len > sizeof(rxBuf)) { rxLen = 0; return; }
        memcpy(rxBuf + rxLen, data, len);
        rxLen += len;
        if (rxExpect > 0 && rxLen >= rxExpect) rxReady = true;
    }
}

// ─── JK-Parser ───────────────────────────────────────────────────────────────
void parseJK(uint8_t* buf, uint16_t len) {
    if (len < 13 || buf[0] != 0x4E || buf[1] != 0x57) return;
    uint16_t total = 2u + (((uint16_t)buf[2] << 8) | buf[3]);
    if (len < total || buf[8] != 0x06) return;

    uint32_t calc = 0;
    for (uint16_t i = 0; i < total - 4; i++) calc += buf[i];
    uint32_t rx = ((uint32_t)buf[total-4]<<24)|((uint32_t)buf[total-3]<<16)|
                  ((uint32_t)buf[total-2]<<8)|buf[total-1];
    if (calc != rx) Serial.println("[JK] Prüfsumme falsch");

    uint8_t  dataLen = buf[11];
    uint8_t* d       = buf + 12;
    uint16_t pos     = 0;

    while (pos < dataLen) {
        uint8_t reg = d[pos++];
        if (reg == 0x68) break;
        switch (reg) {
        case 0x79: {
            uint8_t cLen = d[pos++];
            uint8_t n = cLen / 3; batt.nCells = (n > MAX_CELLS) ? MAX_CELLS : n;
            for (uint8_t i = 0; i < batt.nCells && pos+2 < dataLen; i++) {
                pos++;
                batt.cells[i] = (((uint16_t)d[pos]<<8)|d[pos+1]) / 1000.0f; pos += 2;
            }
            break;
        }
        case 0x80: if (pos+1<dataLen) { batt.cellAvg  = (((uint16_t)d[pos]<<8)|d[pos+1])/1000.0f; pos+=2; } break;
        case 0x81: if (pos+1<dataLen) { batt.cellDelta = (((uint16_t)d[pos]<<8)|d[pos+1])/1000.0f; pos+=2; } break;
        case 0x82: if (pos<dataLen)   { batt.maxCellIdx = d[pos++]; } break;
        case 0x83: if (pos<dataLen)   { batt.minCellIdx = d[pos++]; } break;
        case 0x84: if (pos+1<dataLen) { batt.nTemps=max((int)batt.nTemps,1); batt.temps[0]=(((uint16_t)d[pos]<<8)|d[pos+1])/10.0f-273.1f; pos+=2; } break;
        case 0x85: if (pos+1<dataLen) { batt.nTemps=max((int)batt.nTemps,2); batt.temps[1]=(((uint16_t)d[pos]<<8)|d[pos+1])/10.0f-273.1f; pos+=2; } break;
        case 0x86: pos+=2; break;
        case 0x87: if (pos+1<dataLen) { uint16_t s=(((uint16_t)d[pos]<<8)|d[pos+1]); pos+=2; batt.chargeMOS=(s>>1)&1; batt.dischMOS=(s>>2)&1; } break;
        case 0x88: if (pos+3<dataLen) { batt.totalAh =(((uint32_t)d[pos]<<24)|((uint32_t)d[pos+1]<<16)|((uint32_t)d[pos+2]<<8)|d[pos+3])/1000.0f; pos+=4; } break;
        case 0x89: if (pos+3<dataLen) { batt.remainAh=(((uint32_t)d[pos]<<24)|((uint32_t)d[pos+1]<<16)|((uint32_t)d[pos+2]<<8)|d[pos+3])/1000.0f; pos+=4; } break;
        case 0x8A: pos+=4; break;
        case 0x8B: if (pos+3<dataLen) { batt.cycles=((uint32_t)d[pos]<<24)|((uint32_t)d[pos+1]<<16)|((uint32_t)d[pos+2]<<8)|d[pos+3]; pos+=4; } break;
        case 0x8C: pos+=4; break;
        case 0x8D: pos+=4; break;
        case 0x8E: if (pos+3<dataLen) { batt.voltage=(((uint32_t)d[pos]<<24)|((uint32_t)d[pos+1]<<16)|((uint32_t)d[pos+2]<<8)|d[pos+3])/1000.0f; pos+=4; } break;
        case 0x8F: if (pos+3<dataLen) { int32_t v=((int32_t)d[pos]<<24)|((int32_t)d[pos+1]<<16)|((int32_t)d[pos+2]<<8)|d[pos+3]; pos+=4; batt.current=v/1000.0f; batt.power=batt.voltage*batt.current; } break;
        case 0x90: if (pos<dataLen)   { batt.soc=d[pos++]; } break;
        case 0x91: case 0x92: case 0x93: case 0x94: case 0x95:
        case 0x96: case 0x97: case 0x98: case 0x99: case 0x9A: case 0x9B: pos+=4; break;
        case 0x9C: case 0x9D: pos+=1; break;
        case 0x9E: case 0x9F: pos+=2; break;
        default: pos = dataLen; break;
        }
    }

    if (batt.nCells > 0 && batt.minCellIdx == 0) {
        float vmin=9999, vmax=0;
        for (int i=0;i<batt.nCells;i++) {
            if (batt.cells[i]<vmin){vmin=batt.cells[i];batt.minCellIdx=i+1;}
            if (batt.cells[i]>vmax){vmax=batt.cells[i];batt.maxCellIdx=i+1;}
        }
    }

    batt.valid = true; batt.ts = millis();
    Serial.printf("[JK] %.2fV %+.2fA SOC=%u%%\n", batt.voltage, batt.current, batt.soc);
}

// ─── JBD-Parser ──────────────────────────────────────────────────────────────
bool validateJBD(uint8_t* buf, uint16_t len) {
    if (len < 7 || buf[0] != 0xDD || buf[2] != 0x00) return false;
    uint8_t dLen = buf[3];
    if ((uint16_t)(4 + dLen + 3) > len) return false;
    uint32_t sum = 0;
    for (int i = 2; i < 4 + dLen; i++) sum += buf[i];
    uint16_t chkRx   = ((uint16_t)buf[4+dLen]<<8) | buf[5+dLen];
    uint16_t chkCalc = (uint16_t)(0x10000u - (sum & 0xFFFF));
    return chkRx == chkCalc;
}

void parseJBDBasic(uint8_t* d, uint8_t dLen) {
    if (dLen < 13) return;
    uint16_t i = 0;
    auto u16 = [&]() -> uint16_t { if(i+1>=dLen) return 0; uint16_t v=((uint16_t)d[i]<<8)|d[i+1]; i+=2; return v; };
    batt.voltage  = u16() * 0.01f;
    int16_t rawI  = (int16_t)u16(); batt.current = rawI * 0.01f;
    batt.power    = batt.voltage * batt.current;
    batt.remainAh = u16() * 0.01f;
    batt.totalAh  = u16() * 0.01f;
    batt.cycles   = u16();
    u16(); u16(); u16();   // Datum, Balancer low/high
    batt.protStatus = u16();
    i++;                   // Firmware-Version
    batt.soc       = d[i++];
    uint8_t fet    = d[i++];
    batt.chargeMOS = (fet >> 0) & 1;
    batt.dischMOS  = (fet >> 1) & 1;
    batt.nCells    = d[i++];
    uint8_t nNTC   = d[i++];
    batt.nTemps    = (nNTC > MAX_TEMPS) ? MAX_TEMPS : nNTC;
    for (uint8_t t = 0; t < batt.nTemps && i+1 < dLen; t++)
        batt.temps[t] = u16() * 0.1f - 273.1f;
    Serial.printf("[JBD-B] %.2fV %+.2fA SOC=%u%% %.1f/%.1fAh\n",
                  batt.voltage, batt.current, batt.soc, batt.remainAh, batt.totalAh);
}

void parseJBDCells(uint8_t* d, uint8_t dLen) {
    uint8_t n = dLen / 2;
    if (n > MAX_CELLS) n = MAX_CELLS;
    batt.nCells = n;
    float vmin=9999, vmax=0, vsum=0;
    for (uint8_t i = 0; i < n; i++) {
        batt.cells[i] = (((uint16_t)d[i*2]<<8)|d[i*2+1]) * 0.001f;
        vsum += batt.cells[i];
        if (batt.cells[i] < vmin) { vmin=batt.cells[i]; batt.minCellIdx=i+1; }
        if (batt.cells[i] > vmax) { vmax=batt.cells[i]; batt.maxCellIdx=i+1; }
    }
    batt.cellAvg   = n>0 ? vsum/n : 0;
    batt.cellDelta = vmax - vmin;
}

void parseJBD(uint8_t* buf, uint16_t len) {
    if (!validateJBD(buf, len)) Serial.println("[JBD] Prüfsumme falsch");
    uint8_t reg  = buf[1];
    uint8_t dLen = buf[3];
    uint8_t* d   = buf + 4;
    if      (reg == 0x03) parseJBDBasic(d, dLen);
    else if (reg == 0x04) parseJBDCells(d, dLen);
    batt.valid = true; batt.ts = millis(); needRedraw = true;
}

void parseFrame(uint8_t* buf, uint16_t len) {
    if      (bmsType == BMS_JK  && len>1 && buf[0]==0x4E && buf[1]==0x57) parseJK (buf, len);
    else if (bmsType == BMS_JBD && len>0 && buf[0]==0xDD)                  parseJBD(buf, len);
}

// ─── Geräteliste (blockierende UI nach dem Scan) ──────────────────────────────
void drawDeviceList() {
    const int ROW_H  = 28;
    const int LIST_Y = CONT_Y + 20;  // Platz für "N Gerät(e) gefunden"
    const int MAX_VIS = (LCD_H - BTN_H - LIST_Y) / ROW_H;

    spr.fillSprite(C_BG);

    // Titelzeile
    spr.fillRect(0, 0, LCD_W, TITLE_H, 0x0010);
    spr.setTextSize(1); spr.setTextColor(C_TITLE, 0x0010);
    spr.setCursor(4, 7); spr.print("BMS auswaehlen");

    // Button-Leiste
    int by = LCD_H - BTN_H;
    spr.fillRect(0, by, LCD_W, BTN_H, C_DKGRAY);
    spr.setTextColor(C_WHITE, C_DKGRAY);
    spr.setCursor(4, by+9);                spr.print("[A] \x1E");
    spr.setCursor((LCD_W-72)/2, by+9);     spr.print("[B] Verbinden");
    spr.setCursor(LCD_W-40, by+9);         spr.print("[C] \x1F");

    // Info-Zeile
    spr.setTextColor(C_GRAY, C_BG);
    spr.setCursor(4, CONT_Y+4);
    if (nFound == 0) {
        spr.setTextColor(C_YELLOW, C_BG);
        spr.print("Kein BMS gefunden.  [B]=Nochmal scannen");
    } else {
        spr.printf("%u Geraet(e) gefunden:", nFound);
    }

    // Sichtfenster (Scrolling)
    int8_t scrollTop = 0;
    if (listSel >= MAX_VIS) scrollTop = listSel - MAX_VIS + 1;

    for (int8_t i = scrollTop; i < nFound && (i - scrollTop) < MAX_VIS; i++) {
        int ry = LIST_Y + (i - scrollTop) * ROW_H;
        bool sel = (i == listSel);

        uint16_t rowBg = sel ? C_SEL : C_BG;
        spr.fillRect(0, ry, LCD_W, ROW_H, rowBg);

        // Auswahlpfeil
        spr.setTextColor(sel ? C_WHITE : C_BG, rowBg);
        spr.setCursor(4, ry + 10); spr.print("\x10");  // ►

        // Name
        spr.setTextColor(sel ? C_WHITE : C_GRAY, rowBg);
        spr.setCursor(18, ry + 4);
        // Name kürzen wenn zu lang
        std::string disp = foundDevices[i].name;
        if (disp.length() > 22) disp = disp.substr(0,21) + "..";
        spr.print(disp.c_str());

        // Adresse (klein, 2. Zeile)
        spr.setTextColor(sel ? C_CYAN : 0x4208, rowBg);
        spr.setCursor(18, ry + 16);
        spr.print(foundDevices[i].addr.c_str());

        // Typ-Badge
        const char* badge = foundDevices[i].type==BMS_JK ? "[JK]" :
                            foundDevices[i].type==BMS_JBD? "[JBD]" : "[?]";
        uint16_t bc = foundDevices[i].type==BMS_JK ? C_CYAN :
                      foundDevices[i].type==BMS_JBD? C_GREEN : C_YELLOW;
        spr.setTextColor(bc, rowBg);
        spr.setCursor(LCD_W - (int)strlen(badge)*6 - 6, ry + 10);
        spr.print(badge);

        // Trennlinie
        if (i < nFound-1)
            spr.drawFastHLine(0, ry + ROW_H - 1, LCD_W, C_DKGRAY);
    }

    spr.pushSprite(0, 0);
}

// Blockiert bis Gerät gewählt oder Rescan gewünscht
// Gibt true zurück wenn ein Gerät ausgewählt wurde, false wenn Rescan.
bool showDeviceList() {
    listSel = 0;
    drawDeviceList();

    while (true) {
        M5.update();
        bool changed = false;

        if (M5.BtnA.wasPressed()) {
            if (nFound > 0) { listSel = (listSel - 1 + nFound) % nFound; changed = true; }
        }
        if (M5.BtnC.wasPressed()) {
            if (nFound > 0) { listSel = (listSel + 1) % nFound; changed = true; }
        }
        if (M5.BtnB.wasPressed()) {
            if (nFound == 0) return false;  // Rescan
            // Gerät übernehmen
            foundAddr = foundDevices[listSel].addr;
            foundName = foundDevices[listSel].name;
            bmsType   = foundDevices[listSel].type;
            return true;
        }

        if (changed) drawDeviceList();
        delay(30);
    }
}

// ─── BLE-Verbindung ───────────────────────────────────────────────────────────
void startScan() {
    doScan  = false;
    nFound  = 0;
    listSel = 0;
    bmsType = BMS_UNKNOWN;
    foundAddr.clear(); foundName.clear();

    if (strlen(FIXED_BLE_ADDRESS) > 0) {
        foundAddr = FIXED_BLE_ADDRESS;
        doConnect = true; return;
    }

    // Scan-Status im Sprite anzeigen
    spr.fillSprite(C_BG);
    spr.fillRect(0, 0, LCD_W, TITLE_H, 0x0010);
    spr.setTextColor(C_TITLE, 0x0010); spr.setTextSize(1);
    spr.setCursor(4, 7); spr.print("BMS Scan...");
    spr.setTextColor(C_GRAY, C_BG); spr.setCursor(10, CONT_Y+20);
    spr.printf("Suche %ds lang nach BMS-Geraeten...", cfgScanSec);
    spr.pushSprite(0, 0);

    BLEScan* scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(new ScanCB(), true);
    scan->setActiveScan(true);
    scan->setInterval(100); scan->setWindow(99);
    scan->start(cfgScanSec, false);

    Serial.printf("[SCAN] Fertig: %u Geraet(e) gefunden\n", nFound);

    // Auto-Auswahl wenn genau ein passendes BMS gefunden
    uint8_t nKnown = 0; int8_t knownIdx = -1;
    for (uint8_t i = 0; i < nFound; i++) {
        if (foundDevices[i].type != BMS_UNKNOWN) { nKnown++; knownIdx = i; }
    }
    if (nKnown == 1) {
        foundAddr = foundDevices[knownIdx].addr;
        foundName = foundDevices[knownIdx].name;
        bmsType   = foundDevices[knownIdx].type;
        Serial.printf("[SCAN] Auto-Auswahl: %s\n", foundName.c_str());
        doConnect = true; needRedraw = true;
        return;
    }

    // Geräteliste zeigen – blockiert bis Auswahl
    bool selected = showDeviceList();
    if (!selected) {
        // Rescan
        doScan = true;
    } else {
        doConnect = true;
    }
    needRedraw = true;
}

void connectBLE() {
    doConnect = false;
    if (foundAddr.empty()) { doScan = true; return; }

    // Verbindungsscreen
    spr.fillSprite(C_BG);
    spr.fillRect(0, 0, LCD_W, TITLE_H, 0x0010);
    spr.setTextColor(C_TITLE, 0x0010); spr.setTextSize(1);
    spr.setCursor(4, 7); spr.print("Verbinde...");
    spr.setTextColor(C_GRAY, C_BG); spr.setCursor(10, CONT_Y+20);
    spr.printf("Verbinde mit: %s", foundName.empty() ? foundAddr.c_str() : foundName.c_str());
    spr.pushSprite(0, 0);

    Serial.printf("[BLE] Verbinde %s\n", foundAddr.c_str());

    if (!pClient) {
        pClient = BLEDevice::createClient();
        pClient->setClientCallbacks(new ClientCB());
    } else if (pClient->isConnected()) {
        pClient->disconnect(); delay(400);
    }

    if (!pClient->connect(BLEAddress(foundAddr))) {
        snprintf(statusMsg, sizeof(statusMsg), "Verbindung fehlgeschlagen. [B]=Retry");
        needRedraw = true; return;
    }

    // JK-Service versuchen (wenn typ JK oder unbekannt)
    if (bmsType == BMS_JK || bmsType == BMS_UNKNOWN) {
        BLERemoteService* svc = pClient->getService(JK_SVC);
        if (svc) {
            BLERemoteCharacteristic* chr = svc->getCharacteristic(JK_CHR);
            if (chr) {
                if (chr->canNotify()) chr->registerForNotify(notifyCB);
                pChrRW = chr; bmsType = BMS_JK;
                chr->writeValue((uint8_t*)JK_ACTIVATE, sizeof(JK_ACTIVATE), false);
                delay(300);
                Serial.println("[BLE] JK BMS bereit");
                goto connected_ok;
            }
        }
        if (bmsType == BMS_JK) {
            pClient->disconnect();
            snprintf(statusMsg, sizeof(statusMsg), "JK-Service nicht gefunden.");
            needRedraw = true; return;
        }
    }

    {   // JBD-Service
        BLERemoteService* svc = pClient->getService(JBD_SVC);
        if (!svc) {
            pClient->disconnect();
            snprintf(statusMsg, sizeof(statusMsg), "Kein BMS-Service (JK/JBD) gefunden.");
            needRedraw = true; return;
        }
        BLERemoteCharacteristic* chrN = svc->getCharacteristic(JBD_NOTIFY);
        if (chrN && chrN->canNotify()) chrN->registerForNotify(notifyCB);
        pChrRW = svc->getCharacteristic(JBD_WRITE);
        if (!pChrRW) {
            pClient->disconnect();
            snprintf(statusMsg, sizeof(statusMsg), "JBD Write-Char nicht gefunden.");
            needRedraw = true; return;
        }
        bmsType = BMS_JBD;
        Serial.println("[BLE] JBD BMS bereit");
    }

connected_ok:
    snprintf(statusMsg, sizeof(statusMsg), "%s: %s",
             bmsType==BMS_JK?"JK":"JBD",
             foundName.empty() ? foundAddr.c_str() : foundName.c_str());
    lastReq = 0; needRedraw = true;
}

void sendRequest() {
    if (!connected || !pChrRW) return;
    if (bmsType == BMS_JK) {
        pChrRW->writeValue((uint8_t*)JK_CELL_INFO, sizeof(JK_CELL_INFO), false);
    } else {
        if (jbdAskCells)
            pChrRW->writeValue((uint8_t*)JBD_CELL_VOLT,  sizeof(JBD_CELL_VOLT),  false);
        else
            pChrRW->writeValue((uint8_t*)JBD_BASIC_INFO, sizeof(JBD_BASIC_INFO), false);
        jbdAskCells = !jbdAskCells;
    }
}

// ─── Display ─────────────────────────────────────────────────────────────────
void drawTitleBar(const char* title) {
    spr.fillRect(0, 0, LCD_W, TITLE_H, 0x0010);
    spr.setTextSize(1);

    // Titel links
    spr.setTextColor(C_TITLE, 0x0010);
    spr.setCursor(4, 7); spr.print(title);

    // CHG/IDL/DCH mittig
    if (batt.valid) {
        bool chg = batt.current < -0.05f, dch = batt.current > 0.05f;
        const char* mode = chg ? "CHG" : (dch ? "DCH" : "IDL");
        uint16_t mc = chg ? C_CYAN : (dch ? C_ORANGE : C_GRAY);
        spr.setTextColor(mc, 0x0010);
        spr.setCursor((LCD_W - 18) / 2, 7); spr.print(mode);
    }

    // Interner Akkustand (IP5306)
    int  intBatt = M5.Power.getBatteryLevel();
    bool intChg  = M5.Power.isCharging();
    char ibuf[12];
    snprintf(ibuf, sizeof(ibuf), intChg ? "Int:%d%%+" : "Int:%d%%", intBatt);
    spr.setTextColor(intBatt > 30 ? C_GREEN : C_RED, 0x0010);
    spr.setCursor(LCD_W - (int)strlen(ibuf)*6 - 54, 7); spr.print(ibuf);

    // Verbindungsstatus
    uint32_t age = batt.valid ? (millis()-batt.ts)/1000 : 9999;
    const char* s; uint16_t c;
    if (!connected)       { s="Offline";  c=C_RED;    }
    else if (!batt.valid) { s="Warte..."; c=C_YELLOW; }
    else if (age>10)      { s="Veraltet"; c=C_YELLOW; }
    else                  { s="Live";     c=C_GREEN;  }
    spr.setTextColor(c, 0x0010);
    spr.setCursor(LCD_W-(int)strlen(s)*6-4, 7); spr.print(s);
}

void drawBtnBar(const char* l, const char* m, const char* r) {
    int y = LCD_H - BTN_H;
    spr.fillRect(0, y, LCD_W, BTN_H, C_DKGRAY);
    spr.setTextSize(1); spr.setTextColor(C_WHITE, C_DKGRAY);
    spr.setCursor(4, y+9); spr.print(l);
    spr.setCursor((LCD_W-(int)strlen(m)*6)/2, y+9); spr.print(m);
    spr.setCursor(LCD_W-(int)strlen(r)*6-4, y+9); spr.print(r);
}

// ── Screen 0: Übersicht ───────────────────────────────────────────────────────
void drawOverview() {
    const char* brand = (bmsType==BMS_JK) ? "JK" : (bmsType==BMS_JBD) ? "JBD" : "BMS";
    char title[24]; snprintf(title, sizeof(title), "%s Monitor", brand);
    drawTitleBar(title);
    drawBtnBar("< Vor", ledTorchMode ? "[Licht]|Scan" : "Licht|Scan", "Nach >");

    bool ok = batt.valid && (millis()-batt.ts < STALE_MS);

    if (!connected && !batt.valid) {
        spr.setTextSize(1);
        spr.setTextColor(C_YELLOW, C_BG); spr.setCursor(6, CONT_Y+28); spr.print("Nicht verbunden.");
        spr.setTextColor(C_GRAY,   C_BG); spr.setCursor(6, CONT_Y+46); spr.print("Handy-App ggf. vom BMS trennen.");
        spr.setCursor(6, CONT_Y+62); spr.print("Taste B: Scan & Verbinden");
        spr.setTextColor(0x4208, C_BG); spr.setCursor(6, CONT_Y+82); spr.print(statusMsg);
        return;
    }

    uint16_t fg = ok ? C_WHITE : C_GRAY;

    // ── SOC: Balken + große Prozentzahl ───────────────────────────────────────
    int y = CONT_Y + 6;
    spr.setTextSize(1); spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y+6); spr.print("SOC");
    spr.drawRect(36, y, 198, 20, C_GRAY);
    int fill = ok ? (int)(batt.soc * 196 / 100) : 0;
    spr.fillRect(37, y+1, fill, 18, ok ? socColor(batt.soc) : C_DKGRAY);
    spr.fillRect(37+fill, y+1, 196-fill, 18, C_BG);
    spr.setTextSize(3); spr.setTextColor(ok ? socColor(batt.soc) : C_GRAY, C_BG);
    spr.setCursor(242, y-1);
    if (ok) spr.printf("%3u%%", batt.soc); else spr.print("--%");
    y += 30;

    // ── Spannung ─────────────────────────────────────────────────────────────
    spr.setTextSize(1); spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y+10); spr.print("Spannung");
    spr.setTextSize(3); spr.setTextColor(fg, C_BG); spr.setCursor(112, y);
    if (ok) spr.printf("%.2fV", batt.voltage); else spr.print("--.--V");
    y += 32;

    // ── Strom ─────────────────────────────────────────────────────────────────
    bool chg=(ok&&batt.current<-0.05f), dch=(ok&&batt.current>0.05f);
    uint16_t ic = chg ? C_CYAN : (dch ? C_ORANGE : fg);
    spr.setTextSize(1); spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y+10); spr.print("Strom");
    spr.setTextSize(3); spr.setTextColor(ic, C_BG); spr.setCursor(112, y);
    if (ok) spr.printf("%+.2fA", batt.current); else spr.print("--.--A");
    y += 32;

    // ── Leistung ──────────────────────────────────────────────────────────────
    spr.setTextSize(1); spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y+10); spr.print("Leistung");
    spr.setTextSize(3); spr.setTextColor(fg, C_BG); spr.setCursor(112, y);
    if (ok) spr.printf("%+.1fW", batt.power); else spr.print("--.-W");
    y += 32;

    // ── Kapazität (size 2, etwas kleiner) ─────────────────────────────────────
    spr.setTextSize(1); spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y+5); spr.print("Kapazitaet");
    spr.setTextSize(2); spr.setTextColor(fg, C_BG); spr.setCursor(112, y);
    if (ok) spr.printf("%.1f/%.1fAh", batt.remainAh, batt.totalAh);
    else    spr.print("--.-/--.-Ah");
    y += 24;

    // ── Datenalter ────────────────────────────────────────────────────────────
    if (batt.valid) {
        uint32_t age = (millis()-batt.ts)/1000;
        spr.setTextSize(1); spr.setTextColor(age>8 ? C_YELLOW : C_GRAY, C_BG);
        spr.setCursor(4, y+2); spr.printf("Daten: vor %us", age);
    }
}

// ── Screen 1: Zellspannungen ──────────────────────────────────────────────────
void drawCells() {
    drawTitleBar("Zellspannungen");
    drawBtnBar("< Vor", ledTorchMode ? "[Licht]|Scan" : "Licht|Scan", "Nach >");

    bool ok = batt.valid && (millis()-batt.ts<STALE_MS);
    if (!ok || batt.nCells==0) {
        spr.setTextSize(1); spr.setTextColor(C_YELLOW,C_BG);
        spr.setCursor(10, CONT_Y+40); spr.print("Keine Zelldaten verfuegbar.");
        return;
    }
    float dmv = batt.cellDelta*1000.0f;
    spr.setTextSize(1); spr.setTextColor(deltaColor(dmv),C_BG);
    spr.setCursor(4, CONT_Y+2);
    spr.printf("Delta:%.0fmV  Min:#%02u  Max:#%02u  (%u Zellen)",
               dmv, batt.minCellIdx, batt.maxCellIdx, batt.nCells);

    bool bigFont = batt.nCells <= 8;
    int cols=bigFont?2:3, rowH=bigFont?22:16, startY=CONT_Y+18;
    for (int i=0;i<batt.nCells;i++) {
        int x=(i%cols)*(LCD_W/cols)+4, y=startY+(i/cols)*rowH;
        if (y+rowH>LCD_H-BTN_H) break;
        uint16_t col = (batt.minCellIdx>0&&(i+1)==batt.minCellIdx) ? C_RED :
                       (batt.maxCellIdx>0&&(i+1)==batt.maxCellIdx) ? C_GREEN : C_WHITE;
        spr.setTextSize(bigFont?2:1); spr.setTextColor(col,C_BG);
        spr.setCursor(x,y); spr.printf("#%02d: %.3f V", i+1, batt.cells[i]);
    }
}

// ── Screen 2: Details (kompakt, alle Infos passen) ───────────────────────────
void drawDetails() {
    drawTitleBar("Akku-Details");
    drawBtnBar("< Vor", ledTorchMode ? "[Licht]|Scan" : "Licht|Scan", "Nach >");

    bool ok = batt.valid && (millis()-batt.ts<STALE_MS);
    uint16_t fg = ok ? C_WHITE : C_GRAY;
    int y = CONT_Y+4;
    const int LH = 18;  // Zeilenhöhe – passt jetzt alles rein
    spr.setTextSize(1);

    // Hilfslambda: Label links, Cursor auf Spalte 130 für Wert
    auto lbl = [&](const char* s) {
        spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y); spr.print(s);
        spr.setCursor(130, y);
    };

    // BMS-Typ
    lbl("BMS-Typ:");
    spr.setTextColor(C_CYAN, C_BG);
    spr.print(bmsType==BMS_JK ? "JK BMS" : bmsType==BMS_JBD ? "JBD BMS" : "Unbekannt");
    y += LH;

    // Zyklen
    lbl("Zyklen:");
    spr.setTextColor(fg, C_BG);
    if (ok) spr.print(batt.cycles); else spr.print("--");
    y += LH;

    // Kapazität (eine Zeile)
    lbl("Kapazitaet:");
    spr.setTextColor(fg, C_BG);
    if (ok) spr.printf("%.1f / %.1f Ah", batt.remainAh, batt.totalAh);
    else    spr.print("--.- / --.- Ah");
    y += LH;

    // MOSFET (eine Zeile)
    lbl("MOSFET:");
    spr.setTextColor(C_GRAY, C_BG); spr.print("L=");
    spr.setTextColor(ok?(batt.chargeMOS?C_GREEN:C_RED):C_GRAY, C_BG);
    spr.print(ok?(batt.chargeMOS?"EIN":"AUS"):"--");
    spr.setTextColor(C_GRAY, C_BG); spr.print("  E=");
    spr.setTextColor(ok?(batt.dischMOS?C_GREEN:C_RED):C_GRAY, C_BG);
    spr.print(ok?(batt.dischMOS?"EIN":"AUS"):"--");
    y += LH;

    // Schutzstatus
    lbl("Schutz:");
    spr.setTextColor(ok?(batt.protStatus?C_RED:C_GREEN):C_GRAY, C_BG);
    if (ok) { if (!batt.protStatus) spr.print("OK"); else spr.printf("0x%04X", batt.protStatus); }
    else spr.print("--");
    y += LH;

    // Temperaturen (alle auf einer Zeile)
    lbl("Temp:");
    if (ok && batt.nTemps > 0) {
        int tx = 130;
        for (int i = 0; i < batt.nTemps && i < 5; i++) {
            spr.setTextColor(tempColor(batt.temps[i]), C_BG);
            spr.setCursor(tx, y); spr.printf("%.1f\xB0", batt.temps[i]);
            tx += 58;
        }
    } else {
        spr.setTextColor(C_GRAY, C_BG); spr.print("--");
    }
    y += LH;

    // Interner Akku (IP5306)
    lbl("Int.Akku (M5):");
    int ib = M5.Power.getBatteryLevel();
    bool ic = M5.Power.isCharging();
    spr.setTextColor(ib>30?C_GREEN:C_RED, C_BG);
    spr.printf("%d%%%s", ib, ic?" (laedt)":"");
    y += LH;

    // BLE-Adresse
    spr.setTextColor(C_GRAY, C_BG); spr.setCursor(4, y); spr.print("BLE:");
    spr.setTextColor(0x4208, C_BG); spr.setCursor(34, y);
    spr.print(foundAddr.empty() ? "-" : foundAddr.c_str());
}

// ─── LED SOC-Balken + Lade/Entlade-Animation ──────────────────────────────────
void updateLEDs() {
    if (ledTorchMode) {
        strip.setBrightness(255);
        for (uint8_t i = 0; i < 10; i++) strip.setPixelColor(i, strip.Color(255, 255, 255));
        strip.show();
        return;
    }
    if (!batt.valid || cfgLedBright == 0) { strip.clear(); strip.show(); return; }

    strip.setBrightness(cfgLedBright);

    bool chg = batt.current < -0.05f;
    bool dch = batt.current >  0.05f;
    float absA = fabs(batt.current);

    if (chg || dch) {
        uint32_t interval = (uint32_t)constrain(800.0f / fmax(absA, 0.2f), 80.0f, 800.0f);
        if (millis() - lastLedMs >= interval) {
            lastLedMs = millis();
            ledAnimPos = (ledAnimPos + 1) % 5;
        }
    }

    strip.clear();

    // LEDs 5–9: SOC-Balken (links), von unten (9) nach oben (5), oben = 100%
    uint8_t lit = (uint8_t)((batt.soc + 10) / 20);
    if (lit > 5) lit = 5;
    uint32_t socCol = batt.soc > 60 ? strip.Color(0,110,0)
                    : batt.soc > 25 ? strip.Color(110,90,0)
                    :                 strip.Color(110,0,0);
    for (uint8_t i = 0; i < lit; i++) strip.setPixelColor(5 + i, socCol);

    // LEDs 0–4: Lade-/Entlade-Animation (rechts), oben = LED 0, unten = LED 4
    if (chg) {
        // Laden: Punkt wandert von unten (4) nach oben (0)
        strip.setPixelColor(4 - ledAnimPos, strip.Color(0, 80, 160));
    } else if (dch) {
        // Entladen: Punkt wandert von oben (0) nach unten (4)
        strip.setPixelColor(ledAnimPos, strip.Color(160, 60, 0));
    }

    strip.show();
}

// ─── Einstellungsseite ────────────────────────────────────────────────────────
void drawSettings() {
    drawTitleBar("Einstellungen");

    static const uint16_t intervalOpts[] = {1000, 2000, 5000, 10000};
    static const uint8_t  scanOpts[]     = {8, 12, 20};
    static const uint8_t  ledOpts[]      = {0, 3, 40, 80, 110, 160};
    static const char*    ledLabels[]    = {"Aus", "Nacht", "25%", "50%", "75%", "100%"};
    static const uint16_t dimOpts[]      = {0, 15, 30, 60, 120, 300};
    static const char*    dimLabels[]    = {"Aus", "15s", "30s", "1min", "2min", "5min"};
    static const uint8_t  dimBrOpts[]   = {5, 10, 20, 40, 70};
    static const char*    dimBrLabels[] = {"5", "10", "20", "40", "70"};

    const char* labels[] = { "Helligkeit", "Aktualisierung", "Scan-Dauer", "LED-Leiste", "Auto-Dim", "Dim-Helligkeit" };

    int y = CONT_Y + 2;
    int rowH = 31;

    for (uint8_t i = 0; i < 6; i++) {
        bool sel = (settingsSel == i);
        uint16_t bg = sel ? C_SEL : C_BG;
        spr.fillRect(0, y, LCD_W, rowH - 1, bg);

        spr.setTextSize(1);
        spr.setTextColor(sel ? C_WHITE : C_GRAY, bg);
        spr.setCursor(8, y + 2);
        spr.print(labels[i]);

        spr.setTextSize(2);
        spr.setTextColor(sel ? C_CYAN : C_WHITE, bg);
        spr.setCursor(8, y + 13);

        if (i == 0) {
            spr.printf("< %3d >", cfgBrightness);
        } else if (i == 1) {
            uint16_t v = cfgInterval / 1000, r = cfgInterval % 1000;
            if (r == 0) spr.printf("<  %ds  >", v);
            else        spr.printf("< %d.%ds >", v, r/100);
        } else if (i == 2) {
            spr.printf("<  %ds  >", cfgScanSec);
        } else if (i == 3) {
            uint8_t j = 0; while (j < 5 && ledOpts[j] != cfgLedBright) j++;
            spr.printf("< %s >", ledLabels[j]);
        } else if (i == 4) {
            uint8_t j = 0; while (j < 5 && dimOpts[j] != cfgDimTimeout) j++;
            spr.printf("< %s >", dimLabels[j]);
        } else {
            uint8_t j = 0; while (j < 4 && dimBrOpts[j] != cfgDimBright) j++;
            spr.printf("< %s >", dimBrLabels[j]);
        }

        y += rowH;
    }

    drawBtnBar("A: -", "B: naechste", "C: +");
}

void redraw() {
    spr.fillSprite(C_BG);
    switch (curScreen) {
        case 0: drawOverview(); break;
        case 1: drawCells();    break;
        case 2: drawDetails();  break;
        case 3: drawSettings(); break;
    }
    spr.pushSprite(0, 0);
    needRedraw=false; lastDraw=millis();
}

// ─── Setup / Loop ─────────────────────────────────────────────────────────────
void setup() {
    M5.begin(); M5.Power.begin();

    Serial.begin(115200);
    Serial.println("\n[BOOT] JK+JBD BMS Monitor v3.0");

    // Einstellungen laden
    loadPrefs();

    // SK6812 LEDs – Boot-Animation (blau, füllen von unten nach oben, dann leeren)
    strip.begin(); strip.clear(); strip.show();
    strip.setBrightness(120);
    for (int i = 0; i < 10; i++) {
        strip.setPixelColor(i, strip.Color(0, 30, 255));
        if (i > 0) strip.setPixelColor(i - 1, strip.Color(0, 10, 160));
        strip.show();
        delay(70);
    }
    delay(150);
    for (int i = 9; i >= 0; i--) {
        strip.setPixelColor(i, 0);
        strip.show();
        delay(50);
    }
    strip.setBrightness(cfgLedBright);

    // WiFi aus (spart Strom)
    WiFi.mode(WIFI_OFF);

    M5.Lcd.setBrightness(cfgBrightness);

    // Sprite im PSRAM erstellen
    spr.createSprite(LCD_W, LCD_H);
    spr.setTextFont(1);

    // Splash
    M5.Lcd.fillScreen(C_BG);
    M5.Lcd.setTextColor(C_TITLE, C_BG); M5.Lcd.setTextSize(2);
    M5.Lcd.setCursor(30, 85); M5.Lcd.print("BMS Monitor");
    M5.Lcd.setTextSize(1); M5.Lcd.setTextColor(C_GRAY, C_BG);
    M5.Lcd.setCursor(52, 118); M5.Lcd.print("JK BMS + JBD BMS");
    delay(800);

    BLEDevice::init("M5Stack-BMS");
}

void loop() {
    M5.update();

    // ── Auto-Dim ──────────────────────────────────────────────────────────────
    bool anyBtn = M5.BtnA.wasPressed() || M5.BtnB.wasPressed() || M5.BtnC.wasPressed();
    if (anyBtn) {
        if (isDimmed) {
            isDimmed = false;
            M5.Lcd.setBrightness(cfgBrightness);
            lastActivityMs = millis();
            return;  // Tastendruck nur zum Aufwecken, keine Aktion
        }
        lastActivityMs = millis();
    }
    if (!isDimmed && cfgDimTimeout > 0 &&
        millis() - lastActivityMs > (uint32_t)cfgDimTimeout * 1000UL) {
        isDimmed = true;
        M5.Lcd.setBrightness(cfgDimBright);
    }

    if (curScreen == 3) {
        // ── Einstellungsseite: A/C ändern Werte, B wechselt Zeile ──────────────
        static const uint16_t iOpts[] = {1000, 2000, 5000, 10000};
        static const uint8_t  sOpts[] = {8, 12, 20};
        static const uint8_t  lOpts[] = {0, 3, 40, 80, 110, 160};
        static const uint16_t dOpts[] = {0, 15, 30, 60, 120, 300};
        static const uint8_t  bOpts[] = {5, 10, 20, 40, 70};

        if (M5.BtnA.wasPressed()) {
            if      (settingsSel == 0) { cfgBrightness = max(50,  (int)cfgBrightness - 10); M5.Lcd.setBrightness(cfgBrightness); }
            else if (settingsSel == 1) { uint8_t i=0; while(i<3&&iOpts[i]!=cfgInterval)i++;   cfgInterval  =iOpts[(i+3)%4]; }
            else if (settingsSel == 2) { uint8_t i=0; while(i<2&&sOpts[i]!=cfgScanSec)i++;    cfgScanSec   =sOpts[(i+2)%3]; }
            else if (settingsSel == 3) { uint8_t i=0; while(i<5&&lOpts[i]!=cfgLedBright)i++;  cfgLedBright =lOpts[(i+5)%6]; if(!cfgLedBright){strip.clear();strip.show();} }
            else if (settingsSel == 4) { uint8_t i=0; while(i<5&&dOpts[i]!=cfgDimTimeout)i++; cfgDimTimeout=dOpts[(i+5)%6]; lastActivityMs=millis(); }
            else                       { uint8_t i=0; while(i<4&&bOpts[i]!=cfgDimBright)i++;  cfgDimBright =bOpts[(i+4)%5]; }
            savePrefs(); needRedraw = true;
        }
        if (M5.BtnC.wasPressed()) {
            if      (settingsSel == 0) { cfgBrightness = min(255, (int)cfgBrightness + 10); M5.Lcd.setBrightness(cfgBrightness); }
            else if (settingsSel == 1) { uint8_t i=0; while(i<3&&iOpts[i]!=cfgInterval)i++;   cfgInterval  =iOpts[(i+1)%4]; }
            else if (settingsSel == 2) { uint8_t i=0; while(i<2&&sOpts[i]!=cfgScanSec)i++;    cfgScanSec   =sOpts[(i+1)%3]; }
            else if (settingsSel == 3) { uint8_t i=0; while(i<5&&lOpts[i]!=cfgLedBright)i++;  cfgLedBright =lOpts[(i+1)%6]; if(!cfgLedBright){strip.clear();strip.show();} }
            else if (settingsSel == 4) { uint8_t i=0; while(i<5&&dOpts[i]!=cfgDimTimeout)i++; cfgDimTimeout=dOpts[(i+1)%6]; lastActivityMs=millis(); }
            else                       { uint8_t i=0; while(i<4&&bOpts[i]!=cfgDimBright)i++;  cfgDimBright =bOpts[(i+1)%5]; }
            savePrefs(); needRedraw = true;
        }
        if (M5.BtnB.wasPressed()) {
            settingsSel++;
            if (settingsSel >= 6) { settingsSel = 0; curScreen = 0; }
            needRedraw = true;
        }
    } else {
        // ── Normale Bildschirm-Navigation ───────────────────────────────────────
        if (M5.BtnA.wasPressed()) { curScreen = (curScreen + 3) % 4; needRedraw = true; }

        // Button B: kurz = Taschenlampe, lang = Scan/Connect
        if (M5.BtnB.wasPressed()) btnBLongFired = false;
        if (!btnBLongFired && M5.BtnB.pressedFor(1500)) {
            btnBLongFired = true;
            ledTorchMode = false;
            if (pClient && pClient->isConnected()) pClient->disconnect();
            connected=false; batt.valid=false; doScan=true; needRedraw=true;
        }
        if (M5.BtnB.wasReleased() && !btnBLongFired) {
            ledTorchMode = !ledTorchMode;
            needRedraw = true;
        }

        if (M5.BtnC.wasPressed()) { curScreen = (curScreen + 1) % 4; needRedraw = true; }
    }

    if (doScan)    startScan();
    if (doConnect) connectBLE();

    if (rxReady) {
        rxReady=false;
        uint16_t len=rxLen; rxLen=0;
        parseFrame(rxBuf, len);
    }

    if (connected && millis()-lastReq > cfgInterval) {
        sendRequest(); lastReq=millis();
    }

    updateLEDs();

    if (needRedraw || millis()-lastDraw>1000) redraw();
    delay(20);
}
