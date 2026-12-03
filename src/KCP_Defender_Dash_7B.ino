// KCP Defender 110 dash - Waveshare ESP32-S3-Touch-LCD-7B, 1024 x 600 RGB panel
// Same software as the round-display gear display (CAN 0x700 decoding, extra signals,
// NTP clock + phone-hotspot setup portal, OBD-II fault codes, brightness, swipe pages),
// ported to the 7B's built-in CAN (TWAI) and a new dashboard design.
//
// Files (keep all three in the sketch folder):
//   KCP_Defender_Dash_7B.ino   this file: hardware, CAN, touch, Wi-Fi, loop
//   dash_ui.h                  all drawing code + the live-value variables
//   defender_fonts.h           bitmap fonts (generated)
//
// Pages (swipe left/right):
//   1  Defender dashboard (tach, fuel, water/oil/oil pressure/ATF, pitch/roll/g/compass, lamps)
//   2  Data list (+ TX test button)
//   3  Clock (NTP over the phone hotspot). Hold WF for 1.5 s to open the Wi-Fi setup.
//   4  Engine fault codes (OBD-II mode 03). Tap SC = rescan, hold CL for 1.5 s = clear.
// Tap the top-left corner (the clock) on any page for the brightness slider.
//
// ARDUINO IDE SETTINGS
//   Board: ESP32S3 Dev Module (or Waveshare's board entry), arduino-esp32 core 3.0.x / 3.1.x
//   Flash 16MB, PSRAM: OPI PSRAM, Partition: 16M Flash, USB CDC On Boot: DISABLED
//   (GPIO19/20 are the CAN pins on this board, so native USB serial is not available:
//    use the USB-UART port for programming and the Serial monitor at 115200).
//   Library: GFX Library for Arduino (Arduino_GFX, moononournation). Nothing else needed.
//
// CAN WIRING: the 7B has its own CAN transceiver. Connect CAN_H / CAN_L on the board's
//   terminal to the bus. 120 ohm termination only at a bus end.
//
// CAN FRAMES (500 kbit/s)
//   0x700  MaxxECU display package (unchanged): gearbox mode, gear, drive mode, trans oil,
//          engine oil, speed
//   0x701  coolant C (byte0), oil pressure 0.1 bar (byte1), fuel pressure 0.1 bar (byte2)
//   NEW - proposed layouts, set the same in the ECU / your CAN gateway (or change here):
//   0x702  rpm (byte0-1, big-endian, 1 rpm) | LPG % (2) | petrol % (3) | battery 0.1 V (4) |
//          flags (5): 1 LPG on, 2 lock-up, 4 diff lock, 8 low range, 16 oil, 32 batt, 64 ABS
//   0x703  LPG litres (0) | petrol litres (1) | LPG L/100 x10 (2) | petrol L/100 x10 (3) |
//          LPG range km (4-5 BE) | petrol range km (6-7 BE)
//   0x704  pitch deg int8 (0) | roll deg int8 (1) | lateral g x100 int8 (2) |
//          longitudinal g x100 int8 (3) | heading deg (4-5 BE) | outside temp C int8 (6) |
//          altitude in 10 m steps (7)       (needs an IMU/GPS module on the bus)

#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <WiFi.h>
#include <time.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <esp_task_wdt.h>
#include <esp_heap_caps.h>

// --- OPTIONS ---------------------------------------------------------------------
// 1 = animate fake values (bench / design preview, no CAN needed). 0 = real CAN data.
#define DEMO_MODE 1
// 1 = print CAN / touch / network lines to Serial (bench). 0 = silent (in the car).
#define DEBUG_SERIAL 1

#if DEBUG_SERIAL
  #define DBG(...)   Serial.printf(__VA_ARGS__)
  #define DBGLN(s)   Serial.println(s)
#else
  #define DBG(...)   do {} while (0)
  #define DBGLN(s)   do {} while (0)
#endif

// --- BOARD PINS (Waveshare ESP32-S3-Touch-LCD-7B) --------------------------------
constexpr int8_t I2C_SDA = 8, I2C_SCL = 9, TP_INT = 4;
constexpr uint8_t EXIO_ADDR = 0x24;               // IO expander + backlight PWM chip
constexpr uint8_t EXIO_REG_MODE = 0x02, EXIO_REG_OUT = 0x03, EXIO_REG_PWM = 0x05;
constexpr uint8_t EXIO_TP_RST = 1, EXIO_BL_EN = 2, EXIO_LCD_RST = 3, EXIO_SD_CS = 4, EXIO_CAN_SEL = 5, EXIO_VDD_EN = 6;
constexpr uint8_t GT911_ADDR = 0x5D;
// GT911 sensitivity (registers 0x8053 / 0x8054). LOWER = MORE SENSITIVE.
// Typical factory values are 0x64 / 0x3C (some 1024x600 modules use 0x50 / 0x3C).
// 0x3C / 0x28 is a good starting point. Too low (below ~0x28) can give ghost touches.
// Set GT_TUNE to 0 to leave the chip untouched.
#define GT_TUNE 1
constexpr uint8_t GT_TOUCH_LEVEL = 0x3C;   // finger-down threshold
constexpr uint8_t GT_LEAVE_LEVEL = 0x28;   // finger-up threshold (keep below the touch level)
constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_20;
constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_19;

#define CAN_MODE TWAI_MODE_NORMAL
constexpr uint32_t CAN_ID_DISPLAY = 0x700;
constexpr uint32_t CAN_ID_EXTRA   = 0x701;
constexpr uint32_t CAN_ID_ENGINE  = 0x702;
constexpr uint32_t CAN_ID_FUEL    = 0x703;
constexpr uint32_t CAN_ID_MOTION  = 0x704;
// TEST ONLY - not a confirmed MaxxECU command.
constexpr uint32_t CAN_ID_SEND = 0x699;
constexpr uint8_t CAN_SEND_BYTES[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
constexpr unsigned long CAN_SEND_COOLDOWN = 300;

constexpr uint8_t IDX_GEARBOX_MODE = 0, IDX_VSS_GEAR = 1, IDX_DRIVE_MODE = 2,
                  IDX_TRANS_OIL = 3, IDX_ENGINE_OIL = 4, IDX_VSS_SPEED = 5;
constexpr uint8_t TEMP_WARN = 100;
constexpr unsigned long CAN_TIMEOUT = 1000;

// --- WI-FI / CLOCK -----------------------------------------------------------------
constexpr char SETUP_AP_NAME[] = "KCP-Setup";
constexpr unsigned long SETUP_HOLD_MS    = 1500;
constexpr unsigned long SETUP_TIMEOUT_MS = 300000;
constexpr unsigned long WIFI_RETRY_MS    = 10000;
// POSIX time zone: Netherlands / Central Europe (summer time automatic).
constexpr char TIME_ZONE[]   = "CET-1CEST,M3.5.0,M10.5.0/3";
constexpr char NTP_SERVER1[] = "pool.ntp.org";
constexpr char NTP_SERVER2[] = "time.google.com";

#include "dash_ui.h"

// Pixel clock. 30 MHz is the Waveshare default. If the picture flickers or shows shifted
// lines, try 21000000, then 16000000 (lower = less PSRAM traffic, but a slower refresh).
#define LCD_PCLK_HZ 21000000

// --- DISPLAY (RGB panel, double buffered through a canvas) -------------------------
Arduino_ESP32RGBPanel *rgbpanel = new Arduino_ESP32RGBPanel(
    5 /* DE */, 3 /* VSYNC */, 46 /* HSYNC */, 7 /* PCLK */,
    1, 2, 42, 41, 40,                 // R3..R7
    39, 0, 45, 48, 47, 21,            // G2..G7
    14, 38, 18, 17, 10,               // B3..B7
    0 /* hsync pol */, 48 /* hfp */, 162 /* hpw */, 152 /* hbp */,
    0 /* vsync pol */, 3 /* vfp */, 45 /* vpw */, 13 /* vbp */,
    1 /* pclk active neg */, LCD_PCLK_HZ, false /* big endian */,
    0 /* de idle high */, 0 /* pclk idle high */, LCD_W * 20 /* bounce buffer px */);
Arduino_RGB_Display *rgbDisplay = new Arduino_RGB_Display(LCD_W, LCD_H, rgbpanel, 0, true);
Arduino_Canvas *canvas = new Arduino_Canvas(LCD_W, LCD_H, rgbDisplay);
Arduino_GFX *gfx = canvas;

// --- IO EXPANDER / BACKLIGHT ------------------------------------------------------
uint8_t exioOut = 0xFF;
SemaphoreHandle_t i2cMtx = nullptr;   // Wire is shared by the touch task and the loop
void exioWrite(uint8_t reg, uint8_t val) {
  if (i2cMtx) xSemaphoreTake(i2cMtx, portMAX_DELAY);
  Wire.beginTransmission(EXIO_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
  if (i2cMtx) xSemaphoreGive(i2cMtx);
}
void exioSet(uint8_t io, bool high) {
  if (high) exioOut |= (1 << io); else exioOut &= ~(1 << io);
  exioWrite(EXIO_REG_OUT, exioOut);
}
// brightnessValue 1..255 -> 3..97 %
void applyBrightness() {
  uint8_t pct = (uint8_t)map(brightnessValue, 1, 255, 3, 97);
  exioWrite(EXIO_REG_PWM, (uint8_t)(pct * 255 / 100));
}

// --- TOUCH (GT911, read directly over I2C) ----------------------------------------
bool gtRead(uint16_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(GT911_ADDR);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((int)GT911_ADDR, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; ++i) buf[i] = Wire.read();
  return true;
}
void gtWrite(uint16_t reg, uint8_t v) {
  Wire.beginTransmission(GT911_ADDR);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF); Wire.write(v);
  Wire.endTransmission();
}
// Chunked block access (the I2C buffer is small)
bool gtReadBlock(uint16_t reg, uint8_t *buf, uint16_t len) {
  while (len) {
    const uint8_t n = len > 32 ? 32 : len;
    if (!gtRead(reg, buf, n)) return false;
    reg += n; buf += n; len -= n;
  }
  return true;
}
bool gtWriteBlock(uint16_t reg, const uint8_t *buf, uint16_t len) {
  while (len) {
    const uint8_t n = len > 28 ? 28 : len;
    Wire.beginTransmission(GT911_ADDR);
    Wire.write(reg >> 8); Wire.write(reg & 0xFF);
    Wire.write(buf, n);
    if (Wire.endTransmission() != 0) return false;
    reg += n; buf += n; len -= n;
  }
  return true;
}
// Lowers the touch thresholds. The config area (0x8047-0x80FE) is only accepted with a
// higher version number and a new checksum, then Config_Fresh (0x8100) is set to 1.
void gtTune() {
#if GT_TUNE
  uint8_t cfg[184];
  if (!gtReadBlock(0x8047, cfg, sizeof cfg)) { DBGLN("[GT911] config read failed"); return; }
  DBG("[GT911] version=0x%02X touchLevel=0x%02X leaveLevel=0x%02X refresh=0x%02X\n", cfg[0], cfg[12], cfg[13], cfg[15]);
  if (cfg[0] == 0 || cfg[0] == 0xFF) return;                      // unusual: leave it alone
  if (cfg[12] == GT_TOUCH_LEVEL && cfg[13] == GT_LEAVE_LEVEL) return;
  cfg[12] = GT_TOUCH_LEVEL;
  cfg[13] = GT_LEAVE_LEVEL;
  cfg[0] = cfg[0] + 1;                                            // new version = update accepted
  uint8_t sum = 0;
  for (uint16_t i = 0; i < sizeof cfg; ++i) sum += cfg[i];
  const uint8_t chk = (uint8_t)(~sum + 1);
  bool ok = gtWriteBlock(0x8047, cfg, sizeof cfg);
  uint8_t tail[2] = { chk, 1 };                                   // 0x80FF checksum, 0x8100 fresh flag
  ok = ok && gtWriteBlock(0x80FF, tail, 2);
  delay(100);
  uint8_t chk2[2] = { 0, 0 };
  gtReadBlock(0x8053, chk2, 2);
  DBG("[GT911] tune %s -> touchLevel=0x%02X leaveLevel=0x%02X\n", ok ? "written" : "FAILED", chk2[0], chk2[1]);
#endif
}

void touchBegin() {
  pinMode(TP_INT, OUTPUT);
  digitalWrite(TP_INT, LOW);
  exioSet(EXIO_TP_RST, false);
  delay(100);
  exioSet(EXIO_TP_RST, true);          // INT low during reset selects address 0x5D
  delay(200);
  pinMode(TP_INT, INPUT);
  delay(50);
  uint8_t id[4];
  touchOk = gtRead(0x8140, id, 4);
  if (touchOk) gtTune();
  DBG("Touch %s\n", touchOk ? "initialized" : "initialization failed!");
}

int16_t touchX = 0, touchY = 0;
bool touchDownNow = false;
bool readTouch() {                       // updates touchDownNow / touchX / touchY
  uint8_t st;
  if (!gtRead(0x814E, &st, 1)) return false;
  if (st & 0x80) {
    const uint8_t n = st & 0x0F;
    if (n > 0) {
      uint8_t d[8];
      if (gtRead(0x8150, d, 8)) {
        touchX = d[1] | (d[2] << 8);
        touchY = d[3] | (d[4] << 8);
        touchDownNow = true;
      }
    } else {
      touchDownNow = false;
    }
    gtWrite(0x814E, 0);
  }
  return true;
}

// Polls the touch chip every 8 ms on core 0 and latches new presses, so a short tap is
// never lost while the main loop is busy drawing.
volatile bool pressLatch = false;
volatile int16_t pressX = 0, pressY = 0;
void touchTask(void *) {
  bool prev = false;
  for (;;) {
    if (touchOk) {
      xSemaphoreTake(i2cMtx, portMAX_DELAY);
      readTouch();
      xSemaphoreGive(i2cMtx);
      const bool d = touchDownNow;
      if (d && !prev) { pressX = touchX; pressY = touchY; pressLatch = true; }
      prev = d;
    }
    vTaskDelay(pdMS_TO_TICKS(8));
  }
}

// --- SAVED SETTINGS / SETUP PORTAL ------------------------------------------------
String cfgSsid, cfgPass;
unsigned long setupStartMs = 0, restartAtMs = 0, setupHoldStart = 0;
bool pageDirty = true, brightnessUiDirty = true;
WebServer webServer(80);
DNSServer dnsServer;
Preferences prefs;

void loadConfig() {
  prefs.begin("kcp", false);
  cfgSsid = prefs.getString("ssid", "");
  cfgPass = prefs.getString("pass", "");
  prefs.end();
  cfgHasSsid = cfgSsid.length() > 0;
}
void saveConfig(const String &ssid, const String &pass) {
  prefs.begin("kcp", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}
String htmlEscape(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); ++i) {
    const char c = s[i];
    if (c == '&') o += "&amp;"; else if (c == '<') o += "&lt;"; else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;"; else o += c;
  }
  return o;
}
const char PAGE_HEAD[] =
  "<!doctype html><html><head><meta charset='utf-8'>"
  "<meta name='viewport' content='width=device-width,initial-scale=1'>"
  "<title>KCP Display</title><style>"
  "body{font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 16px}"
  "input{width:100%;padding:12px;margin:6px 0 16px;font-size:16px;box-sizing:border-box}"
  "button{width:100%;padding:14px;font-size:18px}"
  "</style></head><body>";

void handleRoot() {
  String p(PAGE_HEAD);
  p += "<h2>KCP Display setup</h2><form method='POST' action='/save'>";
  p += "<label>Phone hotspot name</label><input name='ssid' maxlength='32' autocapitalize='off' autocorrect='off' spellcheck='false' value='" + htmlEscape(cfgSsid) + "'>";
  p += "<label>Phone hotspot password</label><input name='pass' maxlength='63' autocapitalize='off' autocorrect='off' spellcheck='false' placeholder='" +
       String(cfgSsid.length() ? "leave empty to keep the saved password" : "") + "'>";
  p += "<button type='submit'>Save</button></form>";
  if (cfgSsid.length()) {
    p += "<form method='POST' action='/forget' style='margin-top:32px' "
         "onsubmit=\"return confirm('Remove the saved hotspot?')\">"
         "<button type='submit'>Forget saved hotspot</button></form>";
  }
  p += "</body></html>";
  webServer.send(200, "text/html", p);
}
void handleSave() {
  String ssid = webServer.arg("ssid");
  String pass = webServer.arg("pass");
  ssid.trim();
  if (ssid.length() == 0 || ssid.length() > 32 || pass.length() > 63) {
    webServer.send(400, "text/html", String(PAGE_HEAD) +
      "<h2>Check the name and password</h2><p>The hotspot name is required. "
      "The password can be at most 63 characters.</p><p><a href='/'>Back</a></p></body></html>");
    return;
  }
  if (pass.length() == 0 && ssid == cfgSsid) pass = cfgPass;
  saveConfig(ssid, pass);
  webServer.send(200, "text/html", String(PAGE_HEAD) +
    "<h2>Saved</h2><p>The display restarts now and connects to <b>" + htmlEscape(ssid) +
    "</b>. Turn on your hotspot, then you can close this page.</p></body></html>");
  restartAtMs = millis() + 1500;
}
void handleNotFound() {
  webServer.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
  webServer.send(302, "text/plain", "");
}
void handleForget() {
  prefs.begin("kcp", false);
  prefs.clear();
  prefs.end();
  webServer.send(200, "text/html", String(PAGE_HEAD) +
    "<h2>Removed</h2><p>The saved hotspot is erased. The display restarts now and shows "
    "the setup screen again.</p></body></html>");
  restartAtMs = millis() + 1500;
}
void setupRoutes() {
  webServer.on("/", HTTP_GET, handleRoot);
  webServer.on("/save", HTTP_POST, handleSave);
  webServer.on("/forget", HTTP_POST, handleForget);
  webServer.onNotFound(handleNotFound);
}
void startSetupMode() {
  if (setupMode) return;
  setupMode = true;
  setupStartMs = millis();
  delay(300);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(SETUP_AP_NAME);
  delay(100);
  dnsServer.start(53, "*", WiFi.softAPIP());
  webServer.begin();
  pageDirty = true;
  DBGLN("[SETUP] portal started");
}
void stopSetupMode() {
  if (!setupMode) return;
  dnsServer.stop();
  webServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  setupMode = false;
  pageDirty = true;
  DBGLN("[SETUP] portal stopped");
}
void setupService() {
  if (restartAtMs && millis() >= restartAtMs) ESP.restart();
  if (!setupMode) return;
  dnsServer.processNextRequest();
  webServer.handleClient();
  if (cfgSsid.length() && millis() - setupStartMs >= SETUP_TIMEOUT_MS) stopSetupMode();
}

// --- NETWORK TASK (core 0): Wi-Fi + NTP -------------------------------------------
void netTask(void *) {
  bool wifiStarted = false, ntpStarted = false;
  unsigned long lastWifiTry = 0;
  for (;;) {
    unsigned long now = millis();
    if (setupMode || cfgSsid.length() == 0) {
      wifiUp = false; wifiStarted = false;
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (WiFi.status() != WL_CONNECTED) {
      wifiUp = false;
      if (!wifiStarted || now - lastWifiTry > WIFI_RETRY_MS) {
        wifiStarted = true;
        lastWifiTry = now;
        WiFi.disconnect();
        WiFi.begin(cfgSsid.c_str(), cfgPass.length() ? cfgPass.c_str() : nullptr);
        DBG("[WIFI] trying '%s'\n", cfgSsid.c_str());
      }
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }
    wifiUp = true;
    if (!ntpStarted) {
      configTzTime(TIME_ZONE, NTP_SERVER1, NTP_SERVER2);
      ntpStarted = true;
      DBGLN("[TIME] NTP started");
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// --- OBD-II FAULT CODES -----------------------------------------------------------
constexpr uint32_t CAN_ID_OBD_REQ = 0x7DF;
constexpr unsigned long OBD_TIMEOUT_MS = 2000, CLEAR_HOLD_MS = 1500;
unsigned long obdReqMs = 0, clearHoldStart = 0;
bool clearLatched = false;
uint8_t  obdBuf[128];
uint16_t obdExpect = 0, obdPos = 0;
uint8_t  obdSn = 0;
uint32_t obdRespId = 0;
bool     obdMulti = false;

bool inCircle(int16_t x, int16_t y, int16_t cx, int16_t cy, int16_t r) {
  const int32_t dx = x - cx, dy = y - cy;
  return (dx * dx + dy * dy) <= (int32_t)r * r;
}
bool obdSend(uint32_t id, const uint8_t *d, uint8_t len) {
  twai_message_t m = {};
  m.identifier = id; m.extd = 0; m.rtr = 0; m.data_length_code = 8;
  memset(m.data, 0xAA, 8);
  memcpy(m.data, d, len);
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}
void obdStartScan() {
  dtcCount = 0; obdMulti = false;
  const uint8_t req[] = { 0x01, 0x03 };
  obdSend(CAN_ID_OBD_REQ, req, 2);
  obdState = OBD_WAIT; obdReqMs = millis();
  DBGLN("[OBD] scan sent");
}
void obdStartClear() {
  dtcCount = 0; obdMulti = false;
  const uint8_t req[] = { 0x01, 0x04 };
  obdSend(CAN_ID_OBD_REQ, req, 2);
  obdState = OBD_WAIT; obdReqMs = millis();
  DBGLN("[OBD] clear sent");
}
void addDtc(uint8_t a, uint8_t b) {
  if ((a == 0 && b == 0) || dtcCount >= DTC_MAX) return;
  static const char L[4] = { 'P', 'C', 'B', 'U' };
  snprintf(dtcList[dtcCount++], 6, "%c%u%X%X%X", L[a >> 6], (a >> 4) & 3, a & 0xF, b >> 4, b & 0xF);
}
void obdParsePayload(const uint8_t *p, uint16_t n) {
  if (n < 1) return;
  if (p[0] == 0x7F) {
    obdState = OBD_REFUSED;
  } else if (p[0] == 0x43) {
    uint16_t i = 1;
    if (((n - 1) & 1) == 1) i = 2;
    for (; i + 1 < n; i += 2) addDtc(p[i], p[i + 1]);
    obdState = OBD_DONE;
  } else if (p[0] == 0x44) {
    dtcCount = 0; obdState = OBD_CLEARED;
  }
}
void obdHandleFrame(const twai_message_t &m) {
  if (obdState == OBD_IDLE || m.data_length_code < 2) return;
  const uint8_t *d = m.data;
  const uint8_t type = d[0] >> 4;
  if (type == 0) {
    const uint8_t len = d[0] & 0x0F;
    if (len >= 1 && len <= 7) obdParsePayload(d + 1, len);
  } else if (type == 1 && !obdMulti) {
    obdExpect = ((d[0] & 0x0F) << 8) | d[1];
    if (obdExpect > sizeof obdBuf) return;
    memcpy(obdBuf, d + 2, 6);
    obdPos = 6; obdSn = 1; obdMulti = true;
    obdRespId = m.identifier;
    const uint8_t fc[] = { 0x30, 0x00, 0x00 };
    obdSend(obdRespId - 8, fc, 3);
  } else if (type == 2 && obdMulti && m.identifier == obdRespId) {
    if ((d[0] & 0x0F) != (obdSn & 0x0F)) { obdMulti = false; return; }
    obdSn++;
    uint16_t n = obdExpect - obdPos;
    if (n > 7) n = 7;
    memcpy(obdBuf + obdPos, d + 1, n);
    obdPos += n;
    if (obdPos >= obdExpect) { obdMulti = false; obdParsePayload(obdBuf, obdExpect); }
  }
}
void obdService() {
  if (obdState == OBD_WAIT && millis() - obdReqMs > OBD_TIMEOUT_MS) { obdMulti = false; obdState = OBD_NOREPLY; }
}

// --- CAN DECODING -----------------------------------------------------------------
char decodeGear(int8_t vssGear, int8_t gearboxMode) {
  switch (gearboxMode) {
    case MODE_PARK: return 'P';
    case MODE_REVERSE: return 'R';
    case MODE_NEUTRAL: return 'N';
    default: break;
  }
  if (vssGear >= 1 && vssGear <= 8) return '0' + vssGear;
  if (vssGear == -1) return 'R';
  if (gearboxMode == MODE_DRIVE || gearboxMode == MODE_MANUAL) return '1';
  return '-';
}
char decodeSelector(int8_t gearboxMode) {
  if (gearboxMode == MODE_DRIVE)  return 'D';
  if (gearboxMode == MODE_MANUAL) return 'M';
  return 0;
}
char decodeDriveMode(int8_t driveMode) {
  switch (driveMode) { case 1: return 'E'; case 3: return 'C'; case 5: return 'S'; case 10: return 'R'; default: return '-'; }
}

struct Sig { uint8_t byte; uint8_t len; float scale; float offset; };
constexpr Sig SIG_COOLANT = { 0, 1, 1.0f, 0.0f };
constexpr Sig SIG_OILP    = { 1, 1, 0.1f, 0.0f };
constexpr Sig SIG_FUELP   = { 2, 1, 0.1f, 0.0f };

unsigned long lastFrame = 0, lastExtra = 0, lastEng = 0, lastFuel = 0, lastMotion = 0;
bool haveFrame = false, haveExtra = false, haveEng = false, haveFuel = false, haveMotion = false;

void handleCanFrame(const twai_message_t &m) {
  if (m.extd || m.rtr) return;
#if DEBUG_SERIAL
  Serial.printf("[CAN RX] ID=0x%03lX DLC=%u DATA=", (unsigned long)m.identifier, m.data_length_code);
  for (uint8_t i = 0; i < m.data_length_code; ++i) Serial.printf("%02X%s", m.data[i], i == m.data_length_code - 1 ? "" : " ");
  Serial.println();
#endif
  const uint8_t *d = m.data;
  const uint8_t n = m.data_length_code;

  if (m.identifier >= 0x7E8 && m.identifier <= 0x7EF) { obdHandleFrame(m); return; }

  if (m.identifier == CAN_ID_EXTRA) {
    auto val = [&](const Sig &g, float &out) {
      if (g.byte + g.len > n) return;
      uint32_t raw = d[g.byte];
      if (g.len == 2) raw = (raw << 8) | d[g.byte + 1];
      out = raw * g.scale + g.offset;
    };
    val(SIG_COOLANT, coolantC); val(SIG_OILP, oilBar); val(SIG_FUELP, fuelBar);
    lastExtra = millis(); haveExtra = true;
    return;
  }
  if (m.identifier == CAN_ID_ENGINE && n >= 6) {
    rpmValue = (d[0] << 8) | d[1];
    lpgPct = d[2]; petPct = d[3];
    battV = d[4] * 0.1f;
    statusFlags = d[5];
    lastEng = millis(); haveEng = true;
    return;
  }
  if (m.identifier == CAN_ID_FUEL && n >= 8) {
    lpgL = d[0]; petL = d[1];
    lpgL100 = d[2] * 0.1f; petL100 = d[3] * 0.1f;
    lpgRange = (d[4] << 8) | d[5]; petRange = (d[6] << 8) | d[7];
    lastFuel = millis(); haveFuel = true;
    return;
  }
  if (m.identifier == CAN_ID_MOTION && n >= 8) {
    pitchDeg = (int8_t)d[0]; rollDeg = (int8_t)d[1];
    gLat = (int8_t)d[2] * 0.01f; gLong = (int8_t)d[3] * 0.01f;
    headingDeg = ((d[4] << 8) | d[5]) % 360;
    ambientC = (int8_t)d[6];
    altitudeM = d[7] * 10;
    lastMotion = millis(); haveMotion = true;
    return;
  }
  if (m.identifier != CAN_ID_DISPLAY || n < 6) return;

  const int8_t gearboxMode = (int8_t)d[IDX_GEARBOX_MODE];
  const int8_t vssGear = (int8_t)d[IDX_VSS_GEAR];
  const int8_t driveMode = (int8_t)d[IDX_DRIVE_MODE];
  gear = decodeGear(vssGear, gearboxMode);
  gsel = decodeSelector(gearboxMode);
  gmode = decodeDriveMode(driveMode);
  gboxMode = gearboxMode;
  driveModeRaw = driveMode;
  toil = d[IDX_TRANS_OIL];
  eoil = d[IDX_ENGINE_OIL];
  vss = d[IDX_VSS_SPEED];
  lastFrame = millis(); haveFrame = true;
}

// Receives CAN frames on core 0 so no frame is lost while the display is being drawn.
void canTask(void *) {
  twai_message_t m;
  for (;;) {
    if (twai_receive(&m, pdMS_TO_TICKS(20)) == ESP_OK) handleCanFrame(m);
  }
}

void canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, CAN_MODE);
  g.rx_queue_len = 64;
  const twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) DBGLN("TWAI install failed");
  else if (twai_start() != ESP_OK) DBGLN("TWAI start failed");
  else DBGLN("TWAI CAN started, 500 kbit/s");
}
void canService() {
  static unsigned long last = 0;
  if (millis() - last < 500) return;
  last = millis();
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  canRxErr = st.rx_error_counter;
  if (st.state == TWAI_STATE_BUS_OFF) { DBGLN("[CAN] BUS OFF - recovery"); twai_initiate_recovery(); }
  else if (st.state == TWAI_STATE_STOPPED) { DBGLN("[CAN] STOPPED - starting"); twai_start(); }
}
unsigned long lastCanSend = 0;
void sendCanTestFrame() {
  const unsigned long now = millis();
  if (now - lastCanSend < CAN_SEND_COOLDOWN) return;
  twai_message_t msg = {};
  msg.identifier = CAN_ID_SEND; msg.extd = 0; msg.rtr = 0; msg.data_length_code = 8;
  for (uint8_t i = 0; i < 8; ++i) msg.data[i] = CAN_SEND_BYTES[i];
  const esp_err_t r = twai_transmit(&msg, pdMS_TO_TICKS(100));
  lastCanSend = now;
  DBG("[CAN TX] 0x%03lX %s\n", (unsigned long)CAN_ID_SEND, r == ESP_OK ? "ok" : "FAILED");
}

// --- DEMO MODE ----------------------------------------------------------------------
#if DEMO_MODE
void demoTick(unsigned long now) {
  const float t = now / 1000.0f;
  rpmValue = (uint16_t)(3300 + 900 * sinf(t * 0.7f));
  vss = (uint8_t)(64 + 10 * sinf(t * 0.35f));
  gear = '4'; gsel = 'D'; gmode = 'C'; gboxMode = MODE_DRIVE; driveModeRaw = 3;
  toil = 82; eoil = 96 + (uint8_t)(6 * (0.5f + 0.5f * sinf(t * 0.1f)));
  coolantC = 92 + 3 * sinf(t * 0.2f); oilBar = 3.8f; fuelBar = 4.2f;
  lpgPct = 62; petPct = 35; battV = 14.2f;
  statusFlags = FLAG_LPG_ON | FLAG_LOCKUP | FLAG_DIFF | FLAG_LOW;
  lpgL = 56; petL = 27; lpgL100 = 19.8f; petL100 = 16.4f; lpgRange = 312; petRange = 164;
  pitchDeg = (int8_t)(14 * sinf(t * 0.4f)); rollDeg = (int8_t)(-8 * sinf(t * 0.3f));
  gLat = 0.26f * sinf(t * 0.5f); gLong = 0.28f * cosf(t * 0.45f);
  headingDeg = (uint16_t)(42 + 30 * sinf(t * 0.1f));
  ambientC = 12; altitudeM = 412;
  lastFrame = lastExtra = lastEng = lastFuel = lastMotion = now;
  haveFrame = haveExtra = haveEng = haveFuel = haveMotion = true;
}
#endif

// --- TOUCH SERVICE ----------------------------------------------------------------
bool touchWasDown = false, swipeActive = false;
int16_t swipeStartX = 0, swipeEndX = 0;
unsigned long lastTouchMs = 0, brightnessLastTouch = 0;
constexpr int16_t SWIPE_MIN = 80;
constexpr unsigned long SWIPE_RELEASE_MS = 120;

void setBrightnessFromTouch(int16_t x) {
  x = constrain(x, SLIDER_X1, SLIDER_X2);
  brightnessValue = (uint8_t)map(x, SLIDER_X1, SLIDER_X2, 1, 255);
  applyBrightness();
  brightnessLastTouch = millis();
  brightnessUiDirty = true;
}

void touchService() {
  if (!touchOk) return;
  const bool down = touchDownNow;
  const unsigned long now = millis();
  bool newPress = false;
  int16_t nx = 0, ny = 0;
  if (pressLatch) { pressLatch = false; newPress = true; nx = pressX; ny = pressY; }
  if (newPress) { lastTouchMs = now; brightnessLastTouch = now; }
  if (!down && now - lastTouchMs > 250) { setupHoldStart = 0; clearHoldStart = 0; clearLatched = false; }

  // taps (act once per press, even if the finger is already gone)
  if (newPress && !setupMode) {
    const bool inBrightZone = nx < BRIGHT_ZONE_W && ny < BRIGHT_ZONE_H;
    if (brightnessMenu) {
      if (inBrightZone) { brightnessMenu = false; brightnessUiDirty = true; }
    } else {
      if (inBrightZone) { brightnessMenu = true; brightnessUiDirty = true; }
      else if (currentPage == 1 && inCircle(nx, ny, TX_BTN_X, TX_BTN_Y, TX_BTN_R + 20)) sendCanTestFrame();
      else if (currentPage == 3 && inCircle(nx, ny, LEFT_BTN_X, LEFT_BTN_Y, BTN_R + 20)) obdStartScan();
    }
  }

  if (newPress && !swipeActive) { swipeActive = true; swipeStartX = nx; swipeEndX = nx; }

  if (down) {
    const int16_t x = touchX, y = touchY;
    brightnessLastTouch = now;
    lastTouchMs = now;
    if (!swipeActive) { swipeActive = true; swipeStartX = x; }
    swipeEndX = x;

    if (setupMode) {
      // setup screen: swipes only
    } else if (!brightnessMenu) {
      // hold buttons
      if (currentPage == 2 && inCircle(x, y, LEFT_BTN_X, LEFT_BTN_Y, BTN_R + 20)) {
        if (setupHoldStart == 0) setupHoldStart = now;
        else if (now - setupHoldStart >= SETUP_HOLD_MS) { setupHoldStart = 0; startSetupMode(); }
      } else {
        setupHoldStart = 0;
      }
      if (currentPage == 3) {
        if (inCircle(x, y, RIGHT_BTN_X, RIGHT_BTN_Y, BTN_R + 20)) {
          if (!clearLatched) {
            if (clearHoldStart == 0) clearHoldStart = now;
            else if (now - clearHoldStart >= CLEAR_HOLD_MS) { clearHoldStart = 0; clearLatched = true; obdStartClear(); }
          }
        } else {
          clearHoldStart = 0;
        }
      }
    } else if (x >= SLIDER_X1 - 30 && x <= SLIDER_X2 + 30 && abs(y - SLIDER_Y) <= SLIDER_HIT) {
      setBrightnessFromTouch(x);
    }
  }

  if (swipeActive && !down && now - lastTouchMs >= SWIPE_RELEASE_MS) {
    const int16_t dx = swipeEndX - swipeStartX;
    if (setupMode) {
      if (abs(dx) >= SWIPE_MIN && cfgSsid.length()) stopSetupMode();
    } else if (!brightnessMenu && abs(dx) >= SWIPE_MIN) {
      if (dx < 0) currentPage = (currentPage + 1) % PAGE_COUNT;
      else        currentPage = (currentPage + PAGE_COUNT - 1) % PAGE_COUNT;
      pageDirty = true;
      if (currentPage == 3) obdStartScan();
    }
    swipeActive = false;
  }
  touchWasDown = down;

  if (brightnessMenu && now - brightnessLastTouch >= 3000) { brightnessMenu = false; brightnessUiDirty = true; }
}

// --- DISPLAY PUSH -----------------------------------------------------------------
// Copies one rectangle of the canvas to the panel (rows are not contiguous).
void pushRect(int16_t x, int16_t y, int16_t w, int16_t h) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;
  for (int16_t r = 0; r < h; ++r)
    rgbDisplay->draw16bitRGBBitmap(x, y + r, uiFb + (size_t)(y + r) * LCD_W + x, w, 1);
}

// --- SETUP / LOOP -----------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  DBGLN("");
  DBGLN("KCP Defender dash - ESP32-S3-Touch-LCD-7B");

  i2cMtx = xSemaphoreCreateMutex();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  exioWrite(EXIO_REG_MODE, 0xFF);             // all expander pins are outputs
  exioOut = 0xFF;                             // CAN select, VDD enable, SD CS, ... high
  exioWrite(EXIO_REG_OUT, exioOut);
  exioWrite(EXIO_REG_PWM, 0);                 // backlight off until the first frame is ready
  exioSet(EXIO_LCD_RST, false); delay(20); exioSet(EXIO_LCD_RST, true); delay(50);
  exioSet(EXIO_BL_EN, true);
  exioSet(EXIO_CAN_SEL, true);                // routes GPIO19/20 to the CAN transceiver

  touchBegin();

  if (!canvas->begin()) DBGLN("Display init failed - is OPI PSRAM enabled?");
  uiFb = canvas->getFramebuffer();
  uiBg = (uint16_t *)heap_caps_malloc((size_t)LCD_W * LCD_H * 2, MALLOC_CAP_SPIRAM);
  if (!uiBg) DBGLN("No PSRAM for the background cache");
  uiPushRectFn = pushRect;

  gfx->fillScreen(C_BG);
  txtC(&F_NUM_L, DASH_TITLE, LCD_W / 2, LCD_H / 2, C_CREAM);
  canvas->flush();
  applyBrightness();

  xTaskCreatePinnedToCore(touchTask, "touch", 4096, nullptr, 2, nullptr, 0);
  canBegin();
  xTaskCreatePinnedToCore(canTask, "can", 6144, nullptr, 3, nullptr, 0);

  loadConfig();
  setupRoutes();
  WiFi.mode(WIFI_STA);
  xTaskCreatePinnedToCore(netTask, "net", 16384, nullptr, 1, nullptr, 0);

  delay(1200);
  if (cfgSsid.length() == 0) startSetupMode();
  esp_task_wdt_add(NULL);
}

void loop() {
  esp_task_wdt_reset();
  const unsigned long now = millis();

#if DEBUG_SERIAL
  static unsigned long lastHeartbeat = 0;
  if (now - lastHeartbeat >= 2000) {
    lastHeartbeat = now;
    Serial.printf("[status] touch=%s canRxErr=%u haveFrame=%s wifi=%d heap=%u\n", touchOk ? "ok" : "FAILED",
                  (unsigned)canRxErr, haveFrame ? "yes" : "no", (int)wifiUp, (unsigned)ESP.getFreeHeap());
  }
#endif

  static unsigned long lastTouchTry = 0;
  if (!touchOk && now - lastTouchTry > 2000) { lastTouchTry = now; touchBegin(); }

#if DEMO_MODE
  demoTick(now);
#else
  canService();
#endif
  obdService();
  touchService();
  setupService();

  uiLive.main   = haveFrame  && (now - lastFrame  < CAN_TIMEOUT);
  uiLive.extra  = haveExtra  && (now - lastExtra  < CAN_TIMEOUT);
  uiLive.eng    = haveEng    && (now - lastEng    < CAN_TIMEOUT);
  uiLive.fuel   = haveFuel   && (now - lastFuel   < CAN_TIMEOUT * 3);
  uiLive.motion = haveMotion && (now - lastMotion < CAN_TIMEOUT);

  struct tm t = {};
  if (getLocalTime(&t, 0)) {
    uiTime = { true, (uint8_t)t.tm_hour, (uint8_t)t.tm_min, (uint8_t)t.tm_sec, (uint8_t)t.tm_wday, (uint8_t)t.tm_mday, (uint8_t)(t.tm_mon + 1) };
  } else {
    uiTime.ok = false;
  }
  wfHold = setupHoldStart ? clampf((float)(now - setupHoldStart) / SETUP_HOLD_MS, 0, 1) : 0;
  clHold = clearHoldStart ? clampf((float)(now - clearHoldStart) / CLEAR_HOLD_MS, 0, 1) : 0;

#if DEMO_MODE
  const bool alarm = false;
#else
  const bool alarm = uiLive.main && (toil > TEMP_WARN || eoil > TEMP_WARN);
#endif

  static unsigned long lastDraw = 0, lastSecond = 0;
  static bool lastAlarm = false;
  static uint8_t lastTick = 255;

  if (alarm) {
    // temperature warning: a calm, breathing screen instead of a full-screen red flash
    if (now - lastDraw >= 110) {
      warnPulse = (uint8_t)(150 + 105 * sinf(now / 260.0f));
      drawWarningScreen();
      canvas->flush();
      lastDraw = now;
    }
  } else {
    // page 1 checks for changes every frame (cheap); other pages refresh ~4x per second
    const bool busyButton = setupHoldStart || clearHoldStart;
    const unsigned long pageInterval = busyButton ? 60 : 250;
    bool due;
    if (setupMode) due = pageDirty || lastAlarm;
    else if (currentPage == 0) due = (now - lastDraw >= 25);
    else due = pageDirty || brightnessUiDirty || lastAlarm || (now - lastDraw >= pageInterval);
    if (pageDirty || brightnessUiDirty || lastAlarm) due = true;
    if (due) {
      if (lastAlarm) uiInvalidate();
      const bool pageChanged = pageDirty;
      const int r = drawScreen(pageChanged, SETUP_AP_NAME);
      if (r == 1) canvas->flush();
      pageDirty = false;
      brightnessUiDirty = false;
      lastDraw = now;
    }
  }
  lastAlarm = alarm;
  (void)lastSecond; (void)lastTick;
}
