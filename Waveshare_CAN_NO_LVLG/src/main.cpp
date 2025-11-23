#include <Arduino.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>
#include "waveshare_twai_port.h"
#include <bb_captouch.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
// =====================================================
// BASIC COLOR CONSTANTS (RGB565)
// =====================================================
#define BLACK   0x0000
#define WHITE   0xFFFF
#define RED     0xF800
#define GREEN   0x07E0
#define BLUE    0x001F
#define ORANGE  0xFD20
// =====================================================
// DISPLAY
// =====================================================
Arduino_ESP32RGBPanel *rgbpanel = new Arduino_ESP32RGBPanel(
  5, 3, 46, 7, 1, 2, 42, 41, 40, 39, 0, 45, 48, 47, 21,
  14, 38, 18, 17, 10, 0, 40, 48, 88, 0, 13, 3, 32, 1, 16000000);

Arduino_RGB_Display *gfx = new Arduino_RGB_Display(800, 480, rgbpanel, 0, true);

// =====================================================
// TOUCH
// =====================================================
#define TP_SDA_PIN 8
#define TP_SCL_PIN 9

BBCapTouch touch;
TOUCHINFO touchInfo;

// =====================================================
// TEST MODE FLAG
// =====================================================
bool testMode = false;

// =====================================================
// SCREEN CONSTS
// =====================================================
const int SCREEN_W = 800;
const int SCREEN_H = 480;

// =====================================================
// UI LAYOUT CONFIG (EDIT THESE TO MOVE / RESIZE UI)
// =====================================================

// General margins
int UI_MARGIN_X       = -60;
int UI_MARGIN_Y       = 20;

// Title
int UI_TITLE_Y        = 25;      // Y position of title text
uint8_t UI_TITLE_SIZE = 3;       // Title text size

// Max RPM label + value
int UI_MAXRPM_LABEL_X = SCREEN_W - 220;
int UI_MAXRPM_LABEL_Y = 30;
int UI_MAXRPM_VAL_X   = SCREEN_W - 110;
int UI_MAXRPM_VAL_Y   = 30;
uint8_t UI_MAXRPM_LABEL_SIZE = 2;
uint8_t UI_MAXRPM_VAL_SIZE   = 3;

// RPM bar
int UI_RPMBAR_X       = 60;
int UI_RPMBAR_Y       = 90;
int UI_RPMBAR_W       = SCREEN_W - 120;
int UI_RPMBAR_H       = 50;
bool UI_RPMBAR_CENTER = true;    // not used yet, but handy later

// Big RPM number
int UI_RPMVAL_Y       = UI_RPMBAR_Y + UI_RPMBAR_H + 15;
uint8_t UI_RPMVAL_SIZE = 5;

// Data cards (Battery / Motor / Lambda)
int UI_CARD_TOP       = 230;
int UI_CARD_H         = 80;
int UI_CARD_MARGIN    = 20;
uint8_t UI_CARD_TITLE_SIZE = 2;
uint8_t UI_CARD_VALUE_SIZE = 3;

// Buttons
int BTN_THEME_W = 180;
int BTN_THEME_H = 50;
int BTN_SPACE   = 40;
int BTN_THEME_X = SCREEN_W - (2 * BTN_THEME_W + BTN_SPACE) - 20;
int BTN_THEME_Y = SCREEN_H - 60;
int BTN_RESET_X = BTN_THEME_X + BTN_THEME_W + BTN_SPACE;
int BTN_RESET_Y = BTN_THEME_Y;

// Funk button
int UI_FUNK_R       = 20;
int UI_FUNK_CX      = UI_MARGIN_X + 60;
int UI_FUNK_CY      = SCREEN_H - 60;
uint8_t UI_FUNK_TEXT_SIZE = 2;

// =====================================================
// CAN — Base IDs
// =====================================================
bool can_ok = false;

const uint32_t ID_A     = 0x770;   // AIM stream ID

// Scaling
const float RPM_FACTOR      = 0.9f;
const float MOTOR_FACTOR    = 0.1f;
const float BATT_FACTOR     = 0.001f;
const float THROTTLE_FACTOR = 0.1f;

// Filters
uint16_t rpm_filtered = 0;
float batt_filtered = 0.0f;
float motor_filtered = 0.0f;
float throttle_dk_filtered = 0.0f;
float throttle_pedal_filtered = 0.0f;
float lambda_filtered = 0.0f;

const uint16_t MAX_RPM = 8000;
uint16_t rpm_max = 0;
bool rpmFrameDirty = true;

// RPM timeout
const uint32_t RPM_TIMEOUT_MS = 500;
uint32_t lastRpmUpdateMs = 0;

// Funktionseingang (PIN 38)
bool funk_active = false;

// =====================================================
// THEME
// =====================================================
uint16_t bgColor = BLACK;
uint16_t fgColor = WHITE;

// =====================================================
// ESP-NOW PACKET
// =====================================================
typedef struct {
  uint16_t rpm;
  float batt;
  float motor;
  float dk;
  float gp;
  uint8_t funk;
} DashPacket;

uint8_t broadcastAddr[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

// =====================================================
// ECU DATA STRUCT (UPDATED)
// =====================================================
struct ECUData {
  uint16_t rpm = 0;
  float batt = 12.4;
  float motor = 20.0;
  float throttle_dk = 0;
  float throttle_pedal = 0;
  float lambda = 1.0;
  bool lambda_valid = false;
  uint16_t errors = 0;
  bool data_valid = false;
  uint32_t last_update = 0;
} ecu;

// =====================================================
// HELPERS
// =====================================================
uint16_t U16BE(const twai_message_t &m, int o) {
  return (uint16_t(m.data[o]) << 8) | m.data[o + 1];
}

static inline int16_t S16BE_bytes(const uint8_t *p) {
  return (int16_t)((uint16_t(p[0]) << 8) | uint16_t(p[1]));
}
static inline uint16_t U16BE_bytes(const uint8_t *p) {
  return (uint16_t(p[0]) << 8) | uint16_t(p[1]);
}

bool pointInRect(int16_t x, int16_t y, int16_t rx, int16_t ry, int16_t rw, int16_t rh) {
  return (x >= rx && x < rx + rw && y >= ry && y < ry + rh);
}

// =====================================================
// EXTRACTED CAN DECODER FROM M5 CODE
// =====================================================

// Smoothing factors
#define RPM_SMOOTHING      1.0f
#define TEMP_SMOOTHING     0.1f
#define VOLTAGE_SMOOTHING  0.7f
#define LAMBDA_SMOOTHING   0.2f

// Validation functions
bool isValidRPM(uint16_t rpm)      { return (rpm <= MAX_RPM); }
bool isValidTemp(float t)          { return (t > -20 && t < 200); }
bool isValidBatt(float v)          { return (v > 8.0f && v < 16.5f); }
bool isValidLambda(float l)        { return (l >= 0.5f && l <= 2.0f); }

// Helper functions
static inline uint16_t U16BE(const uint8_t *p) {
  return (uint16_t(p[0]) << 8) | uint16_t(p[1]);
}

static inline int16_t S16BE(const uint8_t *p) {
  return (int16_t)((uint16_t(p[0]) << 8) | uint16_t(p[1]));
}

// Frame-based CAN decoder (from your M5 code)
void processECUData_770(const twai_message_t &msg) {
  uint32_t now = millis();
  const uint8_t *d = msg.data;

  // -------- 1) BATTERY FRAMES --------
  if (d[0] == 0x00 &&
      d[2] == 0x00 && d[3] == 0x00 &&
      d[6] == 0x00 && d[7] == 0x00 &&
      (d[4] != 0x00 || d[5] != 0x00)) {

    int16_t batt_raw = S16BE(&d[4]);
    float newBat = batt_raw * 0.005f;

    if (isValidBatt(newBat)) {
      if (ecu.batt == 0.0f)
        ecu.batt = newBat;
      else
        ecu.batt += VOLTAGE_SMOOTHING * (newBat - ecu.batt);

      ecu.data_valid = true;
      ecu.last_update = now;
    }
    return;
  }

  // -------- 2) ERROR FRAMES --------
  if (d[0] == 0x00 && d[1] == 0x00 &&
      d[5] == 0x41 && d[6] == 0x1E && d[7] == 0xFC) {

    ecu.errors = d[4];
    ecu.data_valid = true;
    ecu.last_update = now;
    return;
  }

  // -------- 3) LAMBDA FRAMES --------
  if (d[0] == 0xFB && d[1] == 0xFA) {
    uint8_t raw = d[2];
    float new_lambda = raw / 100.0f;

    if (isValidLambda(new_lambda)) {
      if (ecu.lambda == 0.0f)
        ecu.lambda = new_lambda;
      else
        ecu.lambda += LAMBDA_SMOOTHING * (new_lambda - ecu.lambda);

      ecu.lambda_valid = true;
      ecu.data_valid = true;
      ecu.last_update = now;
    }
    return;
  }

  // -------- 4) RPM + TEMP FRAMES --------
  if (d[4] == 0x00 && d[5] == 0x00 &&
      d[6] == 0x00 && d[7] == 0x00 &&
      (d[2] != 0x00 || d[3] != 0x00)) {

    uint16_t new_rpm  = U16BE(&d[0]);
    int16_t  temp_raw = S16BE(&d[2]);
    float    new_temp = temp_raw * 0.1f;

    if (isValidRPM(new_rpm)) {
      if (ecu.rpm == 0)
        ecu.rpm = new_rpm;
      else
        ecu.rpm += RPM_SMOOTHING * (new_rpm - ecu.rpm);

      lastRpmUpdateMs = now;
    }

    if (isValidTemp(new_temp)) {
      if (ecu.motor == 0.0f)
        ecu.motor = new_temp;
      else
        ecu.motor += TEMP_SMOOTHING * (new_temp - ecu.motor);
    }

    ecu.data_valid = true;
    ecu.last_update = now;
    return;
  }

  // -------- 5) RPM-ONLY FRAMES --------
  if (d[2] == 0x00 && d[3] == 0x00 &&
      d[4] == 0x00 && d[5] == 0x00 &&
      d[6] == 0x00 && d[7] == 0x00) {

    uint16_t new_rpm = U16BE(&d[0]);
    if (isValidRPM(new_rpm)) {
      if (ecu.rpm == 0)
        ecu.rpm = new_rpm;
      else
        ecu.rpm += RPM_SMOOTHING * (new_rpm - ecu.rpm);

      ecu.data_valid = true;
      ecu.last_update = now;
      lastRpmUpdateMs = now;
    }
    return;
  }

  // Unknown frame → ignore
}

// =====================================================
// UPDATED CAN DECODER
// =====================================================
void decodeCAN(const twai_message_t &m) {
  if (m.identifier == 0x770 && m.data_length_code >= 8) {
    // Print raw data for debugging
    Serial.printf("CAN 0x770: ");
    for(int i = 0; i < m.data_length_code; i++) {
      Serial.printf("%02X ", m.data[i]);
    }
    Serial.println();
    
    // Use the frame-based decoder from M5 code
    processECUData_770(m);
    
    // Update max RPM
    if (ecu.rpm > rpm_max && ecu.rpm <= MAX_RPM) {
      rpm_max = ecu.rpm;
    }
  }
}

// =====================================================
// UI: BUTTONS
// =====================================================
void drawButton(int x, int y, int w, int h, const char *label) {
  uint16_t fill = gfx->color565(40,40,40);
  gfx->fillRect(x, y, w, h, fill);
  gfx->drawRect(x, y, w, h, fgColor);

  gfx->setTextSize(2);  // slightly smaller
  gfx->setTextColor(fgColor, fill);
  
  // Center the text in the button
  int16_t x1, y1; uint16_t w1, h1;
  gfx->getTextBounds((char*)label, 0, 0, &x1, &y1, &w1, &h1);
  gfx->setCursor(x + (w - w1) / 2, y + (h - h1) / 2 - 2);
  gfx->print(label);
}

void toggleTheme() {
  if (bgColor == BLACK) {
    bgColor = gfx->color565(10,15,40);
    fgColor = gfx->color565(230,230,255);
  } else {
    bgColor = BLACK;
    fgColor = WHITE;
  }
  rpmFrameDirty = true;
}

void drawFunkButton(bool active) {
  int r  = UI_FUNK_R;
  int cx = UI_FUNK_CX;
  int cy = UI_FUNK_CY;

  // Clear background area around button
  gfx->fillRect(cx - 50, cy - 30, 200, 60, bgColor);

  uint16_t color = active ? gfx->color565(0,200,0) : gfx->color565(220,0,0);

  gfx->fillCircle(cx, cy, r, color);
  gfx->drawCircle(cx, cy, r, fgColor);

  gfx->setTextSize(UI_FUNK_TEXT_SIZE);
  gfx->setTextColor(fgColor, bgColor);
  gfx->setCursor(cx + r + 10, cy - 8);
  gfx->print("FuncPin 38");
}

// =====================================================
// DRAW UI
// =====================================================
void drawUI() {
  gfx->fillScreen(bgColor);
  gfx->setTextColor(fgColor, bgColor);

  // Title
  gfx->setTextSize(UI_TITLE_SIZE);
  const char *title = "RWB JANINE DASH";

  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds((char*)title, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor((SCREEN_W - w) / 2, UI_TITLE_Y);
  gfx->print(title);

  // Max RPM label
  gfx->setTextSize(UI_MAXRPM_LABEL_SIZE);
  gfx->setCursor(UI_MAXRPM_LABEL_X, UI_MAXRPM_LABEL_Y);
  gfx->print("Max RPM:");

  rpmFrameDirty = true;

  // Data cards
  int cardTop = UI_CARD_TOP;
  int cardH   = UI_CARD_H;
  int margin  = UI_CARD_MARGIN;
  int cardW   = (SCREEN_W - 4 * margin) / 3;

  int c1 = margin;
  int c2 = c1 + cardW + margin;
  int c3 = c2 + cardW + margin;

  gfx->drawRoundRect(c1, cardTop, cardW, cardH, 10, fgColor);
  gfx->drawRoundRect(c2, cardTop, cardW, cardH, 10, fgColor);
  gfx->drawRoundRect(c3, cardTop, cardW, cardH, 10, fgColor);

  gfx->setTextSize(UI_CARD_TITLE_SIZE);
  gfx->setCursor(c1 + 10, cardTop + 10);
  gfx->print("BATTERY");
  gfx->setCursor(c2 + 10, cardTop + 10);
  gfx->print("MOTOR");
  gfx->setCursor(c3 + 10, cardTop + 10);
  gfx->print("LAMBDA");

  // Buttons
  drawButton(BTN_THEME_X, BTN_THEME_Y, BTN_THEME_W, BTN_THEME_H, "THEME");
  drawButton(BTN_RESET_X, BTN_RESET_Y, BTN_THEME_W, BTN_THEME_H, "RESET");

  // Funk button
  drawFunkButton(funk_active);
}

// =====================================================
// 3D RPM BAR - UPDATED FOR SMALLER HEIGHT
// =====================================================
void drawRPMBar(uint16_t rpm) {
  static int lastFw = 0;

  int gx = UI_RPMBAR_X;
  int gy = UI_RPMBAR_Y;
  int gw = UI_RPMBAR_W;
  int gh = UI_RPMBAR_H;

  if (rpmFrameDirty) {
    gfx->fillRect(gx - 6, gy - 6, gw + 12, gh + 12, bgColor);

    uint16_t shadow       = gfx->color565(10,10,10);
    uint16_t frameDark    = gfx->color565(25,25,25);
    uint16_t frameLight   = gfx->color565(140,140,140);
    uint16_t wellColor    = gfx->color565(5,5,5);
    uint16_t topHighlight = gfx->color565(60,60,60);

    gfx->fillRoundRect(gx+4, gy+4, gw, gh, 10, shadow);
    gfx->fillRoundRect(gx,   gy,   gw, gh, 10, frameDark);
    gfx->drawRoundRect(gx,   gy,   gw, gh, 10, frameLight);
    gfx->fillRoundRect(gx+4, gy+4, gw-8, gh-8, 8, wellColor);
    gfx->fillRoundRect(gx+5, gy+5, gw-10, (gh-10)/2, 6, topHighlight);

    lastFw = 0;
    rpmFrameDirty = false;
  }

  float frac = min(1.0f, float(rpm) / MAX_RPM);
  int innerX = gx + 6;
  int innerY = gy + 6;
  int innerW = gw - 12;
  int innerH = gh - 12;

  int fw = int(frac * innerW);

  if (fw > lastFw) {
    for (int x = lastFw; x < fw; x++) {
      float t = float(x) / innerW;

      uint16_t body =
        (t < 0.7f)  ? gfx->color565(0,200,0) :
        (t < 0.85f) ? gfx->color565(255,215,0) :
                      gfx->color565(255,0,0);

      uint16_t hi =
        (t < 0.7f)  ? gfx->color565(150,255,150) :
        (t < 0.85f) ? gfx->color565(255,240,150) :
                      gfx->color565(255,150,150);

      gfx->drawFastVLine(innerX + x, innerY, 3, hi);
      gfx->drawFastVLine(innerX + x, innerY + 3, innerH - 4, body);
    }
  } else if (fw < lastFw) {
    uint16_t well = gfx->color565(5,5,5);
    uint16_t top  = gfx->color565(60,60,60);
    gfx->fillRect(innerX + fw, innerY + 3, lastFw - fw, innerH - 4, well);
    gfx->fillRect(innerX + fw, innerY,     lastFw - fw, 3, top);
  }

  lastFw = fw;
}

// =====================================================
// UPDATE TEXT - COMPACT
// =====================================================
void updateText() {
  gfx->setTextColor(fgColor, bgColor);

  // Max RPM value
  gfx->fillRect(UI_MAXRPM_VAL_X, UI_MAXRPM_VAL_Y, 100, 30, bgColor);
  gfx->setTextSize(UI_MAXRPM_VAL_SIZE);
  gfx->setCursor(UI_MAXRPM_VAL_X, UI_MAXRPM_VAL_Y);
  gfx->printf("%5u", rpm_max);

  // RPM value
  int textW = 0, textH = 0;
  {
    char buf[8];
    snprintf(buf, sizeof(buf), "%5u", ecu.rpm);
    int16_t bx, by; uint16_t bw, bh;
    gfx->setTextSize(UI_RPMVAL_SIZE);
    gfx->getTextBounds(buf, 0, 0, &bx, &by, &bw, &bh);
    textW = bw; textH = bh;
  }

  // Clear previous area
  int rpmValAreaW = textW + 20;
  int rpmValAreaH = textH + 10;
  int rpmValAreaX = (SCREEN_W - rpmValAreaW) / 2;
  int rpmValAreaY = UI_RPMVAL_Y - 5;
  gfx->fillRect(rpmValAreaX, rpmValAreaY, rpmValAreaW, rpmValAreaH, bgColor);

  gfx->setTextSize(UI_RPMVAL_SIZE);
  gfx->setCursor((SCREEN_W - textW) / 2, UI_RPMVAL_Y);
  gfx->printf("%5u", ecu.rpm);

  // Data card values
  int cardTop = UI_CARD_TOP;
  int margin  = UI_CARD_MARGIN;
  int cardW   = (SCREEN_W - 4 * margin) / 3;
  int valY    = cardTop + 35;

  int c1 = margin;
  int c2 = c1 + cardW + margin;
  int c3 = c2 + cardW + margin;

  gfx->setTextSize(UI_CARD_VALUE_SIZE);

  // Battery
  gfx->fillRect(c1 + 10, valY, cardW - 20, 30, bgColor);
  gfx->setCursor(c1 + 10, valY);
  gfx->printf("%4.1fV", ecu.batt);

  // Motor temp
  gfx->fillRect(c2 + 10, valY, cardW - 20, 30, bgColor);
  gfx->setCursor(c2 + 10, valY);
  gfx->printf("%3.0fC", ecu.motor);

  // Lambda
  gfx->fillRect(c3 + 10, valY, cardW - 20, 30, bgColor);

  uint16_t lambdaColor;
  if (!ecu.lambda_valid)      lambdaColor = RED;
  else if (ecu.lambda < 0.95) lambdaColor = ORANGE;
  else if (ecu.lambda > 1.05) lambdaColor = BLUE;
  else                        lambdaColor = GREEN;

  gfx->setTextColor(lambdaColor, bgColor);
  gfx->setCursor(c3 + 10, valY);
  gfx->printf("%.3f", ecu.lambda);

  // Restore default text color
  gfx->setTextColor(fgColor, bgColor);
}

// =====================================================
// ESP-NOW SEND CALLBACK
// =====================================================
void onEspNowSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  if (tx_info && tx_info->des_addr) {
    const uint8_t *mac = tx_info->des_addr;
    Serial.printf("ESP-NOW send to %02X:%02X:%02X:%02X:%02X:%02X -> %s\n",
      mac[0],mac[1],mac[2],mac[3],mac[4],mac[5],
      status == ESP_NOW_SEND_SUCCESS ? "OK" : "FAIL");
  }
}

// =====================================================
// SEND
// =====================================================
void sendEspNow() {
  DashPacket p;
  p.rpm  = ecu.rpm;
  p.batt = ecu.batt;
  p.motor = ecu.motor;
  p.dk   = ecu.throttle_dk;
  p.gp   = ecu.throttle_pedal;
  p.funk = funk_active ? 1 : 0;

  esp_now_send(broadcastAddr, (uint8_t*)&p, sizeof(p));
}

// =====================================================
// TOUCH HANDLING
// =====================================================
void handleTouchPress(int16_t x, int16_t y) {
  if (pointInRect(x, y, BTN_THEME_X, BTN_THEME_Y, BTN_THEME_W, BTN_THEME_H)) {
    toggleTheme();
    drawUI();
  }
  if (pointInRect(x, y, BTN_RESET_X, BTN_RESET_Y, BTN_THEME_W, BTN_THEME_H)) {
    rpm_max = 0;
    drawUI();
  }
}

void handleTouch() {
  int n = touch.getSamples(&touchInfo);
  if (n > 0 && touchInfo.count > 0)
    handleTouchPress(touchInfo.x[0], touchInfo.y[0]);
}

// =====================================================
// ESP-NOW INIT
// =====================================================
void initEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);

  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    return;
  }

  esp_now_register_send_cb(onEspNowSent);

  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  peer.encrypt = false;
  memcpy(peer.peer_addr, broadcastAddr, 6);
  esp_now_add_peer(&peer);
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000); // Give Serial time to initialize
  Serial.println("=== RWB JANINE DASH STARTING ===");
  Serial.println("Using M5 Frame-Based CAN Decoder");

  gfx->begin();
  drawUI();

  Wire.begin(TP_SDA_PIN, TP_SCL_PIN);
  touch.init(TP_SDA_PIN, TP_SCL_PIN, -1, -1);

  can_ok = waveshare_twai_init();
  if (can_ok) {
    Serial.println("CAN Bus initialized successfully");
  } else {
    Serial.println("CAN Bus initialization FAILED");
  }

  initEspNow();

  lastRpmUpdateMs = millis();

  // Initialize default ECU values
  ecu.rpm = 0;
  ecu.batt = 12.4;
  ecu.motor = 20.0;
  ecu.throttle_dk = 0;
  ecu.throttle_pedal = 0;
  ecu.lambda = 1.0;
  ecu.lambda_valid = false;

  Serial.println("Setup complete - waiting for CAN data...");
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  static uint32_t lastUI = 0;
  static uint32_t lastDebug = 0;

  if (testMode) {
    ecu.rpm = random(3500, 4500);
    ecu.batt = 12.5 + (random(0,100) * 0.01f);
    ecu.motor = random(60, 105);
    ecu.throttle_dk = random(0, 101);
    ecu.throttle_pedal = random(0, 101);
    ecu.lambda = 1.0;
  }
  else {
    if (can_ok) {
      twai_message_t m;
      if (twai_receive(&m, pdMS_TO_TICKS(10)) == ESP_OK) {
        decodeCAN(m);
      }
    }
    
    // RPM timeout
    if (millis() - lastRpmUpdateMs > RPM_TIMEOUT_MS) {
      ecu.rpm = 0;
      rpm_filtered = 0;
    }
    
    // Debug output every 2 seconds
    if (millis() - lastDebug > 2000) {
      Serial.printf("ECU STATE: RPM=%u Batt=%.1fV Motor=%.1fC Lambda=%.3f Valid=%s\n", 
                   ecu.rpm, ecu.batt, ecu.motor, ecu.lambda, 
                   ecu.lambda_valid ? "YES" : "NO");
      lastDebug = millis();
    }
  }

  handleTouch();

  if (millis() - lastUI > 100) {
    drawRPMBar(ecu.rpm);
    updateText();
    sendEspNow();
    lastUI = millis();
  }
}
