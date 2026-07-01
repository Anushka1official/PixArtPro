#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <XPT2046_Touchscreen.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>

// =====================================================
// MAIN ESP32-S3-N16R8 — PixArt Pro v41
// Merged: UI + Image Processing + Color Sorter
//
// Color sorter is FULLY NON-BLOCKING via state machine.
// It runs concurrently with WiFi, touch, hopper comms,
// and BMP processing — no delay() calls anywhere in
// the sort path.
//
// Requires: Adafruit_TCS34725 library >= 1.4.0
//           (uses getRawDataNoDelay)
// =====================================================


// =====================================================
// DUMPER SERVO — touchscreen controlled only
// Physical button removed. Triggered by STOP button
// on touchscreen: swings to 90°, holds 5 s, returns 0°.
// Non-blocking state machine — no delay() used.
// =====================================================
#define DUMPER_SERVO_PIN 14

Servo dumperServo;

// --- Dumper state machine ---
enum DumperState { DUMPER_IDLE, DUMPER_OPEN, DUMPER_RETURNING };
DumperState   dumperState     = DUMPER_IDLE;
unsigned long dumperStateTimer = 0;
const unsigned long DUMPER_HOLD_MS = 5000;   // hold open for 5 seconds

void dumperPinLockZero() {
  // Lock servo pin to 0° via LEDC before Servo library takes over —
  // prevents glitch/jitter on boot.
  ledcAttach(DUMPER_SERVO_PIN, 50, 16);
  ledcWrite(DUMPER_SERVO_PIN, 1638);   // 500µs = 0°
}

void dumperSetup() {
  ledcDetach(DUMPER_SERVO_PIN);
  dumperServo.setPeriodHertz(50);
  dumperServo.attach(DUMPER_SERVO_PIN, 500, 2400);
  dumperServo.write(0);   // park at 0°
  dumperState = DUMPER_IDLE;
  Serial.println("[DUMPER] Ready. Touchscreen controlled.");
}

// Call this to trigger a dump cycle from the STOP button.
// Safe to call even if already in progress — ignored if busy.
void dumperTrigger() {
  if (dumperState != DUMPER_IDLE) return;  // already running, ignore
  dumperServo.write(90);
  dumperState      = DUMPER_OPEN;
  dumperStateTimer = millis();
  Serial.println("[DUMPER] Triggered -> 90 deg, holding 5 s");
}

// Non-blocking update — call every loop().
void dumperUpdate() {
  if (dumperState == DUMPER_IDLE) return;

  unsigned long now = millis();

  if (dumperState == DUMPER_OPEN) {
    if (now - dumperStateTimer < DUMPER_HOLD_MS) return;
    // Hold time elapsed — return to 0°
    dumperServo.write(0);
    dumperState      = DUMPER_RETURNING;
    dumperStateTimer = now;
    Serial.println("[DUMPER] Returning -> 0 deg");
    return;
  }

  if (dumperState == DUMPER_RETURNING) {
    // Give servo ~600 ms to physically reach 0° before declaring idle.
    // Adjust if your servo is slower.
    if (now - dumperStateTimer < 600) return;
    dumperState = DUMPER_IDLE;
    Serial.println("[DUMPER] Idle.");
  }
}


// =====================================================
// 1. WIFI SETTINGS
// =====================================================
const char* ssid     = "Anushka phone 2";
const char* password = "69696969";
WebServer server(80);


// =====================================================
// 2. PIN ASSIGNMENT — existing hardware
// =====================================================
HardwareSerial HopperSerial(1);
const int UART_TX_TO_HOPPER   = 40;
const int UART_RX_FROM_HOPPER = 41;

const int SD_CS_PIN   = 38;
const int SD_SCK_PIN  = 12;
const int SD_MOSI_PIN = 11;
const int SD_MISO_PIN = 13;

const int TFT_CS_PIN   = 5;
const int TFT_DC_PIN   = 6;
const int TFT_RST_PIN  = 7;
const int TOUCH_CS_PIN = 4;

SPIClass sharedBus(FSPI);
Adafruit_ILI9341 tft(&sharedBus, TFT_DC_PIN, TFT_CS_PIN, TFT_RST_PIN);
XPT2046_Touchscreen touch(TOUCH_CS_PIN);

const int  TFT_WIDTH          = 240;
const int  TFT_HEIGHT         = 320;
const int  TOUCH_MIN_X        = 250;
const int  TOUCH_MAX_X        = 3900;
const int  TOUCH_MIN_Y        = 250;
const int  TOUCH_MAX_Y        = 3900;
const int  TOUCH_MIN_PRESSURE = 1200;
const bool TOUCH_INVERT_X     = true;
const bool TOUCH_INVERT_Y     = true;

bool displayReady = false;
bool touchLocked  = false;


// =====================================================
// 3. PIN ASSIGNMENT — color sorter (new, no conflicts)
//
//  GPIO1  -> TCS34725 SDA
//  GPIO2  -> TCS34725 SCL
//  GPIO3  -> Sensor LED (enable HIGH)
//  GPIO15 -> Sorting servo signal
//  GPIO16 -> Solenoid gate (MOSFET/driver, active HIGH)
// =====================================================
#define SORT_SDA_PIN       1
#define SORT_SCL_PIN       2
#define SORT_LED_PIN       3
#define SORT_SERVO_PIN    15
#define SORT_SOLENOID_PIN 16


// =====================================================
// 4. IMAGE SETTINGS
// =====================================================
const int BMP_HEADER_SIZE = 54;
const int IMAGE_WIDTH     = 32;
const int IMAGE_HEIGHT    = 32;
// BMP row size padded to 4-byte boundary:
// ((32 * 3 + 3) & ~3) = 96 — computed so it tracks IMAGE_WIDTH
const int ROW_SIZE_BYTES  = ((IMAGE_WIDTH * 3 + 3) & ~3);

uint8_t colorMap[IMAGE_HEIGHT][IMAGE_WIDTH];

const char* UPLOADED_IMAGE_PATH = "/uploaded.bmp";

// Marble color palette — for BMP → color-ID mapping
struct MarbleColor { int id; const char* name; int r, g, b; };
MarbleColor colorPalette[] = {
  {1, "RED",    255,   0,   0},
  {2, "YELLOW", 255, 255,   0},
  {3, "GREEN",    0, 255,   0},
  {4, "BLUE",     0,   0, 255},
  {5, "WHITE",  255, 255, 255},
  {6, "BLACK",    0,   0,   0}
};
const int NUM_COLORS = 6;


// =====================================================
// 5. COLOR SORTER CONFIGURATION
// =====================================================

// --- Servo angles per bin (calibrate to your hardware) ---
#define SORT_ANGLE_RED      0
#define SORT_ANGLE_YELLOW   9
#define SORT_ANGLE_GREEN   16
#define SORT_ANGLE_BLUE    24
#define SORT_ANGLE_WHITE   32
#define SORT_ANGLE_BLACK   41
#define SORT_ANGLE_UNKNOWN  0

// --- Timing (non-blocking; all in ms) ---
// Sensor is polled only after a full integration cycle completes.
// TCS34725_INTEGRATIONTIME_50MS = 50 ms; add 10 ms margin.
const unsigned long SORT_SENSOR_INTERVAL_MS = 60;
const unsigned long SORT_SERVO_SETTLE_MS    = 500;   // mechanical settle
const unsigned long SORT_SOLENOID_ON_MS     = 150;   // push pulse
const unsigned long SORT_COOLDOWN_MS        = 400;   // post-push settle

// --- Ball detection threshold (calibrate) ---
//   Clear channel < threshold  → tube empty
//   Clear channel >= threshold → ball present
const uint16_t SORT_BALL_THRESHOLD = 1115;

// --- Color distance reject threshold ---
//   If the nearest calibrated color is further than this,
//   the ball is classified as UNKNOWN.
const long SORT_MAX_DIST_SQ = 7500;

// --- Sensor color references (chromacity-normalised 0-255) ---
//   NOTE: these example values must be re-measured under your
//   actual lighting with your physical marble colors.
//   Red and yellow are very close; careful calibration matters.
struct SensorColorRef {
  const char* name;
  int r, g, b;
  int servoAngle;
  int colorID;       // maps to colorPalette IDs 1-6
};
SensorColorRef sensorColors[] = {
  { "RED",    134,  75,  44, SORT_ANGLE_RED,     1 },
  { "YELLOW", 134,  84,  36, SORT_ANGLE_YELLOW,  2 },
  { "GREEN",   96, 104,  54, SORT_ANGLE_GREEN,   3 },
  { "BLUE",   100,  97,  57, SORT_ANGLE_BLUE,    4 },
  { "WHITE",  116,  86,  51, SORT_ANGLE_WHITE,   5 },
  { "BLACK",  103,  97,  53, SORT_ANGLE_BLACK,   6 },
};
const int NUM_SENSOR_COLORS = 6;

// --- Hardware objects ---
Adafruit_TCS34725 colorSensor(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);
Servo sortServo;

// --- State machine ---
enum SortState {
  SORT_IDLE,          // polling; waiting for a ball
  SORT_SERVO_MOVING,  // servo moving to target bin
  SORT_SOLENOID_ON,   // solenoid firing
  SORT_COOLDOWN       // post-push settle before next poll
};
SortState      sortState         = SORT_IDLE;
unsigned long  sortStateTimer    = 0;
unsigned long  lastSensorPoll    = 0;
String         lastSortedColor   = "Empty";
int            sortBallCount     = 0;
bool           colorSortEnabled  = true;  // can be toggled via web /sorton /sortoff
bool           colorSorterReady  = false; // false if sensor not found on boot


// =====================================================
// 6. SYSTEM STATE
// =====================================================
bool sdReady              = false;
bool machineBusy          = false;
bool uploadReadyToProcess = false;
File uploadFile;

const size_t MAX_UPLOAD_BMP_BYTES = 64 * 1024;
uint8_t  uploadedBmpRam[MAX_UPLOAD_BMP_BYTES];
size_t   uploadedBmpRamSize   = 0;
bool     uploadedBmpInRam     = false;
bool     uploadedBmpSavedToSD = false;
bool     uploadTooLarge       = false;

unsigned long lastTouchTime = 0;
const unsigned long TOUCH_DEBOUNCE_MS = 250;

String   displayMessage      = "Starting...";
uint16_t displayMessageColor = ILI9341_WHITE;


// =====================================================
// SCREEN / MODE STATE
// =====================================================
enum Screen { SCREEN_MAIN, SCREEN_CUSTOM, SCREEN_SAMPLE };
Screen currentScreen = SCREEN_MAIN;

struct TouchButton { int x, y, w, h; const char* label; uint16_t color; };


// =====================================================
// FORWARD DECLARATIONS
// =====================================================
void handleHopperSerial();
void colorSortUpdate();
void displaySetMessage(const String& msg, uint16_t color = ILI9341_WHITE);
bool refreshBmpFileList();
void drawButton(const TouchButton& b);
bool pointInsideButton(int x, int y, const TouchButton& b);
bool processBMPFromRAMToColorMap(const uint8_t* data, size_t dataSize);
bool runUploadedFromRAM();
bool runUploadedAuto();
void drawTouchUI();
void drawMainMenu();
void drawCustomScreen();
void drawSampleScreen();
bool getTouchPoint(int& x, int& y);
void dumperTrigger();
extern bool pendingJobRun;


// =====================================================
// 7. HOPPER UART
// =====================================================
void handleHopperSerial() {
  while (HopperSerial.available()) {
    String msg = HopperSerial.readStringUntil('\n');
    msg.trim();
    if (msg.length() == 0) continue;
    Serial.print("[HOPPER] "); Serial.println(msg);
    if (msg == "JOB_DONE" || msg == "STOPPED") {
      machineBusy = false;
      displaySetMessage(msg == "JOB_DONE" ? "Job done!" : "Stopped", ILI9341_GREEN);
    }
    if (msg.startsWith("JOB_ERROR") || msg.startsWith("HOMING_ERROR")) {
      machineBusy = false;
      displaySetMessage("Hopper error", ILI9341_RED);
    }
  }
}

// Yields to hopper serial, web server, AND color sorter while waiting.
void nonBlockingWait(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    handleHopperSerial();
    if (WiFi.status() == WL_CONNECTED) server.handleClient();
    colorSortUpdate();
    delay(1);
  }
}


// =====================================================
// 8. SD CARD
// =====================================================
bool setupSDCard() {
  Serial.println("[SD] Initializing...");
  pinMode(SD_CS_PIN, OUTPUT); digitalWrite(SD_CS_PIN, HIGH);
  if (!SD.begin(SD_CS_PIN, sharedBus, 4000000)) {
    Serial.println("[SD] Mount failed."); return false;
  }
  if (SD.cardType() == CARD_NONE) { Serial.println("[SD] No card."); return false; }
  Serial.println("[SD] Ready.");
  return true;
}


// =====================================================
// 9. IMAGE PROCESSING
// =====================================================

// Perceptual-weighted colour distance (2R + 4G + 3B)
int findClosestColor(int r, int g, int b) {
  long minDist = 2000000;
  int  bestID  = 6;
  for (int i = 0; i < NUM_COLORS; i++) {
    long dr = r - colorPalette[i].r;
    long dg = g - colorPalette[i].g;
    long db = b - colorPalette[i].b;
    long dist = (dr*dr*2) + (dg*dg*4) + (db*db*3);
    if (dist < minDist) { minDist = dist; bestID = colorPalette[i].id; }
  }
  return bestID;
}

// FIXED vs v40: reads one full BMP row per seek (was one seek per pixel).
// 32 seeks total instead of 1,024 — dramatically faster on SD card.
bool processBMPFromSDToColorMap(const char* imagePath) {
  if (!sdReady) { Serial.println("[BMP] SD not ready."); return false; }

  File f = SD.open(imagePath, FILE_READ);
  if (!f) { Serial.printf("[BMP] Cannot open %s\n", imagePath); return false; }

  uint8_t sig[2];
  f.seek(0); f.read(sig, 2);
  if (sig[0] != 'B' || sig[1] != 'M') { f.close(); return false; }

  uint32_t off = BMP_HEADER_SIZE;
  int32_t  bmpW = 0, bmpH = 0;
  uint16_t bpp  = 0;
  f.seek(10); f.read((uint8_t*)&off,  4);
  f.seek(18); f.read((uint8_t*)&bmpW, 4);
             f.read((uint8_t*)&bmpH,  4);
  f.seek(28); f.read((uint8_t*)&bpp,  2);

  if (bmpW != IMAGE_WIDTH || abs(bmpH) != IMAGE_HEIGHT || bpp != 24) {
    f.close(); return false;
  }

  bool bu = (bmpH > 0);   // BMP bottom-up flag
  uint8_t rowBuf[ROW_SIZE_BYTES];

  for (int y = 0; y < IMAGE_HEIGHT; y++) {
    handleHopperSerial();
    if (WiFi.status() == WL_CONNECTED) server.handleClient();
    colorSortUpdate();

    int bmpRow = bu ? (IMAGE_HEIGHT - 1 - y) : y;
    uint32_t rowOffset = off + (uint32_t)bmpRow * ROW_SIZE_BYTES;

    f.seek(rowOffset);
    if (f.read(rowBuf, ROW_SIZE_BYTES) < ROW_SIZE_BYTES) { f.close(); return false; }

    for (int x = 0; x < IMAGE_WIDTH; x++) {
      // BMP stores pixels as BGR
      colorMap[y][x] = findClosestColor(rowBuf[x*3+2], rowBuf[x*3+1], rowBuf[x*3+0]);
    }
  }

  f.close();
  return true;
}

bool processBMPFromRAMToColorMap(const uint8_t* data, size_t dataSize) {
  if (!data || dataSize < (size_t)BMP_HEADER_SIZE) return false;
  if (data[0] != 'B' || data[1] != 'M') return false;

  uint32_t off = 0;
  int32_t  bmpW = 0, bmpH = 0;
  uint16_t bpp  = 0;
  memcpy(&off,  data + 10, 4);
  memcpy(&bmpW, data + 18, 4);
  memcpy(&bmpH, data + 22, 4);
  memcpy(&bpp,  data + 28, 2);

  if (bmpW != IMAGE_WIDTH || abs(bmpH) != IMAGE_HEIGHT || bpp != 24) return false;

  const uint32_t rowSize = ((uint32_t)bmpW * 3 + 3) & ~3UL;
  if (off >= dataSize || off + rowSize * IMAGE_HEIGHT > dataSize) return false;

  bool bu = (bmpH > 0);

  for (int y = 0; y < IMAGE_HEIGHT; y++) {
    handleHopperSerial();
    if (WiFi.status() == WL_CONNECTED) server.handleClient();
    colorSortUpdate();

    int bmpRow = bu ? (IMAGE_HEIGHT - 1 - y) : y;
    for (int x = 0; x < IMAGE_WIDTH; x++) {
      uint32_t pos = off + (uint32_t)bmpRow * rowSize + (uint32_t)x * 3;
      colorMap[y][x] = findClosestColor(data[pos+2], data[pos+1], data[pos+0]);
    }
  }
  return true;
}

void printColorMap() {
  Serial.println("--- COLOR MAP ---");
  for (int y = IMAGE_HEIGHT-1; y >= 0; y--) {
    for (int x = 0; x < IMAGE_WIDTH; x++) { Serial.print(colorMap[y][x]); Serial.print(" "); }
    Serial.println();
  }
}


// =====================================================
// 10. SEND MAP TO HOPPER
// =====================================================
void sendColorMapToHopper() {
  Serial.println("[MAIN] Sending map to hopper...");
  displaySetMessage("Sending to hopper...", ILI9341_YELLOW);
  HopperSerial.println("MAP_BEGIN 32 32"); nonBlockingWait(50);
  for (int y = 0; y < IMAGE_HEIGHT; y++) {
    HopperSerial.print("ROW "); HopperSerial.print(y); HopperSerial.print(" ");
    for (int x = 0; x < IMAGE_WIDTH; x++) HopperSerial.print(colorMap[y][x]);
    HopperSerial.println(); nonBlockingWait(10);
  }
  HopperSerial.println("MAP_END"); nonBlockingWait(200);
  HopperSerial.println("START_JOB");
  machineBusy = true;
  Serial.println("[MAIN] START_JOB sent.");
  displaySetMessage("Job started!", ILI9341_GREEN);
}

bool runImagePath(const char* imagePath) {
  if (machineBusy) { displaySetMessage("Machine busy", ILI9341_RED); return false; }
  displaySetMessage("Processing...", ILI9341_YELLOW);
  if (processBMPFromSDToColorMap(imagePath)) { printColorMap(); sendColorMapToHopper(); return true; }
  displaySetMessage("BMP failed", ILI9341_RED); return false;
}

bool runUploadedFromRAM() {
  if (machineBusy) { displaySetMessage("Machine busy", ILI9341_RED); return false; }
  if (!uploadedBmpInRam || uploadedBmpRamSize == 0) { displaySetMessage("No RAM BMP", ILI9341_RED); return false; }
  displaySetMessage("Processing...", ILI9341_YELLOW);
  if (processBMPFromRAMToColorMap(uploadedBmpRam, uploadedBmpRamSize)) { printColorMap(); sendColorMapToHopper(); return true; }
  displaySetMessage("BMP failed", ILI9341_RED); return false;
}

bool runUploadedAuto() {
  if (machineBusy) { displaySetMessage("Machine busy", ILI9341_RED); return false; }
  if (sdReady && uploadedBmpSavedToSD && SD.exists(UPLOADED_IMAGE_PATH)) {
    if (runImagePath(UPLOADED_IMAGE_PATH)) return true;
  }
  if (uploadedBmpInRam && uploadedBmpRamSize > 0) return runUploadedFromRAM();
  displaySetMessage("No uploaded BMP", ILI9341_RED); return false;
}


// =====================================================
// 11. COLOR SORTER — NON-BLOCKING STATE MACHINE
//
// Call colorSortUpdate() every loop iteration.
// Each call does only the minimum work for the current
// state and returns immediately.  No delay() anywhere.
//
// State flow:
//   SORT_IDLE
//     → poll sensor every SORT_SENSOR_INTERVAL_MS
//     → if ball present & new color → move servo
//                                   → SORT_SERVO_MOVING
//     → if same color or no ball   → stay in SORT_IDLE
//
//   SORT_SERVO_MOVING (wait SORT_SERVO_SETTLE_MS)
//     → fire solenoid → SORT_SOLENOID_ON
//
//   SORT_SOLENOID_ON (wait SORT_SOLENOID_ON_MS)
//     → solenoid off → SORT_COOLDOWN
//
//   SORT_COOLDOWN (wait SORT_COOLDOWN_MS)
//     → back to SORT_IDLE
// =====================================================

// Match a normalised RGB reading against sensorColors[].
// Returns index into sensorColors[], or -1 for UNKNOWN.
// Uses perceptual weighting identical to the BMP processor.
int matchSensorColor(int r, int g, int b) {
  long minDist = SORT_MAX_DIST_SQ + 1;
  int  bestIdx = -1;
  for (int i = 0; i < NUM_SENSOR_COLORS; i++) {
    long dr = r - sensorColors[i].r;
    long dg = g - sensorColors[i].g;
    long db = b - sensorColors[i].b;
    long d  = (dr*dr*2) + (dg*dg*4) + (db*db*3);
    if (d < minDist) { minDist = d; bestIdx = i; }
  }
  return (minDist <= SORT_MAX_DIST_SQ) ? bestIdx : -1;
}

bool initColorSorter() {
  Serial.println("[SORT] Initialising TCS34725...");
  pinMode(SORT_LED_PIN,      OUTPUT);
  pinMode(SORT_SOLENOID_PIN, OUTPUT);
  digitalWrite(SORT_LED_PIN,      HIGH);  // sensor LED on
  digitalWrite(SORT_SOLENOID_PIN, HIGH);  // solenoid off (safe default, relay active-LOW)

  Wire.begin(SORT_SDA_PIN, SORT_SCL_PIN);

  if (!colorSensor.begin()) {
    Serial.println("[SORT] ERROR: TCS34725 not found. Check wiring.");
    Serial.println("[SORT] Color sorting disabled.");
    return false;
  }

  sortServo.setPeriodHertz(50);
  sortServo.attach(SORT_SERVO_PIN, 500, 2400);
  sortServo.write(SORT_ANGLE_UNKNOWN);   // park at home position
  delay(400);                            // one-time mechanical settle at boot

  sortState      = SORT_IDLE;
  lastSortedColor = "Empty";
  sortBallCount   = 0;

  Serial.println("[SORT] Ready. Sorting enabled.");
  Serial.printf( "[SORT] Ball threshold=%d  MaxDistSq=%ld\n",
    SORT_BALL_THRESHOLD, SORT_MAX_DIST_SQ);
  return true;
}

void colorSortUpdate() {
  if (!colorSortEnabled || !colorSorterReady) return;

  unsigned long now = millis();

  // ── SORT_IDLE ────────────────────────────────────────
  if (sortState == SORT_IDLE) {
    if (now - lastSensorPoll < SORT_SENSOR_INTERVAL_MS) return;
    lastSensorPoll = now;

    uint16_t r16, g16, b16, c16;
    // getRawDataNoDelay() reads registers without blocking.
    // We wait >= integration time (60ms interval) so data is always fresh.
colorSensor.getRawData(&r16, &g16, &b16, &c16);
    // No ball in tube
    if (c16 < SORT_BALL_THRESHOLD) {
      digitalWrite(SORT_SOLENOID_PIN, HIGH);  // guarantee solenoid off
      if (lastSortedColor != "Empty") {
        lastSortedColor = "Empty";
        Serial.println("[SORT] Tube empty.");
      }
      return;
    }

    // Ball present — normalise to chromacity (removes luminance variation)
    float sum = (float)(r16 + g16 + b16);
    if (sum < 1.0f) sum = 1.0f;
    int rN = (int)(255.0f * r16 / sum);
    int gN = (int)(255.0f * g16 / sum);
    int bN = (int)(255.0f * b16 / sum);

    int idx = matchSensorColor(rN, gN, bN);
    const char* colorName = (idx >= 0) ? sensorColors[idx].name : "UNKNOWN";
    int angle = (idx >= 0) ? sensorColors[idx].servoAngle : SORT_ANGLE_UNKNOWN;

    // State transition guard — only act on a new ball
    if (String(colorName) == lastSortedColor) return;

    Serial.printf("[SORT] New ball: %s -> %s  (r=%d g=%d b=%d c=%d)\n",
      lastSortedColor.c_str(), colorName, rN, gN, bN, c16);

    // Move servo to target bin
    sortServo.write(angle);
    lastSortedColor = colorName;
    sortState       = SORT_SERVO_MOVING;
    sortStateTimer  = now;

    // Show sort status in bottom bar (non-blocking; only if machine is idle)
    if (!machineBusy) {
      char buf[36];
      snprintf(buf, sizeof(buf), "Sorted: %s (%d balls)", colorName, sortBallCount + 1);
      displaySetMessage(String(buf), ILI9341_CYAN);
    }
    return;
  }

  // ── SORT_SERVO_MOVING ────────────────────────────────
  if (sortState == SORT_SERVO_MOVING) {
    if (now - sortStateTimer < SORT_SERVO_SETTLE_MS) return;
    // Servo settled — fire solenoid
    digitalWrite(SORT_SOLENOID_PIN, LOW);   // fire solenoid (relay active-LOW)
    sortState      = SORT_SOLENOID_ON;
    sortStateTimer = now;
    Serial.println("[SORT] Solenoid ON");
    return;
  }

  // ── SORT_SOLENOID_ON ─────────────────────────────────
  if (sortState == SORT_SOLENOID_ON) {
    if (now - sortStateTimer < SORT_SOLENOID_ON_MS) return;
    digitalWrite(SORT_SOLENOID_PIN, HIGH);  // solenoid off
    sortBallCount++;
    sortState      = SORT_COOLDOWN;
    sortStateTimer = now;
    Serial.printf("[SORT] Solenoid OFF. Total balls sorted: %d\n", sortBallCount);
    return;
  }

  // ── SORT_COOLDOWN ─────────────────────────────────────
  if (sortState == SORT_COOLDOWN) {
    if (now - sortStateTimer < SORT_COOLDOWN_MS) return;
    sortState = SORT_IDLE;
    // Don't reset lastSortedColor here — the same ball may still be in view.
    // It clears naturally in SORT_IDLE when c16 < threshold.
    return;
  }
}


// =====================================================
// DISPLAY HELPERS
// =====================================================
void displaySetMessage(const String& msg, uint16_t color) {
  displayMessage      = msg;
  displayMessageColor = color;
  if (!displayReady) return;
  if (currentScreen == SCREEN_MAIN) return;
  tft.fillRect(0, 290, TFT_WIDTH, 30, ILI9341_BLACK);
  tft.setTextSize(1); tft.setTextColor(color, ILI9341_BLACK);
  tft.setCursor(6, 298);
  String m = msg;
  if (m.length() > 36) m = m.substring(0, 33) + "...";
  tft.print(m);
}

void drawButton(const TouchButton& b) {
  if (!displayReady) return;
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 8, b.color);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 8, ILI9341_WHITE);
  tft.setTextColor(ILI9341_WHITE, b.color);
  tft.setTextSize(2);
  int16_t tx = b.x + (b.w/2) - (strlen(b.label)*6);
  int16_t ty = b.y + (b.h/2) - 8;
  tft.setCursor(tx, ty);
  tft.print(b.label);
}

bool pointInsideButton(int x, int y, const TouchButton& b) {
  return (x >= b.x && x < (b.x+b.w) && y >= b.y && y < (b.y+b.h));
}

bool getTouchPoint(int& x, int& y) {
  if (!displayReady) return false;
  if (touchLocked) {
    if (!touch.touched()) { touchLocked = false; delay(80); }
    return false;
  }
  if (!touch.touched()) return false;
  delay(25);
  if (!touch.touched()) return false;

  TS_Point p1 = touch.getPoint(); delay(10);
  TS_Point p2 = touch.getPoint(); delay(10);
  TS_Point p3 = touch.getPoint();

  int rawX     = (p1.x + p2.x + p3.x) / 3;
  int rawY     = (p1.y + p2.y + p3.y) / 3;
  int pressure = (p1.z + p2.z + p3.z) / 3;

  if (rawX == 4095 || rawX == 0 || rawY == 0) return false;
  if (pressure < TOUCH_MIN_PRESSURE) return false;
  if (abs(p1.x - p3.x) > 180 || abs(p1.y - p3.y) > 180) return false;
  if (rawX < 150 || rawX > 3950 || rawY < 150 || rawY > 3950) return false;

  int mx = map(rawX, TOUCH_MIN_X, TOUCH_MAX_X, 0, TFT_WIDTH  - 1);
  int my = map(rawY, TOUCH_MIN_Y, TOUCH_MAX_Y, 0, TFT_HEIGHT - 1);
  mx = constrain(mx, 0, TFT_WIDTH  - 1);
  my = constrain(my, 0, TFT_HEIGHT - 1);
  if (TOUCH_INVERT_X) mx = (TFT_WIDTH  - 1) - mx;
  if (TOUCH_INVERT_Y) my = (TFT_HEIGHT - 1) - my;

  x = mx; y = my;
  touchLocked = true;
  Serial.printf("[TOUCH] x=%d y=%d z=%d -> screen x=%d y=%d\n",
    rawX, rawY, pressure, x, y);
  return true;
}


// =====================================================
// MAIN MENU
// =====================================================
TouchButton btnMainSample = { 20, 110, 200, 70, "SAMPLE",  0x4208 };
TouchButton btnMainCustom = { 20, 200, 200, 70, "CUSTOM",  ILI9341_BLUE };

void drawMainMenu() {
  if (!displayReady) return;
  currentScreen = SCREEN_MAIN;
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, TFT_WIDTH, 50, ILI9341_NAVY);
  tft.setTextColor(ILI9341_WHITE, ILI9341_NAVY);
  tft.setTextSize(3); tft.setCursor(18, 10); tft.print("PixArt Pro");
  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setCursor(70, 65); tft.print("Select a mode");

  // SAMPLE (disabled)
  tft.fillRoundRect(btnMainSample.x, btnMainSample.y, btnMainSample.w, btnMainSample.h, 12, 0x2104);
  tft.drawRoundRect(btnMainSample.x, btnMainSample.y, btnMainSample.w, btnMainSample.h, 12, 0x4208);
  tft.setTextColor(0x6B6D, 0x2104); tft.setTextSize(2);
  tft.setCursor(btnMainSample.x+38, btnMainSample.y+18); tft.print("SAMPLE");
  tft.setTextSize(1); tft.setTextColor(0x4208, 0x2104);
  tft.setCursor(btnMainSample.x+28, btnMainSample.y+44); tft.print("Coming soon");

  // CUSTOM (active)
  tft.fillRoundRect(btnMainCustom.x, btnMainCustom.y, btnMainCustom.w, btnMainCustom.h, 12, ILI9341_BLUE);
  tft.drawRoundRect(btnMainCustom.x, btnMainCustom.y, btnMainCustom.w, btnMainCustom.h, 12, ILI9341_CYAN);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLUE); tft.setTextSize(2);
  tft.setCursor(btnMainCustom.x+38, btnMainCustom.y+18); tft.print("CUSTOM");
  tft.setTextSize(1); tft.setTextColor(ILI9341_CYAN, ILI9341_BLUE);
  tft.setCursor(btnMainCustom.x+18, btnMainCustom.y+44); tft.print("Upload image via WiFi");

  // Sorter status indicator (bottom-left)
  tft.setTextSize(1); tft.setTextColor(
    colorSorterReady ? ILI9341_GREEN : ILI9341_DARKGREY, ILI9341_BLACK);
  tft.setCursor(10, 290);
  tft.print(colorSorterReady ?
    (colorSortEnabled ? "SORT: ON " : "SORT: PAUSED") :
    "SORT: NO SENSOR");

  // WiFi info
  tft.setTextColor(ILI9341_DARKGREY, ILI9341_BLACK);
  tft.setCursor(10, 305);
  if (WiFi.status() == WL_CONNECTED) {
    tft.print("WiFi: "); tft.print(WiFi.localIP().toString());
  } else {
    tft.print("WiFi: not connected");
  }
}


// =====================================================
// CUSTOM SCREEN
// =====================================================
TouchButton btnCustStart  = {  5, 200, 110, 45, "START JOB", ILI9341_BLUE };
TouchButton btnCustHome   = {120, 200, 115, 45, "HOME",       ILI9341_GREEN};
TouchButton btnCustStop   = {  5, 255,  80, 45, "STOP",       ILI9341_RED  };
TouchButton btnCustElev   = { 90, 255, 145, 45, "ELEV PAUSE", 0x07FF       }; // cyan
TouchButton btnCustBack   = {  5,  12,  65, 28, "< BACK",     ILI9341_DARKGREY};

bool elevatorPaused = false;   // tracks touchscreen pause state for button label

void drawCustomScreen() {
  if (!displayReady) return;
  currentScreen = SCREEN_CUSTOM;
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, TFT_WIDTH, 48, 0x0010);
  tft.setTextColor(ILI9341_CYAN, 0x0010);
  tft.setTextSize(2); tft.setCursor(80, 6); tft.print("CUSTOM");
  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, 0x0010);
  tft.setCursor(68, 30); tft.print("WiFi Upload Mode");

  tft.fillRoundRect(btnCustBack.x, btnCustBack.y, btnCustBack.w, btnCustBack.h, 5, ILI9341_DARKGREY);
  tft.setTextColor(ILI9341_WHITE, ILI9341_DARKGREY);
  tft.setTextSize(1); tft.setCursor(btnCustBack.x+6, btnCustBack.y+10); tft.print("< BACK");

  tft.fillRoundRect(10, 60, 220, 60, 8, 0x0820);
  tft.drawRoundRect(10, 60, 220, 60, 8, ILI9341_GREEN);
  tft.setTextColor(ILI9341_WHITE, 0x0820);
  tft.setTextSize(1); tft.setCursor(18, 72); tft.print("Open this IP in your browser:");
  tft.setTextSize(2); tft.setTextColor(ILI9341_GREEN, 0x0820); tft.setCursor(18, 92);
  if (WiFi.status() == WL_CONNECTED) tft.print(WiFi.localIP().toString());
  else { tft.setTextColor(ILI9341_RED, 0x0820); tft.print("No WiFi"); }

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tft.setCursor(10, 135); tft.print("1. Connect to same WiFi");
  tft.setCursor(10, 150); tft.print("2. Open IP in browser");
  tft.setCursor(10, 165); tft.print("3. Upload 32x32 24-bit BMP");
  tft.setCursor(10, 180); tft.print("4. Job starts automatically");

  tft.fillRoundRect(btnCustStart.x, btnCustStart.y, btnCustStart.w, btnCustStart.h, 8, ILI9341_BLUE);
  tft.drawRoundRect(btnCustStart.x, btnCustStart.y, btnCustStart.w, btnCustStart.h, 8, ILI9341_WHITE);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLUE); tft.setTextSize(1);
  tft.setCursor(btnCustStart.x+8, btnCustStart.y+10); tft.print("START JOB");
  tft.setCursor(btnCustStart.x+4, btnCustStart.y+24); tft.print("(last upload)");

  tft.fillRoundRect(btnCustHome.x, btnCustHome.y, btnCustHome.w, btnCustHome.h, 8, ILI9341_GREEN);
  tft.drawRoundRect(btnCustHome.x, btnCustHome.y, btnCustHome.w, btnCustHome.h, 8, ILI9341_WHITE);
  tft.setTextColor(ILI9341_WHITE, ILI9341_GREEN); tft.setTextSize(2);
  tft.setCursor(btnCustHome.x+18, btnCustHome.y+14); tft.print("HOME");

  tft.fillRoundRect(btnCustStop.x, btnCustStop.y, btnCustStop.w, btnCustStop.h, 8, ILI9341_RED);
  tft.drawRoundRect(btnCustStop.x, btnCustStop.y, btnCustStop.w, btnCustStop.h, 8, ILI9341_WHITE);
  tft.setTextColor(ILI9341_WHITE, ILI9341_RED); tft.setTextSize(2);
  tft.setCursor(btnCustStop.x+8, btnCustStop.y+14); tft.print("STOP");

  // Elevator pause/resume button — label reflects current state
  uint16_t elevColor = elevatorPaused ? ILI9341_ORANGE : 0x07FF;
  tft.fillRoundRect(btnCustElev.x, btnCustElev.y, btnCustElev.w, btnCustElev.h, 8, elevColor);
  tft.drawRoundRect(btnCustElev.x, btnCustElev.y, btnCustElev.w, btnCustElev.h, 8, ILI9341_WHITE);
  tft.setTextColor(ILI9341_WHITE, elevColor); tft.setTextSize(1);
  tft.setCursor(btnCustElev.x+16, btnCustElev.y+12);
  tft.print(elevatorPaused ? "ELEV RESUME" : "ELEV PAUSE");
  tft.setCursor(btnCustElev.x+22, btnCustElev.y+26);
  tft.print(elevatorPaused ? "(paused)" : "(running)");

  // Sort status row (small, below buttons)
  tft.setTextSize(1);
  if (colorSorterReady) {
    tft.setTextColor(colorSortEnabled ? ILI9341_CYAN : ILI9341_YELLOW, ILI9341_BLACK);
    tft.setCursor(6, 308);
    char buf[36];
    snprintf(buf, sizeof(buf), "Sort:%s balls=%d last=%s",
      colorSortEnabled ? "ON " : "OFF", sortBallCount, lastSortedColor.c_str());
    tft.print(buf);
  } else {
    tft.setTextColor(ILI9341_DARKGREY, ILI9341_BLACK);
    tft.setCursor(6, 308); tft.print("Sort: no sensor");
  }

  // Bottom status bar
  tft.fillRect(0, 290, TFT_WIDTH, 18, ILI9341_BLACK);
  tft.setTextColor(displayMessageColor, ILI9341_BLACK);
  tft.setCursor(6, 291);
  String m = displayMessage;
  if (m.length() > 36) m = m.substring(0, 33) + "...";
  tft.print(m);
}

void drawTouchUI()      { drawMainMenu(); }
void drawSampleScreen() {}


// =====================================================
// TOUCH HANDLERS
// =====================================================
void handleMainMenuTouch(int x, int y) {
  if (pointInsideButton(x, y, btnMainSample)) {
    tft.fillRect(30, 160, 180, 24, ILI9341_DARKGREY);
    tft.setTextColor(ILI9341_YELLOW, ILI9341_DARKGREY);
    tft.setTextSize(1); tft.setCursor(45, 170);
    tft.print("Sample mode coming soon!");
    delay(1500); drawMainMenu(); return;
  }
  if (pointInsideButton(x, y, btnMainCustom)) {
    drawCustomScreen(); return;
  }
}

void handleCustomScreenTouch(int x, int y) {
  if (pointInsideButton(x, y, btnCustBack))  { drawMainMenu(); return; }
  if (pointInsideButton(x, y, btnCustStart)) {
    if (machineBusy) { displaySetMessage("Machine busy!", ILI9341_RED); return; }
    displaySetMessage("Starting job...", ILI9341_YELLOW);
    runUploadedAuto();
    return;
  }
  if (pointInsideButton(x, y, btnCustHome)) {
    HopperSerial.println("HOME");
    displaySetMessage("HOME sent", ILI9341_GREEN); return;
  }
  if (pointInsideButton(x, y, btnCustStop)) {
    HopperSerial.println("STOP");
    machineBusy      = false;
    pendingJobRun    = false;
    dumperTrigger();
    displaySetMessage("STOP + Dumper triggered", ILI9341_RED);
    return;
  }
  if (pointInsideButton(x, y, btnCustElev)) {
    elevatorPaused = !elevatorPaused;
    HopperSerial.println(elevatorPaused ? "ELEVATOR_PAUSE" : "ELEVATOR_RESUME");
    displaySetMessage(elevatorPaused ? "Elevator PAUSED" : "Elevator RESUMED", 0x07FF);
    // Redraw just the elevator button to update label without full redraw
    uint16_t elevColor = elevatorPaused ? ILI9341_ORANGE : 0x07FF;
    tft.fillRoundRect(btnCustElev.x, btnCustElev.y, btnCustElev.w, btnCustElev.h, 8, elevColor);
    tft.drawRoundRect(btnCustElev.x, btnCustElev.y, btnCustElev.w, btnCustElev.h, 8, ILI9341_WHITE);
    tft.setTextColor(ILI9341_WHITE, elevColor); tft.setTextSize(1);
    tft.setCursor(btnCustElev.x+16, btnCustElev.y+12);
    tft.print(elevatorPaused ? "ELEV RESUME" : "ELEV PAUSE ");
    tft.setCursor(btnCustElev.x+22, btnCustElev.y+26);
    tft.print(elevatorPaused ? "(paused) " : "(running)");
    return;
  }
}

void touchDisplayUpdate() {
  int x, y;
  if (!getTouchPoint(x, y)) return;
  switch (currentScreen) {
    case SCREEN_MAIN:   handleMainMenuTouch(x, y);    break;
    case SCREEN_CUSTOM: handleCustomScreenTouch(x, y); break;
    case SCREEN_SAMPLE: break;
  }
}


// =====================================================
// TOUCH DISPLAY SETUP
// =====================================================
void setupTouchDisplay() {
  Serial.println("[TFT] Starting...");
  pinMode(TFT_CS_PIN,   OUTPUT); digitalWrite(TFT_CS_PIN,   HIGH);
  pinMode(TOUCH_CS_PIN, OUTPUT); digitalWrite(TOUCH_CS_PIN, HIGH);
  pinMode(SD_CS_PIN,    OUTPUT); digitalWrite(SD_CS_PIN,    HIGH);
  pinMode(TFT_RST_PIN,  OUTPUT);

  sharedBus.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN);

  digitalWrite(TFT_RST_PIN, LOW);  delay(100);
  digitalWrite(TFT_RST_PIN, HIGH); delay(200);
  tft.begin(40000000);
  tft.setRotation(0);
  tft.fillScreen(ILI9341_BLACK);
  Serial.println("[TFT] ILI9341 init OK.");

  bool touchOK = touch.begin(sharedBus);
  Serial.printf("[TOUCH] begin=%s\n", touchOK ? "OK" : "FAILED");
  touch.setRotation(0);

  displayReady = true;
  tft.fillScreen(ILI9341_NAVY);
  tft.setTextColor(ILI9341_WHITE, ILI9341_NAVY);
  tft.setTextSize(3); tft.setCursor(18, 120); tft.print("PixArt Pro");
  tft.setTextSize(1); tft.setTextColor(ILI9341_CYAN, ILI9341_NAVY);
  tft.setCursor(55, 168); tft.print("Starting up...");
  delay(1500);
  Serial.println("[TFT] Ready.");
}


// =====================================================
// WEB SERVER
// =====================================================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <title>PixArt Pro - Custom</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body{font-family:Arial;background:#0f172a;margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;color:#f1f5f9}
    .card{background:#1e293b;padding:28px;border-radius:16px;box-shadow:0 8px 32px rgba(0,0,0,.4);width:90%;max-width:460px;text-align:center}
    h1{margin-top:0;color:#38bdf8}
    .badge{background:#0ea5e9;color:#fff;padding:4px 14px;border-radius:20px;font-size:13px;display:inline-block;margin-bottom:18px}
    .box{border:2px dashed #334155;border-radius:12px;padding:20px;margin-bottom:16px;background:#0f172a}
    input[type=file]{width:100%;color:#94a3b8}
    input[type=submit],button{background:#2563eb;color:white;border:none;padding:12px 16px;border-radius:8px;width:100%;font-weight:bold;cursor:pointer;font-size:15px;margin-top:8px}
    input[type=submit]:hover,button:hover{opacity:0.85}
    .stop{background:#dc2626}.home{background:#059669}.status{background:#475569}.sort{background:#0e7490}
    #msg{margin-top:15px;min-height:20px;font-size:14px;padding:8px;border-radius:8px}
    .ok{background:#064e3b;color:#34d399}.err{background:#450a0a;color:#f87171}.info{background:#1e3a5f;color:#93c5fd}
    .small{font-size:12px;color:#64748b;margin-top:14px}
  </style>
</head>
<body>
  <div class="card">
    <h1>PixArt Pro</h1>
    <div class="badge">Custom Mode</div>
    <form id="uploadForm" action="/upload" method="POST" enctype="multipart/form-data">
      <div class="box">
        <p style="color:#94a3b8;margin:0 0 12px 0">Select a 32x32 24-bit BMP file</p>
        <input type="file" id="fileInput" name="image" accept=".bmp">
      </div>
      <input type="submit" value="Upload BMP & Start Job">
    </form>
    <button class="home"   onclick="sendCmd('home')">Home Hopper</button>
    <button class="stop"   onclick="sendCmd('stop')">STOP Hopper</button>
    <button class="sort"   onclick="sendCmd('sorttoggle')">Toggle Sorter</button>
    <button class="status" onclick="sendCmd('status')">Status</button>
    <div class="small">Use 32x32, 24-bit, uncompressed BMP only.</div>
    <div id="msg"></div>
  </div>
  <script>
    const msg=document.getElementById('msg');
    function setMsg(t,cls){msg.innerHTML=t;msg.className=cls;}
    document.getElementById('uploadForm').addEventListener('submit',function(e){
      e.preventDefault();
      const f=document.getElementById('fileInput');
      if(!f.files.length){setMsg('Please select a BMP file first.','err');return;}
      const xhr=new XMLHttpRequest();
      xhr.open('POST','/upload',true);
      setMsg('Uploading...','info');
      xhr.onload=function(){setMsg(xhr.responseText,xhr.status===200?'ok':'err');};
      xhr.onerror=function(){setMsg('Upload failed. Check connection.','err');};
      xhr.send(new FormData(this));
    });
    function sendCmd(cmd){
      fetch('/'+cmd).then(r=>r.text()).then(t=>{setMsg(t,'ok');}).catch(()=>setMsg('Failed','err'));
    }
  </script>
</body>
</html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", index_html); }

void handleUploadFile() {
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    uploadReadyToProcess = false; uploadedBmpInRam = false;
    uploadedBmpSavedToSD = false; uploadTooLarge   = false;
    uploadedBmpRamSize   = 0;
    if (sdReady) {
      if (SD.exists(UPLOADED_IMAGE_PATH)) SD.remove(UPLOADED_IMAGE_PATH);
      uploadFile = SD.open(UPLOADED_IMAGE_PATH, FILE_WRITE);
    }
    Serial.println("[WEB] Upload started.");
  }
  else if (upload.status == UPLOAD_FILE_WRITE) {
    handleHopperSerial();
    if (!uploadTooLarge) {
      if (uploadedBmpRamSize + upload.currentSize <= MAX_UPLOAD_BMP_BYTES) {
        memcpy(uploadedBmpRam + uploadedBmpRamSize, upload.buf, upload.currentSize);
        uploadedBmpRamSize += upload.currentSize;
      } else { uploadTooLarge = true; uploadedBmpRamSize = 0; }
    }
    if (uploadFile) uploadFile.write(upload.buf, upload.currentSize);
  }
  else if (upload.status == UPLOAD_FILE_END) {
    if (uploadFile) { uploadFile.close(); uploadedBmpSavedToSD = true; }
    if (!uploadTooLarge && uploadedBmpRamSize > 0) uploadedBmpInRam = true;
    uploadReadyToProcess = uploadedBmpInRam || uploadedBmpSavedToSD;
    Serial.printf("[WEB] Upload done. %lu bytes\n", upload.totalSize);
    if (currentScreen == SCREEN_CUSTOM) {
      displaySetMessage("BMP received! Processing...", ILI9341_YELLOW);
    }
  }
  else if (upload.status == UPLOAD_FILE_ABORTED) {
    if (uploadFile) uploadFile.close();
    uploadReadyToProcess = false; uploadedBmpInRam = false;
    uploadedBmpSavedToSD = false; uploadedBmpRamSize = 0;
  }
}

bool pendingJobRun = false;

void handleUploadPost() {
  if (!uploadReadyToProcess) {
    server.send(uploadTooLarge ? 413 : 400, "text/plain",
      uploadTooLarge ? "File too large. Use 32x32 24-bit BMP." : "No file received.");
    return;
  }
  if (machineBusy) {
    server.send(409, "text/plain", "Machine busy. Wait and try again.");
    return;
  }
  uploadReadyToProcess = false;
  pendingJobRun = true;
  server.send(200, "text/plain", "Upload successful! Image creating...");
  Serial.println("[WEB] 200 sent. Job queued.");
}

void handleStop() {
  HopperSerial.println("STOP"); machineBusy = false;
  server.send(200, "text/plain", "STOP sent to hopper.");
}
void handleHome() {
  HopperSerial.println("HOME");
  server.send(200, "text/plain", "HOME sent to hopper.");
}
void handleSortToggle() {
  if (!colorSorterReady) {
    server.send(503, "text/plain", "Sorter not available (no sensor found).");
    return;
  }
  colorSortEnabled = !colorSortEnabled;
  if (!colorSortEnabled) {
    // Safe state: ensure solenoid is off when pausing
    digitalWrite(SORT_SOLENOID_PIN, HIGH);  // solenoid off when pausing
    sortState = SORT_IDLE;
  }
  String reply = "Color sorter ";
  reply += colorSortEnabled ? "ENABLED." : "DISABLED.";
  server.send(200, "text/plain", reply);
  Serial.println("[SORT] " + reply);
}
void handleStatus() {
  String msg = "PixArt Pro v41\n";
  msg += "IP: "      + WiFi.localIP().toString()     + "\n";
  msg += "SD: "      + String(sdReady ? "YES" : "NO") + "\n";
  msg += "Busy: "    + String(machineBusy ? "YES" : "NO") + "\n";
  msg += "RAM BMP: " + String(uploadedBmpInRam ? "YES" : "NO")
                     + " (" + String(uploadedBmpRamSize) + " bytes)\n";
  msg += "Sort: "    + String(colorSorterReady ?
           (colorSortEnabled ? "RUNNING" : "PAUSED") : "NO SENSOR") + "\n";
  msg += "Balls sorted: " + String(sortBallCount) + "\n";
  msg += "Last color: "   + lastSortedColor;
  server.send(200, "text/plain", msg);
}

void setupServer() {
  server.on("/",           HTTP_GET,  handleRoot);
  server.on("/upload",     HTTP_POST, handleUploadPost, handleUploadFile);
  server.on("/stop",       HTTP_GET,  handleStop);
  server.on("/home",       HTTP_GET,  handleHome);
  server.on("/sorttoggle", HTTP_GET,  handleSortToggle);
  server.on("/status",     HTTP_GET,  handleStatus);
  server.begin();
  Serial.println("[WEB] Server started.");
}


// =====================================================
// WIFI
// =====================================================
void setupWiFi() {
  Serial.println("[WIFI] Connecting...");
  WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.begin(ssid, password);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    handleHopperSerial(); delay(500); Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] Connected. IP: "); Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WIFI] Failed to connect.");
  }
}


// =====================================================
// SETUP
// =====================================================
void setup() {
  // Lock dumper servo FIRST — before anything else
  dumperPinLockZero();

  Serial.begin(115200);
  delay(500);
  Serial.println("=================================================");
  Serial.println("MAIN ESP32-S3 — PixArt Pro v41 (merged sorter)");
  Serial.println("=================================================");

  pinMode(TFT_CS_PIN,   OUTPUT); digitalWrite(TFT_CS_PIN,   HIGH);
  pinMode(SD_CS_PIN,    OUTPUT); digitalWrite(SD_CS_PIN,    HIGH);
  pinMode(TOUCH_CS_PIN, OUTPUT); digitalWrite(TOUCH_CS_PIN, HIGH);

  HopperSerial.begin(115200, SERIAL_8N1, UART_RX_FROM_HOPPER, UART_TX_TO_HOPPER);
  HopperSerial.println("PING");

  setupTouchDisplay();
  sdReady = setupSDCard();
  setupWiFi();

  if (WiFi.status() == WL_CONNECTED) {
    setupServer();
    Serial.println();
    Serial.println("=================================================");
    Serial.println("  WEBSERVER READY");
    Serial.printf( "  http://%s/\n", WiFi.localIP().toString().c_str());
    Serial.println("=================================================");
  }

  // Color sorter init — after all power rails stable
  colorSorterReady = initColorSorter();

  // Dumper servo final handoff — last of all
  dumperSetup();

  drawMainMenu();
  Serial.println("[MAIN] Ready.");
}


// =====================================================
// LOOP
// =====================================================
void loop() {
  dumperUpdate();
  handleHopperSerial();
  touchDisplayUpdate();
  colorSortUpdate();   // non-blocking; returns in microseconds

  if (WiFi.status() == WL_CONNECTED) server.handleClient();

  if (pendingJobRun && !machineBusy) {
    pendingJobRun = false;
    Serial.println("[MAIN] Starting queued upload job...");
    bool ok = runUploadedAuto();
    Serial.printf("[MAIN] Job %s\n", ok ? "started!" : "FAILED");
    if (currentScreen == SCREEN_CUSTOM) {
      tft.fillRect(0, 290, TFT_WIDTH, 18, ILI9341_BLACK);
      tft.setTextColor(ok ? ILI9341_GREEN : ILI9341_RED, ILI9341_BLACK);
      tft.setTextSize(1); tft.setCursor(6, 291);
      tft.print(ok ? "Job started!" : "BMP failed - check format");
    }
  }

  // Refresh sort status line on CUSTOM screen every 2 s (low-cost redraw)
  static unsigned long lastSortRedraw = 0;
  if (currentScreen == SCREEN_CUSTOM && millis() - lastSortRedraw > 2000) {
    lastSortRedraw = millis();
    if (colorSorterReady) {
      tft.fillRect(0, 305, TFT_WIDTH, 15, ILI9341_BLACK);
      tft.setTextSize(1);
      tft.setTextColor(colorSortEnabled ? ILI9341_CYAN : ILI9341_YELLOW, ILI9341_BLACK);
      tft.setCursor(6, 308);
      char buf[38];
      snprintf(buf, sizeof(buf), "Sort:%s balls=%d last=%s",
        colorSortEnabled ? "ON " : "OFF", sortBallCount, lastSortedColor.c_str());
      tft.print(buf);
    }
  }

  // WiFi reconnection attempt every 30 s
  static unsigned long lastWifiCheck = 0;
  if (millis() - lastWifiCheck > 30000) {
    lastWifiCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WIFI] Reconnecting...");
      WiFi.disconnect();
      WiFi.begin(ssid, password);
    } else {
      Serial.printf("[WIFI] IP: http://%s/\n", WiFi.localIP().toString().c_str());
    }
  }

  delay(1);
}