#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <XPT2046_Touchscreen.h>

// SPI pins
#define SPI_SCK_PIN   12
#define SPI_MOSI_PIN  11
#define SPI_MISO_PIN  13

// TFT pins
#define TFT_CS_PIN    5
#define TFT_DC_PIN    6
#define TFT_RST_PIN   7

// Touch CS
#define TOUCH_CS_PIN  4

#define SCREEN_W 240
#define SCREEN_H 320

Adafruit_ILI9341 tft(TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN);
XPT2046_Touchscreen touch(TOUCH_CS_PIN);

// Touch calibration
#define TOUCH_MIN_X  250
#define TOUCH_MAX_X  3900
#define TOUCH_MIN_Y  250
#define TOUCH_MAX_Y  3900

bool INVERT_X = true;
bool INVERT_Y = true;

// Increase this if still auto touching
int TOUCH_PRESSURE_MIN = 1200;

// Touch state
bool touchLocked = false;
unsigned long lastTouchTime = 0;

String inputText = "";

struct Btn {
  int x;
  int y;
  int w;
  int h;
  String label;
  uint16_t color;
};

Btn btnNew  = {10, 70, 65, 35, "New",  ILI9341_RED};
Btn btnDel  = {165, 70, 65, 35, "Del",  ILI9341_DARKGREY};
Btn btnSend = {165, 115, 65, 45, "Send", ILI9341_GREEN};

Btn keys[] = {
  {90, 70, 55, 45, "1", ILI9341_BLUE},
  {90, 125, 55, 45, "2", ILI9341_BLUE},
  {165, 170, 55, 45, "3", ILI9341_BLUE},

  {35, 115, 55, 45, "4", ILI9341_BLUE},
  {90, 180, 55, 45, "5", ILI9341_BLUE},
  {145, 230, 55, 45, "6", ILI9341_BLUE},

  {35, 180, 55, 45, "7", ILI9341_BLUE},
  {90, 235, 55, 45, "8", ILI9341_BLUE},
  {145, 275, 55, 38, "9", ILI9341_BLUE},

  {35, 235, 55, 45, "*", ILI9341_BLUE},
  {90, 285, 55, 30, "0", ILI9341_BLUE},
  {35, 285, 55, 30, "#", ILI9341_BLUE}
};

const int keyCount = sizeof(keys) / sizeof(keys[0]);

void drawButton(Btn b) {
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 8, b.color);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 8, ILI9341_WHITE);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);

  int textX = b.x + 10;
  int textY = b.y + (b.h / 2) - 8;

  if (b.label.length() == 1) {
    textX = b.x + (b.w / 2) - 6;
  }

  tft.setCursor(textX, textY);
  tft.print(b.label);
}

bool insideButton(int x, int y, Btn b) {
  return x >= b.x && x <= b.x + b.w &&
         y >= b.y && y <= b.y + b.h;
}

void drawInputBox() {
  tft.fillRoundRect(10, 10, 220, 45, 8, ILI9341_BLACK);
  tft.drawRoundRect(10, 10, 220, 45, 8, ILI9341_WHITE);

  tft.setTextSize(2);
  tft.setCursor(20, 24);

  if (inputText.length() == 0) {
    tft.setTextColor(ILI9341_DARKGREY);
    tft.print("Enter number");
  } else {
    tft.setTextColor(ILI9341_CYAN);

    String showText = inputText;
    if (showText.length() > 14) {
      showText = showText.substring(showText.length() - 14);
    }

    tft.print(showText);
  }
}

void drawGUI() {
  tft.fillScreen(ILI9341_BLACK);

  tft.fillRoundRect(5, 5, 230, 310, 10, ILI9341_LIGHTGREY);
  tft.drawRoundRect(5, 5, 230, 310, 10, ILI9341_WHITE);

  drawInputBox();

  drawButton(btnNew);
  drawButton(btnDel);
  drawButton(btnSend);

  for (int i = 0; i < keyCount; i++) {
    drawButton(keys[i]);
  }
}

bool readStableTouch(int &x, int &y, int &pressure) {
  // If locked, wait until finger is released
  if (touchLocked) {
    if (!touch.touched()) {
      touchLocked = false;
      delay(80);
    }
    return false;
  }

  if (!touch.touched()) {
    return false;
  }

  delay(25);

  if (!touch.touched()) {
    return false;
  }

  TS_Point p1 = touch.getPoint();
  delay(10);
  TS_Point p2 = touch.getPoint();
  delay(10);
  TS_Point p3 = touch.getPoint();

  int rawX = (p1.x + p2.x + p3.x) / 3;
  int rawY = (p1.y + p2.y + p3.y) / 3;
  pressure = (p1.z + p2.z + p3.z) / 3;

  Serial.print("RAW X: ");
  Serial.print(rawX);
  Serial.print(" RAW Y: ");
  Serial.print(rawY);
  Serial.print(" P: ");
  Serial.println(pressure);

  // Reject weak/noise touches
  if (pressure < TOUCH_PRESSURE_MIN) {
    return false;
  }

  // Reject unstable noise
  if (abs(p1.x - p3.x) > 180 || abs(p1.y - p3.y) > 180) {
    return false;
  }

  // Reject invalid raw values
  if (rawX < 150 || rawX > 3950 || rawY < 150 || rawY > 3950) {
    return false;
  }

  int mappedX = map(rawX, TOUCH_MIN_X, TOUCH_MAX_X, 0, SCREEN_W);
  int mappedY = map(rawY, TOUCH_MIN_Y, TOUCH_MAX_Y, 0, SCREEN_H);

  if (INVERT_X) mappedX = SCREEN_W - mappedX;
  if (INVERT_Y) mappedY = SCREEN_H - mappedY;

  x = constrain(mappedX, 0, SCREEN_W - 1);
  y = constrain(mappedY, 0, SCREEN_H - 1);

  touchLocked = true;
  lastTouchTime = millis();

  return true;
}

void handleTouch(int x, int y) {
  if (insideButton(x, y, btnNew)) {
    inputText = "";
    drawInputBox();
    Serial.println("NEW pressed");
    return;
  }

  if (insideButton(x, y, btnDel)) {
    if (inputText.length() > 0) {
      inputText.remove(inputText.length() - 1);
    }
    drawInputBox();
    Serial.println("DEL pressed");
    return;
  }

  if (insideButton(x, y, btnSend)) {
    Serial.print("SEND value = ");
    Serial.println(inputText);

    tft.fillRoundRect(20, 55, 200, 20, 5, ILI9341_BLACK);
    tft.setTextColor(ILI9341_GREEN);
    tft.setTextSize(1);
    tft.setCursor(35, 61);
    tft.print("Sent: ");
    tft.print(inputText);
    return;
  }

  for (int i = 0; i < keyCount; i++) {
    if (insideButton(x, y, keys[i])) {
      inputText += keys[i].label;
      drawInputBox();

      Serial.print("Key pressed: ");
      Serial.println(keys[i].label);
      return;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("ESP32-S3 Touch Keypad GUI with Noise Filter");

  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);

  pinMode(TFT_CS_PIN, OUTPUT);
  pinMode(TFT_DC_PIN, OUTPUT);
  pinMode(TFT_RST_PIN, OUTPUT);
  pinMode(TOUCH_CS_PIN, OUTPUT);

  digitalWrite(TFT_CS_PIN, HIGH);
  digitalWrite(TOUCH_CS_PIN, HIGH);

  digitalWrite(TFT_RST_PIN, LOW);
  delay(100);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(200);

  tft.begin();
  tft.setRotation(0);

  tft.fillScreen(ILI9341_RED);
  delay(200);
  tft.fillScreen(ILI9341_GREEN);
  delay(200);
  tft.fillScreen(ILI9341_BLUE);
  delay(200);

  if (touch.begin()) {
    Serial.println("Touch controller OK");
  } else {
    Serial.println("Touch controller FAIL");
  }

  touch.setRotation(0);

  drawGUI();
}

void loop() {
  int x, y, pressure;

  if (readStableTouch(x, y, pressure)) {
    Serial.print("VALID TOUCH X: ");
    Serial.print(x);
    Serial.print(" Y: ");
    Serial.println(y);

    handleTouch(x, y);
  }

  delay(30);
}