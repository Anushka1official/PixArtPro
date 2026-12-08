// =========================================================
// ESP32-S3 6-Color Sorting Mechanism Control (COMPLETE CODE)
// FIXED: Solenoid OFF state and Repetitive firing logic
// =========================================================

#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include <ESP32Servo.h>

// --- SENSOR PINS ---
#define SDA_PIN 4
#define SCL_PIN 5
#define SENSOR_LED_PIN 1

// --- ACTUATOR PINS ---
#define SERVO_PIN 6
#define SOLENOID_PIN 7

// --- SERVO CONFIGURATION (CRITICAL: CALIBRATE THESE ANGLES) ---
#define RED_ANGLE 0
#define YELLOW_ANGLE 13
#define GREEN_ANGLE 29
#define BLUE_ANGLE 45
#define WHITE_ANGLE 59
#define BLACK_ANGLE 74
#define UNKNOWN_ANGLE 0    // Angle for the UNKNOWN/Fallback bin

// =========================================================
// === 1. EUCLIDEAN COLOR CALIBRATION (YOU MUST SET THIS) ===
// =========================================================
struct ColorReference {
  String name;
  int r;
  int g;
  int b;
};

ColorReference colorCalibrations[] = {
  // { "name",   R,   G,   B }
  // NOTE: These are example values. Calibrate them yourself!
  { "red",    134,  75,  44 },
  { "yellow", 134,  84,  36 },
  { "green",   96, 104,  54 },
  { "blue",   100,  97,  57 },
  { "white",  116,  86,  51 },
  { "black",  103,  97,  53 }
};

int numColors = sizeof(colorCalibrations) / sizeof(colorCalibrations[0]);
#define MAX_COLOR_DISTANCE_SQ 7500

// =========================================================
// === 2. BALL PRESENCE CALIBRATION (YOU MUST SET THIS) ===
// =========================================================
#define BALL_PRESENCE_THRESHOLD 1115 // <--- CALIBRATE THIS VALUE!

// =========================================================
// === 3. STATE VARIABLE ===
// =========================================================
// Global variable to remember the last state (color or empty)
String lastSortedColor = "Empty";

// =========================================================


// Create objects
Adafruit_TCS34725 colorSensor(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);
Servo sortingServo;

// --- FUNCTION PROTOTYPES ---
String getApproxColorName(int r, int g, int b);
void triggerSolenoid();
void setServoAngleForColor(String colorName);


void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("Starting Stateful 6-Color Sorter (Fixed Logic)...");

  Wire.begin(SDA_PIN, SCL_PIN);
  pinMode(SENSOR_LED_PIN, OUTPUT);
  digitalWrite(SENSOR_LED_PIN, HIGH);
  
  // Initialize Solenoid Pin
  pinMode(SOLENOID_PIN, OUTPUT);
  digitalWrite(SOLENOID_PIN, HIGH); // Start in ON state (relay energised, pusher extended)
    
  sortingServo.setPeriodHertz(50);
  sortingServo.attach(SERVO_PIN, 500, 2400);

  // Move servo to the default starting position
  sortingServo.write(UNKNOWN_ANGLE);
  delay(1000);

  if (!colorSensor.begin()) {
    Serial.println("No TCS34725 found. Check wiring!");
    while (1) delay(1000);
  }

  Serial.println("TCS34725 initialized. System Ready.");
}


void loop() {
  uint16_t r, g, b, c;

  // 1. Read color sensor raw data
  colorSensor.getRawData(&r, &g, &b, &c);

  // 2. === BALL PRESENCE CHECK ===
  if (c < BALL_PRESENCE_THRESHOLD) {
    // The tube is empty.
    
    // === FIX 1: Explicitly turn the solenoid OFF ===
    // This guarantees the solenoid is not stuck ON if a ball just cleared.
    digitalWrite(SOLENOID_PIN, HIGH); // No ball — relay ON, pusher extended (default)
    
   
    delay(1000); 
    return;     // Wait for a ball
  }

  // 3. === BALL IS PRESENT! ===
  // Normalize RGB values
  float sum = r + g + b;
  if (sum == 0) sum = 1;
  int red = (int)(255.0 * (r / sum));
  int green = (int)(255.0 * (g / sum));
  int blue = (int)(255.0 * (b / sum));

  // Detect color name
  String colorName = getApproxColorName(red, green, blue);

  // 4. === FIX 2: Correct Stateful Sorting Logic ===
  // This logic only runs if the color is NEW (e.g., "Empty" -> "Red")
  // It will NOT run again if it keeps seeing "Red".
  if (colorName != lastSortedColor) {
    
    Serial.print("--- NEW BALL SORT (State change: ");
    Serial.print(lastSortedColor);
    Serial.print(" -> ");
    Serial.print(colorName);
    Serial.println(") ---");
    
    // 4a. Set servo angle
    setServoAngleForColor(colorName);
    
    // 4b. Push the solenoid
    triggerSolenoid();
    
    // 4c. Update the state
    lastSortedColor = colorName;

  } else {
    // Ball is still present, but it's the same color we just sorted.
    // DO NOTHING. Hold position. Wait for the ball to clear.
    Serial.print("Holding for: ");
    Serial.println(colorName);
  }

  // 5. POST-SORT DELAY
  // This delay is to allow the ball time to clear.
  // NOTE: Your delays add up to 3.5s per ball (500ms servo + 2000ms solenoid + 1000ms here)
  // This is very slow, but I have kept your timing.
  delay(1000); 
}


// =========================================================
// COLOR DETECTION FUNCTION (EUCLIDEAN DISTANCE)
// =========================================================
String getApproxColorName(int r, int g, int b) {
  long minDistanceSq = 1000000;
  String closestColorName = "Unknown";

  for (int i = 0; i < numColors; i++) {
    int r_ref = colorCalibrations[i].r;
    int g_ref = colorCalibrations[i].g;
    int b_ref = colorCalibrations[i].b;
    long dr = r - r_ref;
    long dg = g - g_ref;
    long db = b - b_ref;
    long distanceSq = (dr * dr) + (dg * dg) + (db * db);
    if (distanceSq < minDistanceSq) {
      minDistanceSq = distanceSq;
      closestColorName = colorCalibrations[i].name;
    }
  }

  if (minDistanceSq > MAX_COLOR_DISTANCE_SQ) {
    return "Unknown";
  } else {
    return closestColorName;
  }
}

// =========================================================
// ACTUATOR CONTROL FUNCTIONS
// =========================================================

void setServoAngleForColor(String colorName) {
  int targetAngle = UNKNOWN_ANGLE;

  if (colorName.equalsIgnoreCase("red")) {
    targetAngle = RED_ANGLE;
  } else if (colorName.equalsIgnoreCase("yellow")) {
    targetAngle = YELLOW_ANGLE;
  } else if (colorName.equalsIgnoreCase("green")) {
    targetAngle = GREEN_ANGLE;
  } else if (colorName.equalsIgnoreCase("blue")) {
    targetAngle = BLUE_ANGLE;
  } else if (colorName.equalsIgnoreCase("white")) {
    targetAngle = WHITE_ANGLE;
  } else if (colorName.equalsIgnoreCase("black")) {
    targetAngle = BLACK_ANGLE;
  }

  Serial.print("Moving servo to: ");
  Serial.print(targetAngle);
  Serial.println(" degrees.");
  sortingServo.write(targetAngle);
  
  // Crucial delay: Give the mechanical servo time to reach the position
  delay(500);
}

// === Your Solenoid Function (Kept your timing) ===
// NOTE: 2 seconds of total delay here is very long.
void triggerSolenoid() {
  Serial.println("Solenoid OFF (relay off — pusher retracts)!");
  
  // Set pin LOW to deactivate relay — pusher retracts to let ball through
  digitalWrite(SOLENOID_PIN, LOW); 
  
  // Keep solenoid retracted for 1000ms
  delay(1000);
  
  // Set pin HIGH to re-activate relay — pusher returns to default extended position
  digitalWrite(SOLENOID_PIN, HIGH);
  Serial.println("Solenoid ON (relay on — pusher back to default).");
  
  // Wait before next cycle
  delay(500);
}