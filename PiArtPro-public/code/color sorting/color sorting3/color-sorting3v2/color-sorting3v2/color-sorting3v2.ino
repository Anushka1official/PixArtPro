// =========================================================
// ESP32-S3 6-Color Sorting Mechanism Control
// Integrates TCS34725 Color Sensor with Servo Motor Control
// =========================================================

#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include <ESP32Servo.h> // REQUIRED: Ensure you have the 'ESP32Servo' library installed

// --- SENSOR PINS ---
#define SDA_PIN 4
#define SCL_PIN 5
#define SENSOR_LED_PIN 1

// --- ACTUATOR PINS ---
#define SERVO_PIN 6       // Pin for the sorting gate servo motor
#define SOLENOID_PIN 7    // Pin for the solenoid/pusher

// --- SERVO CONFIGURATION (CRITICAL: CALIBRATE THESE ANGLES) ---
// You MUST physically measure and set a unique angle for each of your 6 bins.
// These are generic examples (0, 30, 60, 90, 120, 150) that may not work.
#define RED_ANGLE 0        
#define YELLOW_ANGLE 13    
#define GREEN_ANGLE 29
#define BLUE_ANGLE 45
#define WHITE_ANGLE 59
#define BLACK_ANGLE 74
#define UNKNOWN_ANGLE 0  // Angle for the UNKNOWN/Fallback bin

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
  { "red",     134,  75,  44 },
  { "yellow",  134,  84,  36 },
  { "green",    96, 104,  54 },
  { "blue",    100,  97,  57 },
  { "white",   116,  86,  51 },
  { "black",   103,  97,  53 }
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
Servo sortingServo; // Create the servo object


// --- FUNCTION PROTOTYPES ---
String getApproxColorName(int r, int g, int b);
void triggerSolenoid();
void triggerSolenoidOff();
void setServoAngleForColor(String colorName);


void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("Starting 6-Color Sorter Controller...");

    // Initialize I2C
    Wire.begin(SDA_PIN, SCL_PIN);

    // Setup LED, Solenoid, and Servo pins
    pinMode(SENSOR_LED_PIN, OUTPUT);
    digitalWrite(SENSOR_LED_PIN, HIGH); // Continuous light for reading

    pinMode(SOLENOID_PIN, OUTPUT);
    digitalWrite(SOLENOID_PIN, LOW);    // Ensure solenoid is off

    // Initialize and attach servo
    sortingServo.setPeriodHertz(50);      // Standard 50Hz for servo
    // Attach servo to pin 13 with standard pulse width limits
    sortingServo.attach(SERVO_PIN, 500, 2400); 

    // Move servo to a safe starting position
    sortingServo.write(UNKNOWN_ANGLE);
    delay(1000);

    // Initialize color sensor
    if (!colorSensor.begin()) {
        Serial.println("No TCS34725 found. Check wiring!");
        while (1) delay(1000);
    }

    Serial.println("TCS34725 initialized successfully.");
    Serial.println("System Ready. Waiting for ball.");
}


void loop() {
  uint16_t r, g, b, c;

  // Read color sensor raw data
  colorSensor.getRawData(&r, &g, &b, &c);

  
 // 2. === BALL PRESENCE CHECK ===
  if (c < BALL_PRESENCE_THRESHOLD) {
    void triggerSolenoidOff();
         
  }else{
    
  // 3. === BALL IS PRESENT! ===
  // Normalize RGB values
  float sum = r + g + b;
  if (sum == 0) sum = 1;
  int red = (int)(255.0 * (r / sum));
  int green = (int)(255.0 * (g / sum));
  int blue = (int)(255.0 * (b / sum));

  // Detect color name
  String colorName = getApproxColorName(red, green, blue);

  
  Serial.print("Detected color: ");
  Serial.println(colorName);

// 3. ACTUATOR CONTROL (Sorting) - This must happen BEFORE the solenoid push
    setServoAngleForColor(colorName);

  // 4. BALL PUSH (Solenoid)
    triggerSolenoid();

  // Optional: also print clear channel (brightness)
  Serial.print("Clear (C): ");
  Serial.println(c);

  Serial.println("--------------------------");

  }
  delay(1000);
}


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
  
  };



  // Crucial delay: Give the mechanical servo time to reach the position
  delay(500);
}

/**3
 * Briefly activates the solenoid to push the ball.
 */
void triggerSolenoid() {
    Serial.println("Triggering solenoid/pusher...");
    digitalWrite(SOLENOID_PIN, HIGH);
    // Short pulse to push the ball
    delay(1000); 
    digitalWrite(SOLENOID_PIN, LOW);
}

void triggerSolenoidOff() {
    Serial.println("Triggering solenoid/pusher...");
    digitalWrite(SOLENOID_PIN, LOW);
}