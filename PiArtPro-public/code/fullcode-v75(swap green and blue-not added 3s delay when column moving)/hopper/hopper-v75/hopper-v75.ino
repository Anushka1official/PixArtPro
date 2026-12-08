#include <Arduino.h>

// =====================================================
// HOPPER / DISTRIBUTION ESP32-S3 CODE - FINAL MECHANICAL CONTROLLER
// =====================================================
//
// Hopper ESP32 handles:
// 1. A4988 stepper distributor
// 2. 6 hopper motors using 2 x 74HC595 + L298N drivers
// 3. 6 hopper limit switches
// 4. Home switch
// 5. Dumper / ball release servo with physical push button
// 6. Elevator JGB520 motor - IR sensor controlled
//
// SPEED CONTROL:
//   GPIO21 --[ 220Ω ]--> Elevator L298N ENA/ENB
//   (Previously drove all 6 hopper-motor L298N ENA/ENB pins together —
//    those are now wired straight to VCC for fixed full speed, and this
//    pin was freed up to give the elevator its own PWM speed control.)
//
// Receives 32x32 color map from Main ESP32-S3 by UART.
//
// UART Commands:
//   PING              -> PONG_FROM_HOPPER
//   MAP_BEGIN         -> start receiving color map
//   ROW <n> <data>    -> receive one row of color map
//   MAP_END           -> map complete
//   MAP_ABORT         -> cancel map receive
//   START_JOB         -> start dispensing job
//   PAUSE_JOB         -> pause the running job (motors idle, job resumable)
//   RESUME_JOB        -> resume a paused job
//   HOME              -> home the distributor
//   STOP              -> stop all motors + elevator
//   ELEVATOR_START    -> restart elevator after STOP
//   DUMPER_RELEASE    -> trigger dumper release
//   SET_SPEED <0-255> -> set elevator speed
//   GET_SPEED         -> report current elevator speed
//   SHIFT_STATUS      -> print shift register state
//   ELEVATOR_STATUS   -> print elevator GPIO state
// =====================================================


// =====================================================
// 1. UART TO MAIN ESP32-S3
// =====================================================
HardwareSerial MainSerial(1);
const int UART_TX_TO_MAIN   = 40;
const int UART_RX_FROM_MAIN = 41;


// =====================================================
// 2. IMAGE MAP
// =====================================================
const int IMAGE_WIDTH  = 32;
const int IMAGE_HEIGHT = 32;
uint8_t colorMap[IMAGE_HEIGHT][IMAGE_WIDTH];

bool mapReceiving = false;
bool mapReady     = false;
bool jobRunning   = false;
bool jobPaused    = false;   // true while job is paused mid-run (touchscreen PAUSE/RESUME)


// =====================================================
// 3. A4988 STEPPER PINS
// =====================================================
const int STEP_PIN   = 42;
const int DIR_PIN    = 2;
const int ENABLE_PIN = 4;


// =====================================================
// 4. HOME SWITCH
// =====================================================
const int X_LIMIT_STOP  = 18;
const int HOME_PRESSED  = LOW;
const int HOME_RELEASED = HIGH;


// =====================================================
// 5. HOPPER LIMIT SWITCHES
// =====================================================
const int HOPPER_1_LIMIT_PIN = 15;
const int HOPPER_2_LIMIT_PIN = 16;
const int HOPPER_3_LIMIT_PIN = 17;
const int HOPPER_4_LIMIT_PIN = 11;
const int HOPPER_5_LIMIT_PIN = 12;
const int HOPPER_6_LIMIT_PIN = 13;

const int hopperLimitPins[6] = {
  HOPPER_1_LIMIT_PIN,
  HOPPER_2_LIMIT_PIN,
  HOPPER_3_LIMIT_PIN,
  HOPPER_4_LIMIT_PIN,
  HOPPER_5_LIMIT_PIN,
  HOPPER_6_LIMIT_PIN
};

const int HOPPER_LIMIT_PRESSED = HIGH;


// =====================================================
// 6. 74HC595 SHIFT REGISTER PINS
// =====================================================
// GPIO8  -> DATA  (DS)
// GPIO9  -> CLOCK (SHCP)
// GPIO10 -> LATCH (STCP)
//
// shiftOut order: IC#2 first (MSB byte bits15..8), then IC#1 (LSB byte bits7..0)
//
// IC#2: QA=bit8  QB=bit9  QC=bit10  QD=bit11  QE=bit12  QF=bit13  QG=bit14  QH=bit15
// IC#1: QA=bit0  QB=bit1  QC=bit2   QD=bit3   QE=bit4   QF=bit5   QG=bit6   QH=bit7
//
// Hopper motor wiring (each motor needs FWD + REV = 2 L298N inputs):
//
//   Hopper 1  FWD=in1  REV=in2   ->  IC#2 Q1(QB)=bit9   IC#2 Q2(QC)=bit10
//   Hopper 2  FWD=in3  REV=in4   ->  IC#2 Q3(QD)=bit11  IC#2 Q4(QE)=bit12
//   Hopper 3  FWD=in5  REV=in6   ->  IC#1 Q0(QA)=bit0   IC#1 Q1(QB)=bit1
//   Hopper 4  FWD=in7  REV=in8   ->  IC#1 Q2(QC)=bit2   IC#1 Q3(QD)=bit3
//   Hopper 5  FWD=in9  REV=in10  ->  IC#1 Q4(QE)=bit4   IC#1 Q5(QF)=bit5
//   Hopper 6  FWD=in11 REV=in12  ->  IC#1 Q6(QG)=bit6   IC#1 Q7(QH)=bit7
// =====================================================
const int SHIFT_DATA_PIN  = 8;
const int SHIFT_CLOCK_PIN = 9;
const int SHIFT_LATCH_PIN = 10;

uint16_t shiftState = 0;

// IC#2 outputs (bits 8-15)
const int H1_FWD = 9;   // IC#2 Q1 (QB) -> L298N in1
const int H1_REV = 10;  // IC#2 Q2 (QC) -> L298N in2
const int H2_FWD = 11;  // IC#2 Q3 (QD) -> L298N in3
const int H2_REV = 12;  // IC#2 Q4 (QE) -> L298N in4

// IC#1 outputs (bits 0-7)
const int H3_FWD = 0;   // IC#1 Q0 (QA) -> L298N in5
const int H3_REV = 1;   // IC#1 Q1 (QB) -> L298N in6
const int H4_FWD = 2;   // IC#1 Q2 (QC) -> L298N in7
const int H4_REV = 3;   // IC#1 Q3 (QD) -> L298N in8
const int H5_FWD = 4;   // IC#1 Q4 (QE) -> L298N in9
const int H5_REV = 5;   // IC#1 Q5 (QF) -> L298N in10
const int H6_FWD = 6;   // IC#1 Q6 (QG) -> L298N in11
const int H6_REV = 7;   // IC#1 Q7 (QH) -> L298N in12

const int hopperFwdBits[6] = { H1_FWD, H2_FWD, H3_FWD, H4_FWD, H5_FWD, H6_FWD };
const int hopperRevBits[6] = { H1_REV, H2_REV, H3_REV, H4_REV, H5_REV, H6_REV };


// =====================================================
// 6b. ELEVATOR PWM SPEED CONTROL
// =====================================================
// This GPIO used to drive all 6 hopper-motor L298N ENA/ENB pins together.
// That's been removed — hopper ENA/ENB are now wired straight to VCC for
// fixed full speed — and the freed pin is reused here for the elevator.
//
// Hardware:
//   GPIO21 --[ 220Ω ]--> Elevator L298N ENA/ENB  (remove VCC jumper)
//
// How it works:
//   ELEVATOR_IN1/IN2 pins control DIRECTION (fwd/brake)
//   GPIO21 PWM controls ENA/ENB              -> SPEED
//   The elevator only spins when BOTH are set.
//
// Speed range: 0 (stopped) to 255 (full speed)
// Default: 255 (full speed) — tune as needed
// =====================================================
const int ELEVATOR_EN_PIN     = 21;   // GPIO to elevator ENA/ENB via 220Ω
// PWM_CHANNEL removed - arduino-esp32 3.x uses pin number directly, not channel
const int PWM_FREQ            = 1000; // 1kHz - smooth for DC motors
const int PWM_RES_BITS        = 8;    // 8-bit = 0 to 255
int       globalElevatorSpeed = 135;  // default speed (tune as needed)


// =====================================================
// 7. ELEVATOR + IR SENSOR
// =====================================================
const int ELEVATOR_IN1_PIN = 5;
const int ELEVATOR_IN2_PIN = 6;
const int IR_SENSOR_PIN    = 14;

bool elevatorForceStopped = false;
bool elevatorRunning      = false;
unsigned long elevatorClearTimer  = 0;          // millis() when IR first cleared
const unsigned long ELEVATOR_CLEAR_TIMEOUT_MS = 10000;  // 10 s timeout after IR clears

void elevatorHWStart() {
  if (elevatorRunning) return;
  digitalWrite(ELEVATOR_IN1_PIN, HIGH);
  digitalWrite(ELEVATOR_IN2_PIN, LOW);
  ledcWrite(ELEVATOR_EN_PIN, globalElevatorSpeed);
  elevatorRunning = true;
  Serial.println("[ELEVATOR] START");
  MainSerial.println("ELEVATOR_RUNNING");
}

void elevatorHWStop() {
  if (!elevatorRunning) return;
  digitalWrite(ELEVATOR_IN1_PIN, LOW);
  digitalWrite(ELEVATOR_IN2_PIN, LOW);
  ledcWrite(ELEVATOR_EN_PIN, 0);
  elevatorRunning = false;
  Serial.println("[ELEVATOR] STOP");
  MainSerial.println("ELEVATOR_STOPPED");
}

// Apply speed to the elevator motor via its ENA/ENB PWM pin.
// speed: 0 = stopped, 255 = full speed
void applyElevatorSpeed(int speed) {
  globalElevatorSpeed = constrain(speed, 0, 255);
  if (elevatorRunning) ledcWrite(ELEVATOR_EN_PIN, globalElevatorSpeed);
  Serial.printf("[PWM] Elevator speed = %d/255 (%.0f%%)\n",
    globalElevatorSpeed, (globalElevatorSpeed / 255.0) * 100.0);
  MainSerial.print("SPEED_ACK ");
  MainSerial.println(globalElevatorSpeed);
}

// Setup PWM on the elevator's single enable pin
void elevatorPWMSetup() {
  // arduino-esp32 core 3.x unified LEDC API:
  //   ledcAttach(pin, freq, resolution) replaces
  //   ledcSetup(channel,..) + ledcAttachPin(pin, channel)
  // ledcWrite(pin, duty) uses pin directly in 3.x (not channel number)
  ledcAttach(ELEVATOR_EN_PIN, PWM_FREQ, PWM_RES_BITS);
  ledcWrite(ELEVATOR_EN_PIN, 0);   // start stopped; elevatorHWStart() applies speed
  Serial.printf("[PWM] Elevator speed control ready. GPIO%d -> ENA/ENB via 220ohm\n",
    ELEVATOR_EN_PIN);
  Serial.printf("[PWM] Frequency=%dHz  Resolution=%dbit  Speed=%d/255\n",
    PWM_FREQ, PWM_RES_BITS, globalElevatorSpeed);
}

void elevatorSetup() {
  pinMode(ELEVATOR_IN1_PIN, OUTPUT);
  pinMode(ELEVATOR_IN2_PIN, OUTPUT);
  pinMode(IR_SENSOR_PIN, INPUT_PULLUP);
  elevatorPWMSetup();
  elevatorHWStop();
  Serial.println("[ELEVATOR] IR controlled mode");
}


// =====================================================
// 8. DUMPER — handled by MAIN ESP32
// =====================================================
void dumperSetup() {
  Serial.println("[DUMPER] Handled by Main ESP32. No local servo/button.");
}

void dumperTriggerRelease() {
  Serial.println("[DUMPER] RELEASE command received (handled by Main ESP32).");
  MainSerial.println("DUMPER_RELEASE_ACK");
}


// =====================================================
// 9. CALIBRATION
// =====================================================
float STEPS_PER_COLUMN         = 184.5622865; // true calibrated value (was truncated to int 184 before)
int HOME_TO_FIRST_COLUMN_STEPS = 30.091677;
int STEP_DELAY_MICROS          = 1200;
int HOMING_STEP_DELAY_MICROS   = 2000;

long stepperPosition = 0;   // absolute stepper position (steps from home switch), used to
                             // accumulate fractional STEPS_PER_COLUMN error across columns

const long MAX_HOMING_STEPS              = 12000;
const unsigned long HOPPER_MAX_RUN_MS    = 2500;
const unsigned long HOPPER_DEBOUNCE_MS   = 25;   // limit switch debounce window (press edge)
const unsigned long HOPPER_RELEASE_CONFIRM_MS = 80;  // longer confirm window on the release edge, so a
                                                       // ball wobbling on the switch mid-pass (brief dip
                                                       // back to "unpressed") isn't mistaken for the ball
                                                       // actually having cleared - prevents double-counting
const unsigned long HOPPER_REVERSE_MS    = 120;
const unsigned long AFTER_BALL_DROP_DELAY_MS = 80;

const bool DIR_TO_RIGHT = HIGH;
const bool DIR_TO_LEFT  = LOW;


// =====================================================
// FUNCTION PROTOTYPES
// =====================================================
void handleMainSerial();
void elevatorUpdate();
void updateShiftRegisters();
void setShiftBit(int bitNumber, bool state);
void stopAllHopperMotors();
void stopAllShiftMotorOutputs();


// =====================================================
// 10. SHIFT REGISTER FUNCTIONS
// =====================================================
void updateShiftRegisters() {
  digitalWrite(SHIFT_LATCH_PIN, LOW);
  shiftOut(SHIFT_DATA_PIN, SHIFT_CLOCK_PIN, MSBFIRST, (shiftState >> 8) & 0xFF);
  shiftOut(SHIFT_DATA_PIN, SHIFT_CLOCK_PIN, MSBFIRST,  shiftState       & 0xFF);
  digitalWrite(SHIFT_LATCH_PIN, HIGH);
}

void setShiftBit(int bitNumber, bool state) {
  if (state) shiftState |=  (1 << bitNumber);
  else       shiftState &= ~(1 << bitNumber);
}

void stopAllHopperMotors() {
  for (int i = 0; i < 6; i++) {
    setShiftBit(hopperFwdBits[i], false);
    setShiftBit(hopperRevBits[i], false);
  }
  updateShiftRegisters();
}

void stopAllShiftMotorOutputs() {
  shiftState = 0;
  updateShiftRegisters();
}

void runHopperForward(int hopperIndex) {
  stopAllHopperMotors();
  if (hopperIndex < 0 || hopperIndex > 5) return;
  setShiftBit(hopperFwdBits[hopperIndex], true);
  updateShiftRegisters();
}

void runHopperReverse(int hopperIndex) {
  stopAllHopperMotors();
  if (hopperIndex < 0 || hopperIndex > 5) return;
  setShiftBit(hopperRevBits[hopperIndex], true);
  updateShiftRegisters();
}



// =====================================================
// 11. STEPPER FUNCTIONS
// =====================================================
void enableStepper()  { digitalWrite(ENABLE_PIN, LOW);  }
void disableStepper() { digitalWrite(ENABLE_PIN, HIGH); }

void singleStepNormal() {
  digitalWrite(STEP_PIN, HIGH); delayMicroseconds(STEP_DELAY_MICROS);
  digitalWrite(STEP_PIN, LOW);  delayMicroseconds(STEP_DELAY_MICROS);
}

void singleStepHome() {
  digitalWrite(STEP_PIN, HIGH); delayMicroseconds(HOMING_STEP_DELAY_MICROS);
  digitalWrite(STEP_PIN, LOW);  delayMicroseconds(HOMING_STEP_DELAY_MICROS);
}

void moveStepperSteps(long steps, bool direction) {
  digitalWrite(DIR_PIN, direction ? HIGH : LOW);
  enableStepper();
  for (long i = 0; i < steps; i++) {
    singleStepNormal();
    if (i % 10 == 0) {
      handleMainSerial();
      elevatorUpdate();
      if (!jobRunning) { Serial.println("[STEPPER] Aborted by STOP."); break; }
    }
  }
}

void returnToFirstColumnFromColumn(int columnIndex) {
  if (columnIndex <= 0) return;
  long steps = (long)columnIndex * STEPS_PER_COLUMN;
  moveStepperSteps(steps, DIR_TO_LEFT);
}

// Blocks (without holding any motor on) while a job is paused.
// Keeps servicing UART + elevator so STOP or RESUME_JOB can still get through.
void waitWhilePaused() {
  if (!jobPaused) return;
  MainSerial.println("JOB_PAUSED_WAIT");
  while (jobPaused && jobRunning) {
    handleMainSerial();
    elevatorUpdate();
    delay(1);
  }
}


// =====================================================
// 12. HOMING
// =====================================================
bool homeDistributor() {
  Serial.println("[HOME] Starting homing...");
  MainSerial.println("HOMING_START");
  stopAllHopperMotors();
  enableStepper();

  if (digitalRead(X_LIMIT_STOP) == HOME_PRESSED) {
    Serial.println("[HOME] Already at home. Moving away...");
    digitalWrite(DIR_PIN, DIR_TO_RIGHT);
    for (int i = 0; i < 300; i++) {
      singleStepHome();
      if (i % 10 == 0) { handleMainSerial(); elevatorUpdate(); }
      if (digitalRead(X_LIMIT_STOP) == HOME_RELEASED) break;
      if (!jobRunning) { Serial.println("[HOME] Aborted by STOP."); disableStepper(); return false; }
    }
    delay(100);
  }

  digitalWrite(DIR_PIN, DIR_TO_LEFT);
  long stepCount = 0;
  while (digitalRead(X_LIMIT_STOP) == HOME_RELEASED) {
    singleStepHome();
    stepCount++;
    if (stepCount % 10 == 0) {
      handleMainSerial();
      elevatorUpdate();
      if (!jobRunning) { Serial.println("[HOME] Aborted by STOP."); disableStepper(); return false; }
    }
    if (stepCount > MAX_HOMING_STEPS) {
      Serial.println("[HOME] ERROR: timeout.");
      MainSerial.println("HOMING_ERROR_TIMEOUT");
      disableStepper();
      return false;
    }
  }

  Serial.println("[HOME] Switch pressed.");
  delay(100);
  stepperPosition = 0;   // home switch = absolute reference point (step 0)
  Serial.println("[HOME] Moving to first column...");
  moveStepperSteps(HOME_TO_FIRST_COLUMN_STEPS, DIR_TO_RIGHT);
  stepperPosition = HOME_TO_FIRST_COLUMN_STEPS;   // now sitting at column 0's position
  Serial.println("[HOME] Done.");
  MainSerial.println("HOMING_DONE");
  return true;
}


// =====================================================
// 13. HOPPER DISPENSE
// =====================================================
bool dispenseOneBall(int colorID) {
  if (colorID < 1 || colorID > 6) {
    Serial.println("[HOPPER] Invalid color ID. Skipping.");
    MainSerial.println("HOPPER_INVALID_COLOR_SKIPPED");
    return true;
  }

  // Color -> physical hopper motor/limit-switch index.
  // Normally this is just (colorID - 1). GREEN (3) and BLUE (4) are
  // swapped here because the BLUE hopper mechanism was getting stuck —
  // the balls in the BLUE and GREEN boxes were physically swapped to
  // match, so GREEN color requests now use the old BLUE hopper slot
  // and vice versa. Every other color is untouched.
  static const int COLOR_TO_HOPPER_INDEX[7] = {
    -1, // unused (colorID 0)
     0, // colorID 1 -> hopper index 0
     1, // colorID 2 -> hopper index 1
     3, // colorID 3 (GREEN) -> hopper index 3 (was BLUE's slot)
     2, // colorID 4 (BLUE)  -> hopper index 2 (was GREEN's slot)
     4, // colorID 5 -> hopper index 4
     5  // colorID 6 -> hopper index 5
  };
  int hopperIndex = COLOR_TO_HOPPER_INDEX[colorID];
  int limitPin    = hopperLimitPins[hopperIndex];

  Serial.print("[HOPPER] Dispense color "); Serial.println(colorID);

  bool limitTriggered = false;
  bool wasPressed = false;

  bool rawState      = (digitalRead(limitPin) == HOPPER_LIMIT_PRESSED);
  bool stableState    = rawState;
  unsigned long lastChangeTime = millis();

  // ENA/ENB are wired straight to VCC now — fixed full speed, no PWM.
  // Just set direction bits.
  runHopperForward(hopperIndex);

  while (true) {
    if (!jobRunning) {
      Serial.println("[HOPPER] Aborted by STOP.");
      stopAllHopperMotors();
      return false;
    }
    bool rawReading = (digitalRead(limitPin) == HOPPER_LIMIT_PRESSED);
    if (rawReading != rawState) {
      rawState = rawReading;
      lastChangeTime = millis();       // reading changed — restart debounce window
    }

    // The release edge needs a longer sustained-low reading than the press edge.
    // Without this, a ball wobbling on the switch mid-pass can dip back to
    // "unpressed" for just long enough (>= HOPPER_DEBOUNCE_MS) to be read as a
    // real release, ending this call early. The next dispenseOneBall() call then
    // sees the same ball re-press and finally release for real, so ONE physical
    // ball gets counted as two HOPPER_LIMIT_OK events. Requiring a longer, separately
    // confirmed low window before accepting the release fixes that.
    unsigned long requiredStableMs = (stableState && wasPressed) ? HOPPER_RELEASE_CONFIRM_MS
                                                                   : HOPPER_DEBOUNCE_MS;

    if ((millis() - lastChangeTime) >= requiredStableMs && rawState != stableState) {
      stableState = rawState;          // reading has been stable long enough — accept it

      if (stableState) {
        wasPressed = true;             // ball has reached the switch
      } else if (wasPressed) {
        // Switch was pressed and has now released (confirmed) -> ball has cleared it
        Serial.println("[HOPPER] Limit released after press - ball cleared.");
        MainSerial.print("HOPPER_LIMIT_OK "); MainSerial.println(colorID);
        limitTriggered = true;
        break;
      }
    }

    handleMainSerial();
    elevatorUpdate();   // IR control during hopper run
    delay(1);
  }

  stopAllHopperMotors();

  if (limitTriggered && HOPPER_REVERSE_MS > 0) {
    runHopperReverse(hopperIndex);
    unsigned long reverseStart = millis();
    while (millis() - reverseStart < HOPPER_REVERSE_MS) {
      handleMainSerial();
      elevatorUpdate();   // IR control during reverse
      if (!jobRunning) { stopAllHopperMotors(); return false; }
      delay(1);
    }
    stopAllHopperMotors();
  }

  unsigned long delayStart = millis();
  while (millis() - delayStart < AFTER_BALL_DROP_DELAY_MS) {
    handleMainSerial();
    elevatorUpdate();   // IR control during post-drop delay
    if (!jobRunning) return false;
    delay(1);
  }

  return true;
}


// =====================================================
// 14. JOB PROCESS - COLUMN FIRST
// =====================================================
void runJob() {
  if (!mapReady) {
    Serial.println("[JOB] No map ready.");
    MainSerial.println("NO_MAP_READY");
    return;
  }

  jobRunning = true;
  jobPaused  = false;
  MainSerial.println("JOB_STARTED");
  Serial.println("[JOB] Starting COLUMN-FIRST job...");
  Serial.printf("[JOB] Elevator speed = %d/255\n", globalElevatorSpeed);

  if (!homeDistributor()) {
    MainSerial.println("JOB_ERROR_HOMING_FAILED");
    jobRunning = false;
    return;
  }

  for (int col = 0; col < IMAGE_WIDTH; col++) {
    if (!jobRunning) { Serial.println("[JOB] Aborted by STOP."); break; }
    waitWhilePaused();
    if (!jobRunning) { Serial.println("[JOB] Aborted by STOP."); break; }

    Serial.printf("[JOB] ===== COLUMN %d START =====\n", col);
    MainSerial.print("COLUMN_STARTED "); MainSerial.println(col);

    for (int row = IMAGE_HEIGHT - 1; row >= 0; row--) {
      if (!jobRunning) break;
      waitWhilePaused();
      if (!jobRunning) break;
      // Mirror fix: physical dispensing still moves left->right (col 0..31),
      // but we read the image columns in reverse order so the LAST image
      // column is dropped first (at the leftmost/first physical position).
      // This corrects the left-right mirrored output without touching any
      // stepper/motion logic.
      int imgCol = IMAGE_WIDTH - 1 - col;
      int colorID = colorMap[row][imgCol];
      Serial.printf("[JOB] Col %d (imgCol %d) Row %d Color %d\n", col, imgCol, row, colorID);
      if (!dispenseOneBall(colorID)) {
        MainSerial.println("JOB_WARNING_HOPPER_SKIPPED");
        stopAllHopperMotors();
        if (!jobRunning) break;   // STOP received inside dispense
      }
      handleMainSerial();
    }

    if (!jobRunning) { Serial.println("[JOB] Aborted by STOP (post-column)."); break; }

    MainSerial.print("COLUMN_DONE "); MainSerial.println(col);
    Serial.printf("[JOB] ===== COLUMN %d DONE =====\n", col);

    if (col < IMAGE_WIDTH - 1) {
      Serial.println("[JOB] Moving to next column...");
      // Instead of always moving a fixed rounded STEPS_PER_COLUMN (which throws
      // away the 0.56 fraction every single column and lets that error build up
      // into a growing gap), compute the ideal absolute position of the next
      // column from home as a float and round only once, at the end. The
      // leftover fraction then naturally carries over into the next move instead
      // of being discarded each time.
      long target = HOME_TO_FIRST_COLUMN_STEPS + lround((col + 1) * STEPS_PER_COLUMN);
      long stepsToMove = target - stepperPosition;
      if (stepsToMove > 0) {
        moveStepperSteps(stepsToMove, DIR_TO_RIGHT);
        stepperPosition = target;
      }
    }
  }

  stopAllHopperMotors();
  disableStepper();
  jobRunning = false;
  MainSerial.println("JOB_DONE");
  Serial.println("[JOB] Finished COLUMN-FIRST job.");
}


// =====================================================
// 15. UART COMMAND PARSER
// =====================================================
void clearMap() {
  for (int r = 0; r < IMAGE_HEIGHT; r++)
    for (int c = 0; c < IMAGE_WIDTH; c++)
      colorMap[r][c] = 0;
  mapReady = false;
}

void parseRowCommand(String line) {
  int firstSpace  = line.indexOf(' ');
  int secondSpace = line.indexOf(' ', firstSpace + 1);
  if (firstSpace < 0 || secondSpace < 0) {
    Serial.println("[UART] Bad ROW format."); return;
  }

  int row = line.substring(firstSpace + 1, secondSpace).toInt();
  String data = line.substring(secondSpace + 1);
  data.trim();

  if (row < 0 || row >= IMAGE_HEIGHT) {
    Serial.println("[UART] Row out of range."); return;
  }
  if ((int)data.length() < IMAGE_WIDTH) {
    Serial.println("[UART] Row data too short."); return;
  }

  for (int col = 0; col < IMAGE_WIDTH; col++) {
    char ch = data.charAt(col);
    colorMap[row][col] = (ch >= '1' && ch <= '6') ? ch - '0' : 6;
  }
  Serial.print("[UART] Received row "); Serial.println(row);
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  Serial.print("[UART] "); Serial.println(line);

  if (line == "PING") {
    MainSerial.println("PONG_FROM_HOPPER");
  }
  else if (line.startsWith("MAP_BEGIN")) {
    clearMap(); mapReceiving = true; mapReady = false;
    MainSerial.println("MAP_RECEIVE_STARTED");
  }
  else if (line.startsWith("ROW ")) {
    if (mapReceiving) parseRowCommand(line);
  }
  else if (line == "MAP_END") {
    mapReceiving = false; mapReady = true;
    MainSerial.println("MAP_RECEIVE_DONE");
  }
  else if (line == "MAP_ABORT") {
    mapReceiving = false; mapReady = false;
    clearMap();
    Serial.println("[MAP] Aborted.");
    MainSerial.println("MAP_ABORTED");
  }
  else if (line == "START_JOB") {
    if (!jobRunning) runJob();
    else MainSerial.println("JOB_ALREADY_RUNNING");
  }
  else if (line == "HOME") {
    homeDistributor();
  }
  else if (line == "STOP") {
    // Full stop — hopper motors + stepper only. Elevator keeps running.
    stopAllShiftMotorOutputs();
    disableStepper();
    jobRunning = false;
    jobPaused  = false;
    MainSerial.println("STOPPED");
    Serial.println("[STOP] Hopper & stepper stopped. Elevator unaffected.");
  }
  else if (line == "PAUSE_JOB") {
    if (jobRunning && !jobPaused) {
      jobPaused = true;
      MainSerial.println("JOB_PAUSED");
      Serial.println("[JOB] Paused by touchscreen.");
    } else {
      MainSerial.println("JOB_NOT_RUNNING");
    }
  }
  else if (line == "RESUME_JOB") {
    if (jobRunning && jobPaused) {
      jobPaused = false;
      MainSerial.println("JOB_RESUMED");
      Serial.println("[JOB] Resumed by touchscreen.");
    } else {
      MainSerial.println("JOB_NOT_RUNNING");
    }
  }
  else if (line == "ELEVATOR_START") {
    elevatorForceStopped = false;
    elevatorHWStart();
    Serial.println("[ELEVATOR] Manually started.");
  }
  else if (line == "ELEVATOR_PAUSE") {
    elevatorForceStopped = true;
    elevatorHWStop();
    elevatorClearTimer = 0;
    MainSerial.println("ELEVATOR_PAUSED");
    Serial.println("[ELEVATOR] Paused by touchscreen.");
  }
  else if (line == "ELEVATOR_RESUME") {
    elevatorForceStopped = false;
    elevatorClearTimer   = 0;   // reset timeout so IR can restart it fresh
    MainSerial.println("ELEVATOR_RESUMED");
    Serial.println("[ELEVATOR] Resumed by touchscreen.");
  }
  else if (line == "DUMPER_RELEASE") {
    dumperTriggerRelease();
  }

  // --------------------------------------------------
  // SPEED CONTROL COMMANDS (now controls elevator speed)
  // --------------------------------------------------
  else if (line.startsWith("SET_SPEED ")) {
    // Usage: SET_SPEED <0-255>
    // Examples:
    //   SET_SPEED 255  -> full speed
    //   SET_SPEED 200  -> ~78%
    //   SET_SPEED 150  -> ~59% (slow)
    //   SET_SPEED 0    -> stop (ENA/ENB = 0, elevator off)
    int speed = line.substring(10).toInt();
    applyElevatorSpeed(speed);
  }
  else if (line == "GET_SPEED") {
    Serial.printf("[PWM] Current elevator speed = %d/255 (%.0f%%)\n",
      globalElevatorSpeed, (globalElevatorSpeed / 255.0) * 100.0);
    MainSerial.print("SPEED ");
    MainSerial.println(globalElevatorSpeed);
  }
  // --------------------------------------------------

  else if (line == "SHIFT_STATUS") {
    Serial.printf("[SHIFT] shiftState = 0x%04X\n", shiftState);
    Serial.print("[SHIFT] Bits: ");
    for (int i = 15; i >= 0; i--) {
      Serial.print((shiftState >> i) & 1);
      if (i == 8) Serial.print("|");
    }
    Serial.println();
    MainSerial.println("SHIFT_STATUS_ACK");
  }
  else if (line == "ELEVATOR_STATUS") {
    Serial.printf("[ELEVATOR] IN1(GPIO%d)=%d  IN2(GPIO%d)=%d  forceStopped=%d\n",
      ELEVATOR_IN1_PIN, digitalRead(ELEVATOR_IN1_PIN),
      ELEVATOR_IN2_PIN, digitalRead(ELEVATOR_IN2_PIN),
      elevatorForceStopped);
  }
  else if (line == "PWM_STATUS") {
    Serial.printf("[PWM] GPIO%d  Freq=%dHz  Bits=%d  Elevator speed=%d/255 (%.0f%%)\n",
      ELEVATOR_EN_PIN, PWM_FREQ, PWM_RES_BITS,
      globalElevatorSpeed, (globalElevatorSpeed / 255.0) * 100.0);
    MainSerial.print("PWM_STATUS speed=");
    MainSerial.println(globalElevatorSpeed);
  }
  else {
    MainSerial.println("UNKNOWN_COMMAND");
  }
}

void handleMainSerial() {
  while (MainSerial.available()) {
    String line = MainSerial.readStringUntil('\n');
    handleCommand(line);
  }
  elevatorUpdate();   // keep IR control alive even while receiving map data
}


// =====================================================
// 16. ELEVATOR UPDATE (IR sensor controlled)
// =====================================================
void elevatorUpdate() {
  if (elevatorForceStopped) return;

  bool irBlocked = (digitalRead(IR_SENSOR_PIN) == LOW);

  if (irBlocked) {
    // Ball present — run elevator, reset the clear-timer
    elevatorClearTimer = 0;
    elevatorHWStart();
  } else {
    // IR clear — start or continue the 10-second timeout
    if (elevatorRunning) {
      if (elevatorClearTimer == 0) {
        elevatorClearTimer = millis();   // mark when it first cleared
      } else if (millis() - elevatorClearTimer >= ELEVATOR_CLEAR_TIMEOUT_MS) {
        elevatorHWStop();
        Serial.println("[ELEVATOR] Timeout — stopped after 10 s clear.");
      }
    }
  }
}


// =====================================================
// 17. SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("=================================================");
  Serial.println("HOPPER ESP32-S3 - WITH PWM SPEED CONTROL");
  Serial.println("=================================================");

  MainSerial.begin(115200, SERIAL_8N1, UART_RX_FROM_MAIN, UART_TX_TO_MAIN);

  // Stepper
  pinMode(STEP_PIN,   OUTPUT); digitalWrite(STEP_PIN,   LOW);
  pinMode(DIR_PIN,    OUTPUT); digitalWrite(DIR_PIN,    LOW);
  pinMode(ENABLE_PIN, OUTPUT); disableStepper();

  // Home switch
  pinMode(X_LIMIT_STOP, INPUT_PULLUP);

  // Hopper limit switches
  for (int i = 0; i < 6; i++) pinMode(hopperLimitPins[i], INPUT_PULLUP);

  // 74HC595 shift registers
  pinMode(SHIFT_DATA_PIN,  OUTPUT); digitalWrite(SHIFT_DATA_PIN,  LOW);
  pinMode(SHIFT_CLOCK_PIN, OUTPUT); digitalWrite(SHIFT_CLOCK_PIN, LOW);
  pinMode(SHIFT_LATCH_PIN, OUTPUT); digitalWrite(SHIFT_LATCH_PIN, LOW);
  stopAllShiftMotorOutputs();

  clearMap();

  // Elevator + IR sensor (also sets up elevator PWM speed control)
  elevatorSetup();

  // Dumper handled by Main ESP32
  dumperSetup();

  MainSerial.println("HOPPER_READY");

  Serial.println("[READY] Waiting for commands.");
  Serial.println("[INFO]  SET_SPEED <0-255>  -> set elevator speed");
  Serial.println("[INFO]  GET_SPEED          -> report current elevator speed");
  Serial.println("[INFO]  PWM_STATUS         -> full PWM pin status");
  Serial.println("[INFO]  STOP               -> stops all motors + elevator");
  Serial.println("[INFO]  ELEVATOR_START     -> restarts elevator after STOP");
  Serial.println("[INFO]  ELEVATOR_STATUS    -> print elevator GPIO state");
  Serial.printf( "[INFO]  Default elevator speed = %d/255 (%.0f%%)\n",
    globalElevatorSpeed, (globalElevatorSpeed / 255.0) * 100.0);
}


// =====================================================
// 18. LOOP
// =====================================================
void handleUSBSerial() {
  while (Serial.available()) {
    String line = Serial.readStringUntil(10);
    line.trim();
    if (line.length() > 0) {
      Serial.print("[USB CMD] "); Serial.println(line);
      handleCommand(line);
    }
  }
}

void loop() {
  handleMainSerial();
  handleUSBSerial();
  elevatorUpdate();

  static unsigned long lastAlive = 0;
  if (millis() - lastAlive > 3000) {
    lastAlive = millis();
    MainSerial.println("HOPPER_ALIVE");
    Serial.printf("[ALIVE] elevator=%d IR=%d forceStopped=%d speed=%d/255\n",
      elevatorRunning,
      digitalRead(IR_SENSOR_PIN),
      elevatorForceStopped,
      globalElevatorSpeed);
  }

  delay(1);
}
