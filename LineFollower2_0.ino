/*
  ================================================================
  LINE FOLLOWER 2.0 — COMPETITION FIRMWARE
  IEEE RAS SBC GECT — PRIM.E Chapter II
  Competition Date: 12 July 2026
  ESP32 DevKit V1 (38-pin) | RLS-08 x8 | DRV8833 | RC522 | SSD1306
  ================================================================

  SETUP CHECKLIST:
  [ ] 1. Sensor calibration: hold button at boot, sweep over line 5s
  [ ] 2. PID tuning: adjust Kp/Ki/Kd at actual speed
  [ ] 3. Motor direction: verify forward with positive driveMotors()
  [ ] 4. ROT_SPEED: test ROT:1 then ROT:3
  [ ] 5. TURN_SPEED & TURN_IGNORE_MS: verify junction turns
  [ ] 6. RFID: verify all 13 UID mappings match physical tags
  [ ] 7. Battery: fully charged

  RFID IDENTIFICATION:
    This firmware uses UID-BASED tag identification — no need to
    write text data to the tags. Each tag is identified by its
    unique 4-byte UID and mapped to a command in the TAG_TABLE
    below. If a tag's UID is NOT in the table, it falls back to
    reading text from block 4+5 as a backup.

    To change a tag assignment, edit the UID bytes and command
    string in the TAG_TABLE section near the top of this file.

  LINE COLOUR LOGIC:
    IR LOW = WHITE line | IR HIGH = BLACK background
    Code INVERTS: high intensity = on white line.
*/

#include <SPI.h>
#include <MFRC522.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <Preferences.h>

// =================================================================
//  PIN DEFINITIONS (user-verified — do not change)
// =================================================================
const uint8_t SENSOR_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26};

#define IN1 12
#define IN2 16
#define IN3 14
#define IN4 27

#define RFID_RST 17
#define RFID_SS   5

#define OLED_SDA 21
#define OLED_SCL 22
#define OLED_ADDR 0x3C
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

#define BUZZER_PIN 13
#define LED_R 15
#define LED_G  2
#define LED_B  3
#define BTN_START 0
#define REAR_IR_PIN 4  // Rear-facing single IR sensor (digital: HIGH=black, LOW=white)

// =================================================================
//  UID-TO-TASK MAPPING TABLE
//  ─────────────────────────────────────────────────────────────
//  Edit the UIDs and commands below to match your physical tags.
//  Format: { {byte0, byte1, byte2, byte3}, "COMMAND_STRING" }
//
//  To find a tag's UID: scan it with any RFID reader sketch and
//  note the 4 hex bytes printed to Serial Monitor.
//
//  If a scanned tag's UID is NOT in this table, the firmware
//  falls back to reading text from the tag's data blocks.
// =================================================================
struct TagMapping {
  byte uid[4];
  const char* command;
};

const TagMapping TAG_TABLE[] = {
  //   UID bytes                    Command
  // ──────────────────────────────────────────────
  { {0xB9, 0x31, 0x49, 0x07},   "STOP"          },  //  1. Stop
  { {0x29, 0xBA, 0xDF, 0xB7},   "DIR:RIGHT"     },  //  2. Turn right at next junction
  { {0x29, 0x6C, 0xEC, 0xB7},   "DIR:LEFT"      },  //  3. Turn left at next junction
  { {0x39, 0x49, 0x0F, 0xB7},   "DIS:HOPE"      },  //  4. Display "HOPE" for 5s
  { {0x39, 0x6E, 0x46, 0xB7},   "REVEND"        },  //  5. End reverse mode
  { {0x39, 0x38, 0x1F, 0xB7},   "REVSTART"      },  //  6. Start reverse mode
  { {0x39, 0xB5, 0x9B, 0xB7},   "ROT:3"         },  //  7. Rotate 360° x3
  { {0x39, 0xC6, 0x20, 0xB7},   "TONE:TIME:12"  },  //  8. Play melody for 12s
  { {0x49, 0xF1, 0x83, 0xB7},   "BOMBEND"       },  //  9. End bomb mode
  { {0x19, 0xD7, 0x31, 0xB7},   "BOMB"          },  // 10. Start bomb mode
  { {0x39, 0x02, 0x4A, 0xB7},   "FOLLOW"        },  // 11. Go straight at junctions
  { {0x39, 0xDF, 0x28, 0xB7},   "TIME:08"       },  // 12. Halt for 8 seconds
  { {0x49, 0x9D, 0x75, 0xB7},   "SEQ:RGBOBGRO"  },  // 13. RGB sequence
};
const int TAG_TABLE_SIZE = sizeof(TAG_TABLE) / sizeof(TAG_TABLE[0]);

// =================================================================
//  TUNABLE CONSTANTS
// =================================================================

// --- PID gains ---
float Kp = 0.25f;
float Ki = 0.0006f;
float Kd = 0.6f;

// --- Speed ---
int   baseSpeed       = 150;
int   maxSpeed         = 230;
const int REVERSE_BASE_SPEED   = 100;  // Straight-reverse PWM (rear IR on line)
const int REVERSE_SPOT_SPEED   = 80;   // PWM for in-place spot rotation when off-line
const unsigned long REVERSE_STEER_FLIP_MS = 400; // If still off-line after this, flip steer direction

// --- Timing ---
const unsigned long PID_INTERVAL_MS   = 10;
const unsigned long BOOT_SETTLE_MS    = 500;

// --- Sensor thresholds ---
const int LINE_THRESHOLD              = 500;
const int JUNCTION_SENSORS_REQUIRED   = 6;
const int JUNCTION_DEBOUNCE_COUNT     = 3;
const unsigned long JUNCTION_COOLDOWN_MS = 800;

// --- Gap bridging & dead-end recovery ---
const unsigned long GAP_BRIDGE_TIMEOUT_MS    = 150;
const int RECOVERY_TURN_SPEED                = 120;
const unsigned long RECOVERY_DEPART_MS       = 150;
const unsigned long RECOVERY_DEBOUNCE_MS     = 60;

// --- Sensor filter ---
const float EMA_ALPHA = 0.3f;

// --- Motor dead-zone ---
const int MOTOR_MIN_PWM = 25;

// --- Rotation (ROT:x) ---
const int ROT_SPEED                      = 120;
const unsigned long ROT_PRE_DELAY_MS     = 500;  // Pause before spinning starts (stabilise)
const unsigned long ROT_INITIAL_DEPART_MS = 150;
const unsigned long ROT_CROSSING_DEBOUNCE_MS = 60;
const int ROT_LINE_DETECT_MIN_SENSORS    = 2;

// --- Junction turns ---
const int TURN_SPEED              = 130;
const unsigned long TURN_IGNORE_MS = 200;
const unsigned long TURN_TIMEOUT_MS = 2000;

// --- RFID ---
const unsigned long RFID_DISPLAY_MS = 1000;
const int MAX_PROCESSED_UIDS       = 30;
const bool STOP_AT_RFID            = false;

// --- Display ---
const unsigned long DISPLAY_UPDATE_MS = 150;

// --- Motor PWM (LEDC) ---
const int PWM_FREQ      = 5000;
const int PWM_RES       = 8;
const int CH_IN1 = 0, CH_IN2 = 1, CH_IN3 = 2, CH_IN4 = 3;
const int BUZZER_LEDC_CH = 4;

// =================================================================
//  MELODY DATA — Pirates of the Caribbean
// =================================================================
const int MELODY_NOTE_COUNT = 119;

const uint16_t MELODY_FREQ[119] = {
  294,294,294,294,294,294,294,294,294,294,
  294,294,294,294,294,294,294,294,294,294,
  294,294,294,294,294,220,262,294,294,294,
  330,349,349,349,392,330,330,294,262,262,
  294,220,262,294,294,294,330,349,349,349,
  392,330,330,294,262,294,220,262,294,294,
  294,349,392,392,392,440,466,466,440,392,
  440,294,294,330,349,349,392,440,294,294,
  349,330,330,349,294,330,440,523,587,587,
  587,659,698,698,698,784,659,659,587,523,
  523,587,440,523,587,587,587,659,698,698,
  698,784,659,659,587,523,587,587,294
};

const uint16_t MELODY_DUR[119] = {
  250,147,250,147,250,147,147,147,147,250,
  147,250,147,250,147,147,147,147,250,147,
  250,147,250,147,147,147,147,250,250,147,
  147,250,250,147,147,250,250,147,147,147,
  250,147,147,250,250,147,147,250,250,147,
  147,250,250,147,147,250,147,147,250,250,
  147,147,250,250,147,147,250,250,147,147,
  147,250,147,147,250,250,250,147,250,147,
  147,250,250,147,147,147,147,147,250,250,
  147,147,250,250,147,147,250,250,147,147,
  147,250,147,147,250,250,147,147,250,250,
  147,147,250,250,147,147,250,400,1125
};

const uint16_t MELODY_PAUSE[119] = {
   50,  3, 50,  3, 50,  3,  3,  3,  3, 50,
    3, 50,  3, 50,  3,  3,  3,  3, 50,  3,
   50,  3, 50,  3,  3,  3,  3, 50, 50,  3,
    3, 50, 50,  3,  3, 50, 50,  3,  3,  3,
  200,  3,  3, 50, 50,  3,  3, 50, 50,  3,
    3, 50, 50,  3,  3,350,  3,  3, 50, 50,
    3,  3, 50, 50,  3,  3, 50, 50,  3,  3,
    3,200,  3,  3, 50, 50, 50,  3,200,  3,
    3, 50, 50,  3,  3,453,  3,  3, 50, 50,
    3,  3, 50, 50,  3,  3, 50, 50,  3,  3,
    3,200,  3,  3, 50, 50,  3,  3, 50, 50,
    3,  3, 50, 50,  3,  3,350,500,  0
};

// =================================================================
//  STATE MACHINE
// =================================================================
enum RobotState {
  STATE_IDLE,
  STATE_RUNNING,
  STATE_RFID_DISPLAY,
  STATE_TASK_HALT,
  STATE_TASK_SEQ,
  STATE_TASK_ROTATE,
  STATE_TASK_TURN,
  STATE_DEAD_END_RECOVERY,
  STATE_STOPPED
};

enum RotPhase      { ROT_PRE_DELAY, ROT_INITIAL_DEPART, ROT_WAIT_LOST, ROT_WAIT_FOUND };
enum TurnPhase     { TURN_DEPART, TURN_SEEK };
enum TonePhase     { TONE_PLAYING, TONE_PAUSE };
enum RecoveryPhase { REC_DEPART, REC_WAIT_LOST, REC_WAIT_FOUND };

// =================================================================
//  GLOBAL STATE
// =================================================================
RobotState robotState = STATE_IDLE;

MFRC522 rfid(RFID_SS, RFID_RST);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Preferences prefs;

// --- Sensor calibration ---
int calMin[8], calMax[8];

// --- Line following ---
const long positions[8] = {0, 1000, 2000, 3000, 4000, 5000, 6000, 7000};
const long CENTER_POS   = 3500;
float integral   = 0;
float lastError  = 0;
float filteredPos = (float)CENTER_POS;

// --- Flags ---
bool reverseActive      = false;
bool followStraightMode = false;
char pendingTurn        = 0;

// --- Rear IR reverse control ---
int  rearLastSteerDir           = 1;  // +1 = steer right, -1 = steer left
unsigned long rearLineLostTime  = 0;  // When rear sensor last lost the line

// --- Gap bridging ---
unsigned long lineLostTime = 0;

// --- Junction ---
int junctionDebounceCounter      = 0;
unsigned long lastJunctionTime   = 0;

// --- PID scheduler ---
unsigned long lastPIDTime = 0;

// --- RFID display state ---
String pendingTagText;
unsigned long rfidDisplayStart = 0;

// --- TIME:xx halt ---
int haltDurationSec = 0;
unsigned long haltStartTime = 0;

// --- SEQ task ---
char seqPattern[9];
int  seqLoopIndex    = 0;
int  seqColorIndex   = 0;
unsigned long seqColorStart = 0;

// --- ROT:x task ---
int rotCrossingTarget  = 0;
int rotCrossingCount   = 0;
RotPhase rotPhase;
unsigned long rotPhaseStart    = 0;
unsigned long rotLastTransition = 0;
int rotRequestedTimes  = 0;

// --- Turn ---
char turnDir = 0;
TurnPhase turnPhase;
unsigned long turnStart = 0;

// --- Dead-end recovery ---
unsigned long recoveryStart     = 0;
RecoveryPhase recoveryPhase;
unsigned long recoveryPhaseTime = 0;

// --- BOMB ---
bool bombActive              = false;
unsigned long bombLoopStart  = 0;
unsigned long bombLastBeep   = 0;

// --- TONE playback ---
bool toneActive              = false;
unsigned long toneEndTime    = 0;
unsigned long toneStepStart  = 0;
int  toneNoteIndex           = 0;
TonePhase tonePhase;

// --- DIS:xxxx ---
bool displayMsgActive            = false;
unsigned long displayMsgEndTime  = 0;
String displayMsgText;

// --- RFID UID tracking ---
byte processedUIDs[MAX_PROCESSED_UIDS][4];
int  processedUIDCount = 0;

// --- Button ---
bool buttonStableState            = HIGH;
bool buttonLastReading            = HIGH;
unsigned long buttonLastDebounceTime = 0;
const unsigned long BUTTON_DEBOUNCE_MS       = 50;
const unsigned long BUTTON_ACTION_COOLDOWN_MS = 400;
unsigned long buttonLastActionTime = 0;

// --- Display throttle ---
unsigned long lastDisplayTime = 0;

// =================================================================
//  FORWARD DECLARATIONS
// =================================================================
void calibrateSensors();
bool readLinePosition(long &weightedPos, bool &lineSeen, int &activeCount);
void driveMotors(int leftSpeed, int rightSpeed);
void stopMotors();
void setMotor(int chFwd, int chRev, int speed);
void lineFollowStep(unsigned long now);
void buzzerTone(uint32_t freq);
void buzzerOff();
void setRGB(char colour);
void showLine(String l1, String l2 = "", bool force = false);
void showBigNumber(String label, int number);
void checkRFID();
String lookupUIDCommand(byte *uid);
String readTagText();
bool isUIDProcessed(byte *uid);
void addProcessedUID(byte *uid);
void handleTag(String tag);
void startTurn(char dir);
void updateTaskTurn(unsigned long now);
void updateTaskHalt(unsigned long now);
void updateTaskSeq(unsigned long now);
void updateTaskRotate(unsigned long now);
void startDeadEndRecovery(unsigned long now);
void updateDeadEndRecovery(unsigned long now);
void updateRfidDisplay(unsigned long now);
void updateBomb(unsigned long now);
void updateTonePlayback(unsigned long now);
void updateDisplayMessage(unsigned long now);
void updateMainDisplay(unsigned long now);
void checkButton();
void stopRun(const char *reason);
void startRun();
void resetRunState();
void loadPrefs();
void saveCalibration();

// =================================================================
//  BUZZER — LEDC-based
// =================================================================
void buzzerTone(uint32_t freq) {
  ledcWriteTone(BUZZER_LEDC_CH, freq);
}
void buzzerOff() {
  ledcWriteTone(BUZZER_LEDC_CH, 0);
}

// =================================================================
//  RGB LED
// =================================================================
void setRGB(char colour) {
  digitalWrite(LED_R, LOW);
  digitalWrite(LED_G, LOW);
  digitalWrite(LED_B, LOW);
  switch (colour) {
    case 'R': digitalWrite(LED_R, HIGH); break;
    case 'G': digitalWrite(LED_G, HIGH); break;
    case 'B': digitalWrite(LED_B, HIGH); break;
    case 'O': break; // OFF
    default:  break;
  }
}

// =================================================================
//  OLED DISPLAY — throttled unless forced
// =================================================================
void showLine(String l1, String l2, bool force) {
  unsigned long now = millis();
  if (!force && (now - lastDisplayTime < DISPLAY_UPDATE_MS)) return;
  lastDisplayTime = now;
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);
  display.println(l1);
  if (l2.length() > 0) display.println(l2);
  display.display();
}

void showBigNumber(String label, int number) {
  unsigned long now = millis();
  if (now - lastDisplayTime < DISPLAY_UPDATE_MS) return;
  lastDisplayTime = now;
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(label);
  display.setTextSize(4);
  display.setCursor(40, 24);
  display.print(number);
  display.display();
}

// =================================================================
//  MOTOR CONTROL — DRV8833, dead-zone compensated
// =================================================================
void setMotor(int chFwd, int chRev, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    if (speed < MOTOR_MIN_PWM) speed = MOTOR_MIN_PWM;
    ledcWrite(chFwd, speed);
    ledcWrite(chRev, 0);
  } else if (speed < 0) {
    int mag = -speed;
    if (mag < MOTOR_MIN_PWM) mag = MOTOR_MIN_PWM;
    ledcWrite(chFwd, 0);
    ledcWrite(chRev, mag);
  } else {
    ledcWrite(chFwd, 0);
    ledcWrite(chRev, 0);
  }
}

void driveMotors(int leftSpeed, int rightSpeed) {
  setMotor(CH_IN1, CH_IN2, leftSpeed);
  setMotor(CH_IN3, CH_IN4, rightSpeed);
}

void stopMotors() {
  ledcWrite(CH_IN1, 0); ledcWrite(CH_IN2, 0);
  ledcWrite(CH_IN3, 0); ledcWrite(CH_IN4, 0);
}

// =================================================================
//  SENSOR READING & CALIBRATION
// =================================================================
void calibrateSensors() {
  showLine("CALIBRATING...", "Sweep bot over line", true);
  for (int i = 0; i < 8; i++) { calMin[i] = 4095; calMax[i] = 0; }
  unsigned long start = millis();
  while (millis() - start < 5000) {
    for (int i = 0; i < 8; i++) {
      int v = analogRead(SENSOR_PINS[i]);
      if (v < calMin[i]) calMin[i] = v;
      if (v > calMax[i]) calMax[i] = v;
    }
    delay(5);
  }
  saveCalibration();
  showLine("Calibration done", "", true);
  delay(800);
}

bool readLinePosition(long &weightedPos, bool &lineSeen, int &activeCount) {
  long sum = 0, weightedSum = 0;
  activeCount = 0;
  for (int i = 0; i < 8; i++) {
    int raw = analogRead(SENSOR_PINS[i]);
    int mn = calMin[i], mx = calMax[i];
    if (mx <= mn) mx = mn + 1;
    long norm = constrain(map(raw, mn, mx, 0, 1000), 0, 1000);
    long intensity = 1000 - norm; // Invert: high = white line
    if (intensity > LINE_THRESHOLD) activeCount++;
    sum += intensity;
    weightedSum += intensity * positions[i];
  }
  if (sum == 0) {
    lineSeen = false;
    weightedPos = CENTER_POS;
    return false;
  }
  lineSeen = true;
  weightedPos = weightedSum / sum;
  return true;
}

// =================================================================
//  PID + LINE FOLLOWING (forward mode)
//  REAR IR BANG-BANG (reverse mode)
// =================================================================
void rearIRReverseStep(unsigned long now) {
  // Single rear IR sensor: LOW = on white line, HIGH = on black (off line)
  bool onLine = (digitalRead(REAR_IR_PIN) == LOW);

  if (onLine) {
    // On line → drive straight backward at constant speed
    driveMotors(-REVERSE_BASE_SPEED, -REVERSE_BASE_SPEED);
    rearLineLostTime = 0;
    // Don't change rearLastSteerDir — keep the last known direction
    //   so if we lose the line again, we steer the same way.
  } else {
    // Off line → spot-rotate in place to re-find it
    if (rearLineLostTime == 0) rearLineLostTime = now;

    // If spinning one direction doesn't find line, flip after timeout
    if (now - rearLineLostTime > REVERSE_STEER_FLIP_MS) {
      rearLastSteerDir = -rearLastSteerDir;
      rearLineLostTime = now;
    }

    // Spot rotation: one motor forward, one backward (zero turning radius)
    if (rearLastSteerDir > 0) {
      driveMotors(-REVERSE_SPOT_SPEED, REVERSE_SPOT_SPEED);
    } else {
      driveMotors(REVERSE_SPOT_SPEED, -REVERSE_SPOT_SPEED);
    }
  }
}

void lineFollowStep(unsigned long now) {
  // === REVERSE MODE: use rear IR sensor instead of front array ===
  if (reverseActive) {
    rearIRReverseStep(now);
    return; // Skip all front-sensor PID logic
  }

  // === FORWARD MODE: normal 8-sensor PID ===
  long weightedPos;
  bool lineSeen;
  int activeCount;
  readLinePosition(weightedPos, lineSeen, activeCount);

  // Junction detection (debounced)
  if (activeCount >= JUNCTION_SENSORS_REQUIRED) {
    junctionDebounceCounter++;
  } else {
    junctionDebounceCounter = 0;
  }

  bool junctionConfirmed = (junctionDebounceCounter >= JUNCTION_DEBOUNCE_COUNT)
                         && (now - lastJunctionTime > JUNCTION_COOLDOWN_MS);

  if (junctionConfirmed && robotState == STATE_RUNNING) {
    lastJunctionTime = now;
    junctionDebounceCounter = 0;
    if (pendingTurn != 0) {
      startTurn(pendingTurn);
      pendingTurn = 0;
      return;
    }
  }

  // Gap bridging & dead-end detection
  float error;
  if (lineSeen) {
    lineLostTime = 0;
    filteredPos = EMA_ALPHA * (float)weightedPos + (1.0f - EMA_ALPHA) * filteredPos;
    error = filteredPos - (float)CENTER_POS;
  } else {
    if (lineLostTime == 0) lineLostTime = now;
    if (now - lineLostTime > GAP_BRIDGE_TIMEOUT_MS && robotState == STATE_RUNNING) {
      startDeadEndRecovery(now);
      return;
    }
    error = (lastError >= 0) ? 2000.0f : -2000.0f;
  }

  // PID calculation
  integral += error;
  integral = constrain(integral, -50000.0f, 50000.0f);
  float derivative = error - lastError;
  float correction = Kp * error + Ki * integral + Kd * derivative;
  lastError = error;

  // Motor output (forward only — reverse handled above)
  int left  = baseSpeed - (int)correction;
  int right = baseSpeed + (int)correction;
  left  = constrain(left, -maxSpeed, maxSpeed);
  right = constrain(right, -maxSpeed, maxSpeed);
  driveMotors(left, right);
}

// =================================================================
//  RFID HANDLING — UID lookup + text fallback
// =================================================================

// Look up a UID in the TAG_TABLE. Returns the command string,
// or "" if the UID is not in the table.
String lookupUIDCommand(byte *uid) {
  for (int i = 0; i < TAG_TABLE_SIZE; i++) {
    if (memcmp(TAG_TABLE[i].uid, uid, 4) == 0) {
      return String(TAG_TABLE[i].command);
    }
  }
  return ""; // Not found — will fall back to text read
}

bool isUIDProcessed(byte *uid) {
  for (int i = 0; i < processedUIDCount; i++) {
    if (memcmp(processedUIDs[i], uid, 4) == 0) return true;
  }
  return false;
}

void addProcessedUID(byte *uid) {
  if (processedUIDCount < MAX_PROCESSED_UIDS) {
    memcpy(processedUIDs[processedUIDCount], uid, 4);
    processedUIDCount++;
  }
}

void checkRFID() {
  if (robotState == STATE_RFID_DISPLAY) return;
  if (robotState == STATE_STOPPED)      return;
  if (robotState == STATE_TASK_ROTATE)  return;
  if (robotState == STATE_TASK_TURN)    return;
  if (robotState == STATE_IDLE)         return;

  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;

  // Check if we already processed this physical tag
  if (isUIDProcessed(rfid.uid.uidByte)) {
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
    return;
  }

  // === TRY UID LOOKUP FIRST (fast, no data read needed) ===
  String tag = lookupUIDCommand(rfid.uid.uidByte);

  // === FALLBACK: read text from tag data blocks ===
  if (tag.length() == 0) {
    tag = readTagText();
  }

  // Remember this UID (except REVEND — bot passes over it again after reversing)
  if (tag != "REVEND") {
    addProcessedUID(rfid.uid.uidByte);
  }

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  if (tag.length() == 0) return;

  // Brief stop for reliable reads (toggle)
  if (STOP_AT_RFID && robotState == STATE_RUNNING) {
    stopMotors();
  }

  // Show tag for 1s, then execute
  pendingTagText = tag;
  rfidDisplayStart = millis();
  robotState = STATE_RFID_DISPLAY;
  showLine("TAG: " + tag, "", true);
}

// Reads ASCII from Mifare Classic blocks 4+5 (fallback)
String readTagText() {
  MFRC522::MIFARE_Key key;
  for (int i = 0; i < 6; i++) key.keyByte[i] = 0xFF;

  MFRC522::StatusCode status = rfid.PCD_Authenticate(
      MFRC522::PICC_CMD_MF_AUTH_KEY_A, 4, &key, &(rfid.uid));
  if (status != MFRC522::STATUS_OK) return "";

  String result = "";
  byte buffer[18];
  byte size;

  size = sizeof(buffer);
  status = rfid.MIFARE_Read(4, buffer, &size);
  if (status != MFRC522::STATUS_OK) return "";
  for (int i = 0; i < 16; i++) {
    if (buffer[i] == 0) return result;
    if (buffer[i] >= 32 && buffer[i] < 127) result += (char)buffer[i];
  }

  size = sizeof(buffer);
  status = rfid.MIFARE_Read(5, buffer, &size);
  if (status != MFRC522::STATUS_OK) return result;
  for (int i = 0; i < 16; i++) {
    if (buffer[i] == 0) break;
    if (buffer[i] >= 32 && buffer[i] < 127) result += (char)buffer[i];
  }
  return result;
}

// =================================================================
//  RFID DISPLAY PHASE (1s non-blocking)
// =================================================================
void updateRfidDisplay(unsigned long now) {
  if (now - rfidDisplayStart >= RFID_DISPLAY_MS) {
    handleTag(pendingTagText);
  }
}

// =================================================================
//  TASK DISPATCH
// =================================================================
void handleTag(String tag) {
  tag.trim();

  if (tag.startsWith("SEQ:") && tag.length() >= 12) {
    String seq = tag.substring(4, 12);
    for (int i = 0; i < 8; i++) seqPattern[i] = seq.charAt(i);
    seqPattern[8] = 0;
    seqLoopIndex = 0;
    seqColorIndex = 0;
    seqColorStart = millis();
    stopMotors();
    setRGB(seqPattern[0]);
    robotState = STATE_TASK_SEQ;

  } else if (tag == "FOLLOW") {
    followStraightMode = true;
    robotState = STATE_RUNNING;

  } else if (tag == "BOMB") {
    bombActive = true;
    bombLoopStart = millis();
    bombLastBeep = 0;
    robotState = STATE_RUNNING;

  } else if (tag == "BOMBEND") {
    bombActive = false;
    setRGB('O');
    buzzerOff();
    robotState = STATE_RUNNING;

  } else if (tag.startsWith("TIME:")) {
    int secs = tag.substring(5).toInt();
    if (secs < 1) secs = 1;
    if (secs > 120) secs = 120;
    haltDurationSec = secs;
    haltStartTime = millis();
    stopMotors();
    robotState = STATE_TASK_HALT;

  } else if (tag.startsWith("TONE:TIME:")) {
    int secs = tag.substring(10).toInt();
    if (secs < 1) secs = 1;
    toneActive = true;
    toneEndTime = millis() + (unsigned long)secs * 1000;
    toneNoteIndex = 0;
    tonePhase = TONE_PLAYING;
    toneStepStart = millis();
    buzzerTone(MELODY_FREQ[0]);
    robotState = STATE_RUNNING;

  } else if (tag.startsWith("ROT:")) {
    int times = tag.substring(4).toInt();
    if (times < 1) times = 1;
    if (times > 10) times = 10;
    rotRequestedTimes = times;
    rotCrossingTarget = times * 2;
    rotCrossingCount = 0;
    rotPhase = ROT_PRE_DELAY;
    rotPhaseStart = millis();
    rotLastTransition = millis();
    stopMotors();  // Stay still during pre-delay
    robotState = STATE_TASK_ROTATE;

  } else if (tag == "REVSTART") {
    reverseActive = true;
    robotState = STATE_RUNNING;

  } else if (tag == "REVEND") {
    reverseActive = false;
    robotState = STATE_RUNNING;

  } else if (tag.startsWith("DIS:")) {
    displayMsgActive = true;
    displayMsgText = tag.substring(4);
    displayMsgEndTime = millis() + 5000;
    robotState = STATE_RUNNING;

  } else if (tag == "DIR:LEFT") {
    pendingTurn = 'L';
    followStraightMode = false;
    robotState = STATE_RUNNING;

  } else if (tag == "DIR:RIGHT") {
    pendingTurn = 'R';
    followStraightMode = false;
    robotState = STATE_RUNNING;

  } else if (tag == "STOP") {
    stopRun("RFID STOP tag");

  } else {
    robotState = STATE_RUNNING;
  }
}

// =================================================================
//  TASK: TIME:xx HALT
// =================================================================
void updateTaskHalt(unsigned long now) {
  unsigned long elapsed = now - haltStartTime;
  int elapsedSec = (int)(elapsed / 1000);
  if (elapsedSec >= haltDurationSec) {
    robotState = STATE_RUNNING;
    integral = 0;
    lastError = 0;
    return;
  }
  showBigNumber("HALT " + String(elapsedSec) + "/" + String(haltDurationSec), elapsedSec);
}

// =================================================================
//  TASK: SEQ — 4 loops, 0.4/0.3/0.2/0.1s per colour
// =================================================================
void updateTaskSeq(unsigned long now) {
  unsigned long holdTime = (unsigned long)(400 - seqLoopIndex * 100);
  if (now - seqColorStart >= holdTime) {
    seqColorIndex++;
    if (seqColorIndex >= 8) {
      seqColorIndex = 0;
      seqLoopIndex++;
      if (seqLoopIndex >= 4) {
        setRGB('O');
        robotState = STATE_RUNNING;
        integral = 0;
        lastError = 0;
        return;
      }
    }
    seqColorStart = now;
    setRGB(seqPattern[seqColorIndex]);
  }
  showLine("SEQ Loop " + String(seqLoopIndex + 1) + "/4",
           "Color " + String(seqColorIndex + 1) + "/8");
}

// =================================================================
//  TASK: ROT:x — crossing-counter rotation
// =================================================================
void updateTaskRotate(unsigned long now) {
  long pos; bool seen; int active;
  readLinePosition(pos, seen, active);
  bool lineDetected = (seen && active >= ROT_LINE_DETECT_MIN_SENSORS);

  switch (rotPhase) {
    case ROT_PRE_DELAY:
      // Wait with motors off to stabilise before spinning
      if (now - rotPhaseStart >= ROT_PRE_DELAY_MS) {
        rotPhase = ROT_INITIAL_DEPART;
        rotPhaseStart = now;
        rotLastTransition = now;
        driveMotors(ROT_SPEED, -ROT_SPEED);  // Start spinning
      }
      showLine("ROT WAIT", "Starting...");
      break;

    case ROT_INITIAL_DEPART:
      if (now - rotPhaseStart >= ROT_INITIAL_DEPART_MS) {
        if (lineDetected) {
          rotPhase = ROT_WAIT_LOST;
        } else {
          rotPhase = ROT_WAIT_FOUND;
        }
        rotLastTransition = now;
      }
      break;

    case ROT_WAIT_LOST:
      if (!lineDetected && (now - rotLastTransition >= ROT_CROSSING_DEBOUNCE_MS)) {
        rotPhase = ROT_WAIT_FOUND;
        rotLastTransition = now;
      }
      break;

    case ROT_WAIT_FOUND:
      if (lineDetected && (now - rotLastTransition >= ROT_CROSSING_DEBOUNCE_MS)) {
        rotCrossingCount++;
        if (rotCrossingCount >= rotCrossingTarget) {
          stopMotors();
          robotState = STATE_RUNNING;
          integral = 0;
          lastError = 0;
          filteredPos = (float)pos;
          lineLostTime = 0;
          showLine("ROT DONE", String(rotRequestedTimes) + " rotations", true);
          return;
        }
        rotPhase = ROT_WAIT_LOST;
        rotLastTransition = now;
      }
      break;
  }

  if (now - rotPhaseStart > (unsigned long)rotCrossingTarget * 2000 + 5000) {
    stopMotors();
    robotState = STATE_RUNNING;
    integral = 0;
    lastError = 0;
    showLine("ROT TIMEOUT", "", true);
    return;
  }

  int completedRotations = rotCrossingCount / 2;
  showLine("ROTATING " + String(completedRotations) + "/" + String(rotRequestedTimes),
           "Cross " + String(rotCrossingCount) + "/" + String(rotCrossingTarget));
}

// =================================================================
//  JUNCTION TURN (non-blocking, line-seeking)
// =================================================================
void startTurn(char dir) {
  turnDir = dir;
  turnPhase = TURN_DEPART;
  turnStart = millis();
  robotState = STATE_TASK_TURN;
  if (dir == 'L') {
    driveMotors(-TURN_SPEED, TURN_SPEED);
  } else {
    driveMotors(TURN_SPEED, -TURN_SPEED);
  }
}

void updateTaskTurn(unsigned long now) {
  if (turnPhase == TURN_DEPART) {
    if (now - turnStart >= TURN_IGNORE_MS) {
      turnPhase = TURN_SEEK;
    }
  } else {
    long pos; bool seen; int active;
    readLinePosition(pos, seen, active);
    if (seen && active >= 1 && active <= 4) {
      stopMotors();
      integral = 0;
      lastError = 0;
      filteredPos = (float)pos;
      lineLostTime = 0;
      lastJunctionTime = now;
      junctionDebounceCounter = 0;
      robotState = STATE_RUNNING;
      return;
    }
    if (now - turnStart > TURN_TIMEOUT_MS) {
      stopMotors();
      integral = 0;
      lastError = 0;
      robotState = STATE_RUNNING;
    }
  }
  showLine("TURNING", turnDir == 'L' ? "LEFT" : "RIGHT");
}

// =================================================================
//  DEAD-END RECOVERY — spin 180° in place using line detection
// =================================================================
void startDeadEndRecovery(unsigned long now) {
  stopMotors();
  recoveryStart = now;
  recoveryPhase = REC_DEPART;
  recoveryPhaseTime = now;
  robotState = STATE_DEAD_END_RECOVERY;
  driveMotors(RECOVERY_TURN_SPEED, -RECOVERY_TURN_SPEED);
}

void updateDeadEndRecovery(unsigned long now) {
  long pos; bool seen; int active;
  readLinePosition(pos, seen, active);
  bool lineDetected = (seen && active >= 2);

  switch (recoveryPhase) {
    case REC_DEPART:
      if (now - recoveryPhaseTime >= RECOVERY_DEPART_MS) {
        if (lineDetected) {
          recoveryPhase = REC_WAIT_LOST;
        } else {
          recoveryPhase = REC_WAIT_FOUND;
        }
        recoveryPhaseTime = now;
      }
      break;

    case REC_WAIT_LOST:
      if (!lineDetected && (now - recoveryPhaseTime >= RECOVERY_DEBOUNCE_MS)) {
        recoveryPhase = REC_WAIT_FOUND;
        recoveryPhaseTime = now;
      }
      break;

    case REC_WAIT_FOUND:
      if (lineDetected && (now - recoveryPhaseTime >= RECOVERY_DEBOUNCE_MS)) {
        stopMotors();
        lineLostTime = 0;
        integral = 0;
        lastError = 0;
        filteredPos = (float)pos;
        robotState = STATE_RUNNING;
        showLine("RECOVERY OK", "", true);
        return;
      }
      break;
  }

  if (now - recoveryStart > 4000) {
    stopMotors();
    lineLostTime = 0;
    integral = 0;
    lastError = 0;
    robotState = STATE_RUNNING;
    showLine("REC TIMEOUT", "", true);
    return;
  }
  showLine("RECOVERY", "Spinning 180...");
}

// =================================================================
//  BACKGROUND: BOMB
// =================================================================
void updateBomb(unsigned long now) {
  if (!bombActive) return;
  unsigned long cycleElapsed = (now - bombLoopStart) % 3000;
  int displayVal = 3 - (int)(cycleElapsed / 750);
  if (displayVal < 0) displayVal = 0;

  const char colors[] = {'R', 'G', 'B'};
  setRGB(colors[(cycleElapsed / 200) % 3]);

  int beepInterval = map(cycleElapsed, 0, 2999, 500, 100);
  int beepFreq     = map(cycleElapsed, 0, 2999, 800, 2000);
  if (beepInterval < 80) beepInterval = 80;

  if (now - bombLastBeep >= (unsigned long)beepInterval) {
    bombLastBeep = now;
    buzzerTone(beepFreq);
  } else if (now - bombLastBeep >= 50) {
    buzzerOff();
  }
  showBigNumber("BOMB", displayVal);
}

// =================================================================
//  BACKGROUND: TONE PLAYBACK
// =================================================================
void updateTonePlayback(unsigned long now) {
  if (!toneActive) return;
  if (now >= toneEndTime) {
    toneActive = false;
    buzzerOff();
    return;
  }
  if (tonePhase == TONE_PLAYING) {
    if (now - toneStepStart >= MELODY_DUR[toneNoteIndex]) {
      buzzerOff();
      tonePhase = TONE_PAUSE;
      toneStepStart = now;
    }
  } else {
    if (now - toneStepStart >= MELODY_PAUSE[toneNoteIndex]) {
      toneNoteIndex++;
      if (toneNoteIndex >= MELODY_NOTE_COUNT) toneNoteIndex = 0;
      buzzerTone(MELODY_FREQ[toneNoteIndex]);
      tonePhase = TONE_PLAYING;
      toneStepStart = now;
    }
  }
}

// =================================================================
//  BACKGROUND: DIS:xxxx
// =================================================================
void updateDisplayMessage(unsigned long now) {
  if (!displayMsgActive) return;
  if (now >= displayMsgEndTime) {
    displayMsgActive = false;
  }
}

// =================================================================
//  MAIN DISPLAY UPDATE
// =================================================================
void updateMainDisplay(unsigned long now) {
  if (robotState != STATE_RUNNING) return;
  if (bombActive) return; // BOMB handles its own display
  if (displayMsgActive) {
    unsigned long remaining = (displayMsgEndTime - now) / 1000;
    showLine("MSG:", displayMsgText + " [" + String(remaining) + "s]");
    return;
  }
  long pos; bool seen; int active;
  readLinePosition(pos, seen, active);
  String mode = reverseActive ? "REV" : (followStraightMode ? "FLW" : "RUN");
  if (pendingTurn) mode += String(" T:") + pendingTurn;
  showLine(mode, "P:" + String(pos) + " A:" + String(active));
}

// =================================================================
//  BUTTON
// =================================================================
void checkButton() {
  unsigned long now = millis();
  if (now < BOOT_SETTLE_MS) return;

  bool reading = digitalRead(BTN_START);
  if (reading != buttonLastReading) {
    buttonLastDebounceTime = now;
  }
  if ((now - buttonLastDebounceTime) > BUTTON_DEBOUNCE_MS) {
    if (reading != buttonStableState) {
      buttonStableState = reading;
      if (buttonStableState == LOW) {
        if (now - buttonLastActionTime > BUTTON_ACTION_COOLDOWN_MS) {
          buttonLastActionTime = now;
          if (robotState == STATE_IDLE) {
            startRun();
          } else if (robotState == STATE_STOPPED) {
            startRun();
          } else {
            stopRun("Button press");
          }
        }
      }
    }
  }
  buttonLastReading = reading;
}

// =================================================================
//  RUN CONTROL
// =================================================================
void stopRun(const char *reason) {
  stopMotors();
  buzzerOff();
  setRGB('R');
  robotState = STATE_STOPPED;
  showLine("STOPPED", reason, true);
}

void startRun() {
  resetRunState();
  robotState = STATE_RUNNING;
  showLine("RUN STARTED", "", true);
  setRGB('O');
}

void resetRunState() {
  integral = 0;
  lastError = 0;
  filteredPos = (float)CENTER_POS;
  lineLostTime = 0;
  junctionDebounceCounter = 0;
  lastJunctionTime = 0;
  lastPIDTime = millis();
  reverseActive = false;
  followStraightMode = false;
  pendingTurn = 0;
  bombActive = false;
  toneActive = false;
  displayMsgActive = false;
  processedUIDCount = 0;
  buzzerOff();
  setRGB('O');
  stopMotors();
}

// =================================================================
//  PREFERENCES
// =================================================================
void loadPrefs() {
  prefs.begin("linefollow", true);
  for (int i = 0; i < 8; i++) {
    calMin[i] = prefs.getInt(("cmin" + String(i)).c_str(), 500);
    calMax[i] = prefs.getInt(("cmax" + String(i)).c_str(), 3500);
  }
  prefs.end();
}

void saveCalibration() {
  prefs.begin("linefollow", false);
  for (int i = 0; i < 8; i++) {
    prefs.putInt(("cmin" + String(i)).c_str(), calMin[i]);
    prefs.putInt(("cmax" + String(i)).c_str(), calMax[i]);
  }
  prefs.end();
}

// =================================================================
//  SETUP
// =================================================================
void setup() {
  // GPIO2 (strapping pin) LOW first
  pinMode(LED_G, OUTPUT); digitalWrite(LED_G, LOW);
  pinMode(LED_R, OUTPUT); digitalWrite(LED_R, LOW);
  pinMode(LED_B, OUTPUT); digitalWrite(LED_B, LOW);

  // Disable WiFi & BT for ADC2 reliability + autonomy rule
  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  Serial.println(F("LineFollower 2.0 — UID-Based RFID"));

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(REAR_IR_PIN, INPUT);  // Rear IR sensor (digital out)
  for (int i = 0; i < 8; i++) pinMode(SENSOR_PINS[i], INPUT);

  // Motor PWM
  ledcSetup(CH_IN1, PWM_FREQ, PWM_RES); ledcAttachPin(IN1, CH_IN1);
  ledcSetup(CH_IN2, PWM_FREQ, PWM_RES); ledcAttachPin(IN2, CH_IN2);
  ledcSetup(CH_IN3, PWM_FREQ, PWM_RES); ledcAttachPin(IN3, CH_IN3);
  ledcSetup(CH_IN4, PWM_FREQ, PWM_RES); ledcAttachPin(IN4, CH_IN4);
  stopMotors();

  // Buzzer PWM
  ledcSetup(BUZZER_LEDC_CH, 2000, 8);
  ledcAttachPin(BUZZER_PIN, BUZZER_LEDC_CH);
  buzzerOff();

  // OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("OLED init failed"));
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // RFID
  SPI.begin();
  rfid.PCD_Init();

  loadPrefs();

  showLine("Line Follower 2.0", "Hold BTN to calibrate", true);
  delay(1500);

  if (digitalRead(BTN_START) == LOW) {
    calibrateSensors();
  } else {
    showLine("Skipping calib", "Using saved values", true);
    delay(800);
  }

  robotState = STATE_IDLE;
  showLine("Press button", "to START run", true);

  buttonStableState = HIGH;
  buttonLastReading = HIGH;
  buttonLastActionTime = millis();
}

// =================================================================
//  MAIN LOOP
// =================================================================
void loop() {
  unsigned long now = millis();

  checkButton();

  if (robotState == STATE_IDLE) {
    showLine("Press button", "to START run");
    return;
  }

  if (robotState == STATE_STOPPED) {
    stopMotors();
    showLine("STOPPED", "Press BTN to restart");
    return;
  }

  checkRFID();

  updateBomb(now);
  updateTonePlayback(now);
  updateDisplayMessage(now);

  switch (robotState) {
    case STATE_RFID_DISPLAY:
      updateRfidDisplay(now);
      if (robotState == STATE_RFID_DISPLAY) {
        if (now - lastPIDTime >= PID_INTERVAL_MS) {
          lastPIDTime = now;
          lineFollowStep(now);
        }
      }
      break;

    case STATE_RUNNING:
      if (now - lastPIDTime >= PID_INTERVAL_MS) {
        lastPIDTime = now;
        lineFollowStep(now);
      }
      updateMainDisplay(now);
      break;

    case STATE_TASK_HALT:    updateTaskHalt(now);        break;
    case STATE_TASK_SEQ:     updateTaskSeq(now);         break;
    case STATE_TASK_ROTATE:  updateTaskRotate(now);      break;
    case STATE_TASK_TURN:    updateTaskTurn(now);        break;
    case STATE_DEAD_END_RECOVERY: updateDeadEndRecovery(now); break;
    default: break;
  }
}