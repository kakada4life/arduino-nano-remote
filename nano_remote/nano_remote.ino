#include <RF24.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// nRF24L01+ pins for Arduino Nano
#define CE_PIN 9
#define CSN_PIN 10
// SPI pins are fixed on Nano: MOSI=11, MISO=12, SCK=13

// ST7735S OLED pins
#define TFT_CS   7
#define TFT_DC   6
#define TFT_RST  5
#define TFT_BACKLIGHT 4

// Analog pins for joysticks/potentiometers
#define YAW_PIN A0         // Left stick Y
#define THROTTLE_PIN A1    // Left stick X (or 5K pot)
#define ROLL_PIN  A2       // Right stick Y
#define PITCH_PIN A3       // Right stick X

// Digital pins for switches
#define ARM_SWITCH_PIN 2   // Arm/Disarm switch
#define MODE_SWITCH_PIN 3  // Flight mode switch (Stabilize/Acro)
#define BUZZER_PIN 8       // Buzzer for alerts
#define LED_PIN A7         // Status LED (can use A6 or A7 as digital output)

// TEST MODE - Set to true to disable battery checks for testing
#define TEST_MODE false

// Physical switch for simulator mode toggle
#define SIM_SWITCH_PIN A4  // Simulator mode switch
bool simulatorMode = false;

// MSP (MultiWii Serial Protocol) for simulator communication
#define MSP_HEADER_SIZE 6
#define MSP_SET_RAW_RC 200

// Initialize components
RF24 radio(CE_PIN, CSN_PIN);
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

const byte address[6] = "DRONE";

// Enhanced data structure - MUST MATCH RECEIVER
struct ControlData {
  uint16_t throttle;     // 1000-2000 (2 bytes)
  uint16_t roll;         // 1000-2000 (2 bytes) 
  uint16_t pitch;        // 1000-2000 (2 bytes)
  uint16_t yaw;          // 1000-2000 (2 bytes)
  uint8_t armSwitch;     // 0 or 1 (1 byte)
  uint8_t mode;          // 0 or 1 (1 byte)
  uint8_t checksum;      // Checksum (1 byte)
} __attribute__((packed));

ControlData controlData;

// Calibration values for joysticks
struct JoystickCal {
  int minVal = 50;
  int centerVal = 512;
  int maxVal = 970;
  int deadzone = 25;
};

JoystickCal throttleCal, rollCal, pitchCal, yawCal;

// Variables
unsigned long lastTransmission = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastStatusCheck = 0;
unsigned long transmissionCount = 0;
unsigned long failedTransmissions = 0;
bool transmissionOK = true;
bool lowBattery = false;
float batteryVoltage = 0;
bool showingArmedMessage = false;
unsigned long armedMessageStartTime = 0;
unsigned long armedMessageDuration = 3000;
bool lastArmSwitchState = false;

void setup() {
  Serial.begin(115200);
  Serial.println("Arduino Nano Drone Controller v2.0");
  
  if (TEST_MODE) {
    Serial.println("*** TEST MODE ACTIVE ***");
  }
  
  // Initialize pins
  pinMode(SIM_SWITCH_PIN, INPUT_PULLUP);
  pinMode(ARM_SWITCH_PIN, INPUT_PULLUP);
  pinMode(MODE_SWITCH_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, HIGH);

  initSimulator();
  
  // Initialize OLED
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  tft.fillScreen(ST7735_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST7735_WHITE);
  tft.setCursor(0, 0);
  tft.print("Drone Controller");
  tft.setCursor(0, 10);
  tft.print("Nano v2.0 Init...");
  
  // Initialize nRF24L01+ if not in simulator mode
  if (!simulatorMode) {
    initRadio();
  }
  
  // Calibrate joysticks
  calibrateJoysticks();
  
  // Initialize control data with safe defaults
  initializeControlData();
  
  // Startup sequence
  startupSequence();
  
  tft.fillScreen(ST7735_BLACK);
  tft.setCursor(0, 0);
  tft.print("Controller Ready");
  delay(1000);
  
  Serial.println("Controller Ready!");
  Serial.print("ControlData size: ");
  Serial.print(sizeof(ControlData));
  Serial.println(" bytes");
}

void loop() {
  // Read all inputs
  readInputs();
  
  // Transmit data every 20ms (50Hz)
  if (millis() - lastTransmission >= 20) {
    transmitData();
    lastTransmission = millis();
  }
  
  // Update OLED every 50ms
  if (millis() - lastDisplayUpdate >= 50) {
    updateDisplay();
    lastDisplayUpdate = millis();
  }
  
  // Status checks every 500ms
  if (millis() - lastStatusCheck >= 500) {
    statusChecks();
    lastStatusCheck = millis();
  }
  
  // Handle serial commands
  handleSerialCommands();
}

void initRadio() {
  Serial.println("Initializing nRF24L01+...");
  
  if (!radio.begin()) {
    Serial.println("Radio hardware not responding!");
    tft.fillScreen(ST7735_BLACK);
    tft.setCursor(0, 0);
    tft.print("Radio Error!");
    tft.setCursor(0, 10);
    tft.print("Check wiring");
    while (1) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      tone(BUZZER_PIN, 1000, 100);
      delay(500);
    }
  }
  
  radio.openWritingPipe(address);
  radio.setChannel(76);
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_250KBPS);
  radio.setAutoAck(true);
  radio.setCRCLength(RF24_CRC_16);
  radio.setRetries(15, 15);
  radio.powerUp();
  delay(5);
  radio.stopListening();

  Serial.println("nRF24L01+ initialized successfully!");
}

void initializeControlData() {
  controlData.throttle = 1000;
  controlData.roll = 1500;
  controlData.pitch = 1500;
  controlData.yaw = 1500;
  controlData.armSwitch = 0;
  controlData.mode = 0;
  controlData.checksum = 0;
}

void calibrateJoysticks() {
  Serial.println("Starting joystick calibration...");
  tft.fillScreen(ST7735_BLACK);
  tft.setCursor(0, 0);
  tft.print("Calibration");
  tft.setCursor(0, 10);
  tft.print("Center ROLL/PITCH!");
  tft.setCursor(0, 20);
  tft.print("Throttle to MIN!");
  
  for (int i = 3; i > 0; i--) {
    delay(1000);
    tft.setCursor(100, 10);
    tft.print(i);
    tft.print("  ");
    tone(BUZZER_PIN, 1000, 100);
  }
  
  // Read center positions
  long throttleSum = 0, rollSum = 0, pitchSum = 0, yawSum = 0;
  int samples = 50;
  
  for (int i = 0; i < samples; i++) {
    throttleSum += analogRead(THROTTLE_PIN);
    rollSum += analogRead(ROLL_PIN);
    pitchSum += analogRead(PITCH_PIN);
    yawSum += analogRead(YAW_PIN);
    delay(20);
  }
  
  throttleCal.minVal = throttleSum / samples;
  throttleCal.centerVal = 512;
  
  rollCal.centerVal = rollSum / samples;
  pitchCal.centerVal = pitchSum / samples;
  yawCal.centerVal = yawSum / samples;
  
  tft.fillScreen(ST7735_BLACK);
  tft.setCursor(0, 0);
  tft.print("Move ALL sticks");
  tft.setCursor(0, 10);
  tft.print("to extremes!");
  tft.setCursor(0, 20);
  tft.print("Throttle to MAX!");
  
  rollCal.minVal = rollCal.centerVal;
  rollCal.maxVal = rollCal.centerVal;
  pitchCal.minVal = pitchCal.centerVal;
  pitchCal.maxVal = pitchCal.centerVal;
  yawCal.minVal = yawCal.centerVal;
  yawCal.maxVal = yawCal.centerVal;
  throttleCal.maxVal = throttleCal.minVal;
  
  unsigned long calibrationStart = millis();
  while (millis() - calibrationStart < 5000) {
    int throttle = analogRead(THROTTLE_PIN);
    int roll = analogRead(ROLL_PIN);
    int pitch = analogRead(PITCH_PIN);
    int yaw = analogRead(YAW_PIN);
    
    if (throttle > throttleCal.maxVal) throttleCal.maxVal = throttle;
    
    if (roll < rollCal.minVal) rollCal.minVal = roll;
    if (pitch < pitchCal.minVal) pitchCal.minVal = pitch;
    if (yaw < yawCal.minVal) yawCal.minVal = yaw;
    
    if (roll > rollCal.maxVal) rollCal.maxVal = roll;
    if (pitch > pitchCal.maxVal) pitchCal.maxVal = pitch;
    if (yaw > yawCal.maxVal) yawCal.maxVal = yaw;
    
    unsigned long elapsed = millis() - calibrationStart;
    if (elapsed % 1000 < 100) {
      tft.setCursor(120, 10);
      tft.print((5000 - elapsed) / 1000);
      tft.print("  ");
    }
    
    delay(50);
  }
  
  Serial.println("Calibration complete!");
  Serial.print("Throttle: ");
  Serial.print(throttleCal.minVal);
  Serial.print(" - ");
  Serial.println(throttleCal.maxVal);
  
  tone(BUZZER_PIN, 2000, 300);
}

void readInputs() {
  int throttleRaw = analogRead(THROTTLE_PIN);
  int rollRaw = analogRead(ROLL_PIN);
  int pitchRaw = analogRead(PITCH_PIN);
  int yawRaw = analogRead(YAW_PIN);
  
  controlData.roll = mapWithDeadzone(rollRaw, rollCal, true);
  controlData.pitch = mapWithDeadzone(pitchRaw, pitchCal, true);
  controlData.yaw = mapWithDeadzone(yawRaw, yawCal, true);
  controlData.throttle = mapWithDeadzone(throttleRaw, throttleCal, false);
  
  // Read switches with debouncing
  static bool lastArmState = false;
  static bool lastModeState = false;
  static unsigned long lastSwitchRead = 0;
  
  if (millis() - lastSwitchRead > 50) {
    bool currentArmState = !digitalRead(ARM_SWITCH_PIN);
    bool currentModeState = !digitalRead(MODE_SWITCH_PIN);
    
    controlData.armSwitch = currentArmState;
    controlData.mode = currentModeState;
    
    if (currentArmState != lastArmState) {
      Serial.print("ARM switch: ");
      Serial.println(currentArmState ? "ON" : "OFF");
      lastArmState = currentArmState;
    }
    if (currentModeState != lastModeState) {
      Serial.print("MODE switch: ");
      Serial.println(currentModeState ? "ACRO" : "STABILIZE");
      lastModeState = currentModeState;
    }
    
    lastSwitchRead = millis();
  }
  
  // Battery voltage (A5 with voltage divider)
  int batteryRaw = analogRead(A5);
  batteryVoltage = (batteryRaw * 5.0 / 1023.0) * 2.5;
  
  // Calculate checksum
  controlData.checksum = calculateChecksum((uint8_t*)&controlData, sizeof(controlData) - 1);
}

int mapWithDeadzone(int value, JoystickCal cal, bool useCenter) {
  value = constrain(value, cal.minVal, cal.maxVal);
  
  if (useCenter) {
    if (abs(value - cal.centerVal) < cal.deadzone) {
      return 1500;
    }
    
    if (value < cal.centerVal) {
      return map(value, cal.minVal, cal.centerVal - cal.deadzone, 1000, 1500);
    } else {
      return map(value, cal.centerVal + cal.deadzone, cal.maxVal, 1500, 2000);
    }
  } else {
    return map(value, cal.minVal, cal.maxVal, 1000, 2000);
  }
}

uint8_t calculateChecksum(uint8_t* data, size_t length) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < length; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

void transmitData() {
  checkSimulatorSwitch();
  
  if (simulatorMode) {
    sendSimulatorData();
    transmissionOK = true;
    digitalWrite(LED_PIN, HIGH);
    transmissionCount++;
  } else {
    if (!validateControlData()) {
      Serial.println("Invalid control data");
      return;
    }
    
    transmissionCount++;
    bool result = radio.write(&controlData, sizeof(ControlData));
    
    if (result) {
      transmissionOK = true;
      digitalWrite(LED_PIN, HIGH);
    } else {
      transmissionOK = false;
      failedTransmissions++;
      digitalWrite(LED_PIN, LOW);
      
      if (failedTransmissions % 25 == 0) {
        Serial.print("TX failed! ");
        Serial.print(failedTransmissions);
        Serial.print("/");
        Serial.println(transmissionCount);
      }
    }
  }
}

bool validateControlData() {
  return (controlData.throttle >= 1000 && controlData.throttle <= 2000 &&
          controlData.roll >= 1000 && controlData.roll <= 2000 &&
          controlData.pitch >= 1000 && controlData.pitch <= 2000 &&
          controlData.yaw >= 1000 && controlData.yaw <= 2000 &&
          (controlData.armSwitch == 0 || controlData.armSwitch == 1) &&
          (controlData.mode == 0 || controlData.mode == 1));
}

void checkArmSwitchChange() {
  bool currentArmState = (controlData.armSwitch == 1);
  
  if (currentArmState && !lastArmSwitchState) {
    showingArmedMessage = true;
    armedMessageStartTime = millis();
    Serial.println("DRONE ARMED!");
  }
  else if (!currentArmState && lastArmSwitchState) {
    showingArmedMessage = false;
    Serial.println("DRONE DISARMED!");
  }
  
  if (showingArmedMessage && (millis() - armedMessageStartTime >= armedMessageDuration)) {
    showingArmedMessage = false;
  }
  
  lastArmSwitchState = currentArmState;
}

void updateDisplay() {
  if (showingArmedMessage) {
    showBriefArmedMessage();
  } else {
    showNormalDisplay();
  }
}

void showBriefArmedMessage() {
  static unsigned long lastArmedRefresh = 0;
  
  if (millis() - lastArmedRefresh >= 100) {
    tft.fillScreen(ST7735_RED);
    
    bool blink = (millis() / 300) % 2;
    tft.setTextSize(4);
    tft.setTextColor(blink ? ST7735_WHITE : ST7735_YELLOW);
    tft.setCursor(5, 40);
    tft.print("ARMED");
    
    unsigned long remaining = armedMessageDuration - (millis() - armedMessageStartTime);
    tft.setTextSize(2);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(30, 90);
    tft.print((remaining / 1000) + 1);
    
    tft.setTextSize(2);
    tft.setTextColor(ST7735_YELLOW);
    tft.setCursor(15, 115);
    tft.print(controlData.mode ? "ACRO MODE" : "STAB MODE");
    
    tft.setTextSize(1);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(25, 145);
    tft.print("DRONE IS ARMED!");
    
    lastArmedRefresh = millis();
  }
}

void showNormalDisplay() {
  static unsigned long lastNormalRefresh = 0;
  
  if (millis() - lastNormalRefresh >= 100) {
    tft.fillScreen(simulatorMode ? ST7735_BLUE : ST7735_BLACK);
    
    tft.setTextSize(2);
    tft.setTextColor(ST7735_CYAN);
    tft.setCursor(5, 5);
    if (simulatorMode) {
      tft.print("SIM MODE");
    } else {
      tft.print("DRONE RC");
    }
    
    tft.setTextSize(1);
    if (controlData.armSwitch == 1) {
      tft.setTextColor(ST7735_RED);
      tft.setCursor(105, 8);
      tft.print("ARMED");
      tft.setCursor(105, 18);
      tft.print(controlData.mode ? "ACRO" : "STAB");
    } else {
      tft.setTextColor(ST7735_GREEN);
      tft.setCursor(105, 13);
      tft.print("DISARMED");
    }
    
    tft.setTextSize(2);
    
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(5, 35);
    tft.print("THR:");
    tft.setTextColor(controlData.armSwitch ? ST7735_RED : ST7735_GREEN);
    tft.print(controlData.throttle);
     
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(5, 55);
    tft.print("ROL:");
    tft.setTextColor(ST7735_GREEN);
    tft.print(controlData.roll);
    
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(5, 75);
    tft.print("PIT:");
    tft.setTextColor(ST7735_GREEN);
    tft.print(controlData.pitch);
    
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(5, 95);
    tft.print("YAW:");
    tft.setTextColor(ST7735_GREEN);
    tft.print(controlData.yaw);

    tft.setTextSize(2);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(5, 115);
    tft.print("BAT:");
    if (lowBattery) {
      tft.setTextColor(ST7735_RED);
    } else if (batteryVoltage > 12.0) {
      tft.setTextColor(ST7735_GREEN);
    } else {
      tft.setTextColor(ST7735_YELLOW);
    }
    tft.print(batteryVoltage, 1);
    tft.print("V");
    
    tft.setTextSize(2);
    tft.setTextColor(ST7735_YELLOW);
    tft.setCursor(5, 135);
    tft.print("MODE:");
    tft.print(controlData.mode ? "ACRO" : "STAB");
    
    tft.setTextSize(1);
    tft.setCursor(5, 155);
    tft.setTextColor(transmissionOK ? ST7735_GREEN : ST7735_RED);
    if (simulatorMode) {
      tft.print("SIM:OK");
    } else {
      tft.print("TX:");
      tft.print(transmissionOK ? "OK" : "FAIL");
    }
    
    tft.setCursor(50, 155);
    tft.setTextColor(ST7735_CYAN);
    if (simulatorMode) {
      tft.print("USB");
    } else {
      float successRate = transmissionCount > 0 ? 
                         ((float)(transmissionCount - failedTransmissions) / transmissionCount * 100) : 100;
      tft.print(successRate, 0);
      tft.print("%");
    }
    
    lastNormalRefresh = millis();
  }
}

void statusChecks() {
  if (!TEST_MODE && batteryVoltage < 10.5 && batteryVoltage > 5.0) {
    if (!lowBattery) {
      lowBattery = true;
      Serial.print("LOW BATTERY: ");
      Serial.print(batteryVoltage);
      Serial.println("V");
    }
    tone(BUZZER_PIN, 2000, 100);
  } else {
    lowBattery = false;
  }
  
  if (!transmissionOK) {
    tone(BUZZER_PIN, 500, 100);
  }
  
  static unsigned long lastStatusPrint = 0;
  if (millis() - lastStatusPrint > 10000) {
    float successRate = transmissionCount > 0 ? 
                       ((float)(transmissionCount - failedTransmissions) / transmissionCount * 100) : 100;
    Serial.print("Status - TX Success: ");
    Serial.print(successRate);
    Serial.print("% Battery: ");
    Serial.print(batteryVoltage);
    Serial.println("V");
    lastStatusPrint = millis();
  }
}

void handleSerialCommands() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toLowerCase();
    
    if (command == "status") {
      printDetailedStatus();
    } else if (command == "calibrate") {
      calibrateJoysticks();
    } else if (command == "reset") {
      resetStats();
    } else if (command == "help") {
      printHelp();
    }
  }
}

void printDetailedStatus() {
  Serial.println("\n=== Controller Status ===");
  Serial.print("Throttle: "); Serial.print(controlData.throttle);
  Serial.print(" | Roll: "); Serial.print(controlData.roll);
  Serial.print(" | Pitch: "); Serial.print(controlData.pitch);
  Serial.print(" | Yaw: "); Serial.println(controlData.yaw);
  Serial.print("ARM: "); Serial.print(controlData.armSwitch ? "ON" : "OFF");
  Serial.print(" | MODE: "); Serial.println(controlData.mode ? "ACRO" : "STABILIZE");
  Serial.print("Battery: "); Serial.print(batteryVoltage); Serial.println("V");
  float successRate = transmissionCount > 0 ? 
                     ((float)(transmissionCount - failedTransmissions) / transmissionCount * 100) : 100;
  Serial.print("TX: "); Serial.print(successRate); Serial.println("% success");
  Serial.println("========================\n");
}

void resetStats() {
  transmissionCount = 0;
  failedTransmissions = 0;
  Serial.println("Statistics reset!");
}

void printHelp() {
  Serial.println("\n=== Available Commands ===");
  Serial.println("status    - Show detailed status");
  Serial.println("calibrate - Recalibrate joysticks");
  Serial.println("reset     - Reset statistics");
  Serial.println("help      - Show this help");
  Serial.println("==========================\n");
}

void startupSequence() {
  Serial.println("Starting initialization...");
  
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    tone(BUZZER_PIN, 1000 + (i * 200), 200);
    delay(300);
    digitalWrite(LED_PIN, LOW);
    delay(200);
  }
  
  tone(BUZZER_PIN, 2000, 500);
  delay(500);
  
  Serial.println("Startup complete!");
}

void initSimulator() {
  pinMode(SIM_SWITCH_PIN, INPUT_PULLUP);
  simulatorMode = !digitalRead(SIM_SWITCH_PIN);
  
  if (simulatorMode) {
    Serial.println("=== SIMULATOR MODE ===");
    
    tft.fillScreen(ST7735_BLUE);
    tft.setTextSize(2);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(10, 30);
    tft.print("SIMULATOR");
    tft.setCursor(30, 50);
    tft.print("MODE");
    delay(2000);
  } else {
    Serial.println("=== REAL FLIGHT MODE ===");
  }
}

void checkSimulatorSwitch() {
  static bool lastSwitchState = false;
  static unsigned long lastSwitchCheck = 0;
  
  if (millis() - lastSwitchCheck > 50) {
    bool currentSwitchState = !digitalRead(SIM_SWITCH_PIN);
    
    if (currentSwitchState != lastSwitchState) {
      simulatorMode = currentSwitchState;
      
      if (simulatorMode) {
        Serial.println("*** SIMULATOR MODE ***");
      } else {
        Serial.println("*** RADIO MODE ***");
      }
      
      lastSwitchState = currentSwitchState;
    }
    lastSwitchCheck = millis();
  }
}

void sendSimulatorData() {
  if (Serial) {
    uint8_t buffer[22];
    
    buffer[0] = '$';
    buffer[1] = 'M';
    buffer[2] = '<';
    buffer[3] = 16;
    buffer[4] = MSP_SET_RAW_RC;
    
    uint16_t channels[8] = {
      controlData.roll,
      controlData.pitch,
      controlData.throttle,
      controlData.yaw,
      controlData.armSwitch ? 2000 : 1000,
      controlData.mode ? 2000 : 1000,
      1500,  // Aux3 (center)
      1500   // Aux4 (center)
    };
    
    for (int i = 0; i < 8; i++) {
      buffer[5 + i*2] = channels[i] & 0xFF;
      buffer[6 + i*2] = (channels[i] >> 8) & 0xFF;
    }
    
    uint8_t checksum = buffer[3] ^ buffer[4];
    for (int i = 5; i < 21; i++) {
      checksum ^= buffer[i];
    }
    buffer[21] = checksum;
    
    Serial.write(buffer, 22);
  }
}
