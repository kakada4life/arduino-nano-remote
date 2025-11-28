#include <SPI.h>
#include <RF24.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// nRF24L01+ PA+LNA pins for Arduino Mega
#define CE_PIN 9
#define CSN_PIN 10

// ST7735S OLED pins
#define TFT_CS   7
#define TFT_DC   6
#define TFT_RST  5
#define TFT_BACKLIGHT 4

// Analog pins for joysticks/potentiometers
#define YAW_PIN A0    // Left stick Y
#define THROTTLE_PIN A1         // Left stick X
#define ROLL_PIN  A2       // Right stick Y
#define PITCH_PIN A3        // Right stick X
//#define AUX1_PIN A4        // Auxiliary channel 1
//#define AUX2_PIN A5        // Auxiliary channel 2

// Digital pins for switches
#define ARM_SWITCH_PIN 2   // Arm/Disarm switch
#define MODE_SWITCH_PIN 3  // Flight mode switch (Stabilize/Acro)
#define BUZZER_PIN 8      // Buzzer for alerts
#define LED_PIN A7      // Status LED

// TEST MODE - Set to true to disable battery checks for testing
#define TEST_MODE false
// Physical switch for simulator mode toggle
#define SIM_SWITCH_PIN A4  // Use any available GPIO pin
bool simulatorMode = false;  // Dynamic simulator mode

// MSP (MultiWii Serial Protocol) for simulator communication
#define MSP_HEADER_SIZE 6
#define MSP_SET_RAW_RC 200
#define MSP_ATTITUDE 108
#define MSP_ALTITUDE 109
#define MSP_RAW_IMU 102

// Initialize components
RF24 radio(CE_PIN, CSN_PIN);
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

const byte address[6] = "DRONE";  // Same address as drone

// Enhanced data structure to match drone receiver - MUST BE IDENTICAL
struct ControlData {
  uint16_t throttle;     // 1000-2000 (2 bytes)
  uint16_t roll;         // 1000-2000 (2 bytes) 
  uint16_t pitch;        // 1000-2000 (2 bytes)
  uint16_t yaw;          // 1000-2000 (2 bytes)
  uint8_t armSwitch;     // 0 or 1 (1 byte)
  uint8_t mode;          // 0 or 1 (1 byte)
  uint16_t aux1;         // 1000-2000 (2 bytes)
  uint16_t aux2;         // 1000-2000 (2 bytes)
  uint8_t checksum;      // Checksum (1 byte)
} __attribute__((packed)); // Force tight packing - IMPORTANT!

ControlData controlData;

// Simulator communication structure
struct SimulatorData {
  // Inputs from simulator (replaces radio data)
  uint16_t channels[8];  // Roll, Pitch, Throttle, Yaw, Aux1-4
  bool armed;
  uint8_t mode;
  
  // Outputs to simulator (sensor data)
  float roll, pitch, yaw;
  float rollRate, pitchRate, yawRate;
  float altitude;
  uint16_t motorOutputs[4];
} simData;


// Calibration values for joysticks
struct JoystickCal {
  int minVal = 50;      // Better default minimum
  int centerVal = 512;
  int maxVal = 970;     // Better default maximum  
  int deadzone = 25;    // Slightly larger deadzone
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
unsigned long armedMessageDuration = 3000;  // Show for 3 seconds
bool lastArmSwitchState = false;


// Menu system
int currentMenu = 0;
bool buttonPressed = false;
unsigned long lastButtonPress = 0;

void setup() {
  Serial.begin(115200);
  Serial.println("Arduino Mega Drone Controller v2.0 Starting...");
  
  if (TEST_MODE) {
    Serial.println("*** TEST MODE ACTIVE ***");
    Serial.println("*** Battery checks disabled for testing ***");
  }
  
  // Initialize pins
  pinMode(SIM_SWITCH_PIN, INPUT_PULLUP);
  pinMode(ARM_SWITCH_PIN, INPUT_PULLUP);
  pinMode(MODE_SWITCH_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, HIGH);  // Turn on backlight

  initSimulator();
  
  // Initialize OLED
  tft.initR(INITR_BLACKTAB);  // Initialize ST7735S chip, black tab
  tft.setRotation(1);         // Landscape orientation
  tft.fillScreen(ST7735_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST7735_WHITE);
  tft.setCursor(0, 0);
  tft.print("Drone Controller");
  tft.setCursor(0, 10);
  tft.print("v2.0 Init...");
  
  // Initialize nRF24L01+ PA+LNA
  if (!simulatorMode) {
    // Only initialize radio in real flight mode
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
  Serial.println("Commands: 'status', 'calibrate', 'test'");

  Serial.print("ControlData size: ");
  Serial.print(sizeof(ControlData));
  Serial.println(" bytes");
}

// Replace your loop() function with this modified version
void loop() {
  // Read all inputs
  readInputs();
  
  // Transmit data every 20ms (50Hz)
  if (millis() - lastTransmission >= 20) {
    transmitData();
    lastTransmission = millis();
  }
  
  // Update OLED - faster refresh when armed for real-time throttle display
  if (millis() - lastDisplayUpdate >= 50) {
    updateDisplay();
    lastDisplayUpdate = millis();
  }
  
  // Status checks every 500ms
  if (millis() - lastStatusCheck >= 500) {
    statusChecks();
    lastStatusCheck = millis();
  }
  
  // Handle menu navigation (simplified now)
  //handleMenu();
  
  // Handle serial commands
  handleSerialCommands();
}

void initRadio() {
  Serial.println("Initializing nRF24L01+ PA+LNA...");
  Serial.println("=== DETAILED RADIO DIAGNOSTICS ===");
  
  // Check CE and CSN pins
  Serial.print("CE Pin: ");
  Serial.println(CE_PIN);
  Serial.print("CSN Pin: ");
  Serial.println(CSN_PIN);
  
  // Test CE pin
  pinMode(CE_PIN, OUTPUT);
  digitalWrite(CE_PIN, LOW);
  Serial.println("CE pin set LOW");
  delay(100);
  
  // Test CSN pin
  pinMode(CSN_PIN, OUTPUT);
  digitalWrite(CSN_PIN, HIGH);
  Serial.println("CSN pin set HIGH");
  delay(100);
  
  // Try to initialize
  Serial.println("Calling radio.begin()...");
  bool result = radio.begin();
  
  Serial.print("radio.begin() returned: ");
  Serial.println(result ? "TRUE (success)" : "FALSE (failed)");
  
  if (!result) {
    Serial.println("\n=== TROUBLESHOOTING INFO ===");
    Serial.println("Module is NOT responding. Check:");
    Serial.println("1. VCC = 3.3V (measure at module pin)");
    Serial.println("2. GND connected");
    Serial.println("3. CE connected to pin 11");
    Serial.println("4. CSN connected to pin 12");
    Serial.println("5. MOSI connected to pin 51");
    Serial.println("6. MISO connected to pin 50");
    Serial.println("7. SCK connected to pin 52");
    Serial.println("8. 10µF capacitor on module VCC/GND");
    Serial.println("\nTrying alternate initialization...");
    
    // Try power cycle
    digitalWrite(CE_PIN, LOW);
    delay(100);
    digitalWrite(CE_PIN, HIGH);
    delay(100);
    digitalWrite(CE_PIN, LOW);
    delay(100);
    
    if (radio.begin()) {
      Serial.println("SUCCESS after power cycle!");
    } else {
      Serial.println("Still failed after power cycle");
      
      // Continue with error display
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
  }
  
  // If we get here, radio initialized successfully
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
  // Initialize with safe default values
  controlData.throttle = 1000;    // Minimum throttle
  controlData.roll = 1500;        // Center
  controlData.pitch = 1500;       // Center  
  controlData.yaw = 1500;         // Center
  controlData.armSwitch = 0;      // Disarmed (was false)
  controlData.mode = 0;           // Stabilize mode (was false)
  controlData.aux1 = 1000;        // Minimum
  controlData.aux2 = 1000;        // Minimum
  controlData.checksum = 0;       // Will be calculated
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
  
  // Give user time to position sticks
  for (int i = 3; i > 0; i--) {
    delay(1000);
    tft.setCursor(100, 10);
    tft.print(i);
    tft.print("  ");
    tone(BUZZER_PIN, 1000, 100);
  }
  
  // Read center positions for PS2 sticks and minimum for throttle
  long throttleSum = 0, rollSum = 0, pitchSum = 0, yawSum = 0;
  int samples = 50;
  
  for (int i = 0; i < samples; i++) {
    throttleSum += analogRead(THROTTLE_PIN);
    rollSum += analogRead(ROLL_PIN);
    pitchSum += analogRead(PITCH_PIN);
    yawSum += analogRead(YAW_PIN);
    delay(20);
  }
  
  // For 5K throttle pot - this reading should be the MINIMUM position
  throttleCal.minVal = throttleSum / samples;
  throttleCal.centerVal = 512; // Not used for throttle, but set to middle anyway
  
  // For PS2 sticks - these are center positions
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
  
  // Reset min/max values for PS2 sticks
  rollCal.minVal = rollCal.centerVal;
  rollCal.maxVal = rollCal.centerVal;
  pitchCal.minVal = pitchCal.centerVal;
  pitchCal.maxVal = pitchCal.centerVal;
  yawCal.minVal = yawCal.centerVal;
  yawCal.maxVal = yawCal.centerVal;
  
  // For throttle, we already have min, just need max
  throttleCal.maxVal = throttleCal.minVal;
  
  // Find min/max values over 5 seconds
  unsigned long calibrationStart = millis();
  while (millis() - calibrationStart < 5000) {
    int throttle = analogRead(THROTTLE_PIN);
    int roll = analogRead(ROLL_PIN);
    int pitch = analogRead(PITCH_PIN);
    int yaw = analogRead(YAW_PIN);
    
    // Update throttle max only (min was set earlier)
    if (throttle > throttleCal.maxVal) throttleCal.maxVal = throttle;
    
    // Update PS2 stick min/max values
    if (roll < rollCal.minVal) rollCal.minVal = roll;
    if (pitch < pitchCal.minVal) pitchCal.minVal = pitch;
    if (yaw < yawCal.minVal) yawCal.minVal = yaw;
    
    if (roll > rollCal.maxVal) rollCal.maxVal = roll;
    if (pitch > pitchCal.maxVal) pitchCal.maxVal = pitch;
    if (yaw > yawCal.maxVal) yawCal.maxVal = yaw;
    
    // Show countdown
    unsigned long elapsed = millis() - calibrationStart;
    if (elapsed % 1000 < 100) {
      tft.setCursor(120, 10);
      tft.print((5000 - elapsed) / 1000);
      tft.print("  ");
    }
    
    delay(50);
  }
  
  // Validation and results same as before...
  Serial.println("Calibration complete!");
  Serial.print("Throttle (5K pot): ");
  Serial.print(throttleCal.minVal);
  Serial.print(" - ");
  Serial.println(throttleCal.maxVal);
  // ... rest of serial output
  
  tone(BUZZER_PIN, 2000, 300);
}
void readInputs() {
  // Read analog sticks
  int throttleRaw = analogRead(THROTTLE_PIN);
  int rollRaw = analogRead(ROLL_PIN);
  int pitchRaw = analogRead(PITCH_PIN);
  int yawRaw = analogRead(YAW_PIN);
//  int aux1Raw = analogRead(AUX1_PIN);
//  int aux2Raw = analogRead(AUX2_PIN);
  
  // Map roll, pitch, yaw normally (spring-centered PS2 sticks)
  controlData.roll = mapWithDeadzone(rollRaw, rollCal, true);
  controlData.pitch = mapWithDeadzone(pitchRaw, pitchCal, true);
  controlData.yaw = mapWithDeadzone(yawRaw, yawCal, true);
  
  // MODIFIED: Direct throttle mapping for 5K potentiometer (no centering, no exponential)
  // 5K pot should give smooth 0-1023 range when wired properly
  controlData.throttle = mapWithDeadzone(throttleRaw, throttleCal, false); // false = no center deadzone
  
  // Auxiliary channels (simple mapping)
//  controlData.aux1 = constrain(map(aux1Raw, 0, 1023, 1000, 2000), 1000, 2000);
//  controlData.aux2 = constrain(map(aux2Raw, 0, 1023, 1000, 2000), 1000, 2000);

  // Read switches (with debouncing) - rest of function stays the same
  static bool lastArmState = false;
  static bool lastModeState = false;
  static unsigned long lastSwitchRead = 0;
  
  if (millis() - lastSwitchRead > 50) {
    bool currentArmState = !digitalRead(ARM_SWITCH_PIN);
    bool currentModeState = !digitalRead(MODE_SWITCH_PIN);
    
    controlData.armSwitch = currentArmState;
    controlData.mode = currentModeState;
    
    // Log switch changes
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
  
  // Battery voltage (assuming voltage divider on A6)
  int batteryRaw = analogRead(A5);
  batteryVoltage = (batteryRaw * 5.0 / 1023.0) * 2.905;
  
  // Calculate and set checksum - MUST BE THE LAST THING BEFORE TRANSMISSION
  controlData.checksum = calculateChecksum((uint8_t*)&controlData, sizeof(controlData) - 1);
}

int mapWithDeadzone(int value, JoystickCal cal, bool useCenter) {
  // Constrain input to valid range
  value = constrain(value, cal.minVal, cal.maxVal);
  
  if (useCenter) {
    // Apply deadzone around center for roll/pitch/yaw
    if (abs(value - cal.centerVal) < cal.deadzone) {
      return 1500; // Return exact center
    }
    
    // Map to 1000-2000 range with center at 1500
    if (value < cal.centerVal) {
      return map(value, cal.minVal, cal.centerVal - cal.deadzone, 1000, 1500);
    } else {
      return map(value, cal.centerVal + cal.deadzone, cal.maxVal, 1500, 2000);
    }
  } else {
    // For throttle - map full range without center deadzone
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
  // Check for mode changes first
  checkSimulatorSwitch();
  
  if (simulatorMode) {
    // Send data to simulator via USB/Serial
    sendSimulatorData();
    transmissionOK = true; // Assume success for simulator mode
    digitalWrite(LED_PIN, HIGH);
    transmissionCount++;
  } else {
    // Original radio transmission code
    if (!validateControlData()) {
      Serial.println("Invalid control data - not transmitting");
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
        Serial.print("Transmission failed! ");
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
          controlData.aux1 >= 1000 && controlData.aux1 <= 2000 &&
          controlData.aux2 >= 1000 && controlData.aux2 <= 2000) &&
          (controlData.armSwitch == 0 || controlData.armSwitch == 1) &&
          (controlData.mode == 0 || controlData.mode == 1);
}

// New function to detect arm switch changes
void checkArmSwitchChange() {
  bool currentArmState = (controlData.armSwitch == 1);
  
  // Check if arm switch just changed to ON
  if (currentArmState && !lastArmSwitchState) {
    // Just armed - start showing armed message
    showingArmedMessage = true;
    armedMessageStartTime = millis();
    Serial.println("DRONE ARMED!");
  }
  // Check if arm switch just changed to OFF
  else if (!currentArmState && lastArmSwitchState) {
    // Just disarmed - stop showing armed message immediately
    showingArmedMessage = false;
    Serial.println("DRONE DISARMED!");
  }
  
  // Check if armed message timeout has expired
  if (showingArmedMessage && (millis() - armedMessageStartTime >= armedMessageDuration)) {
    showingArmedMessage = false;
  }
  
  lastArmSwitchState = currentArmState;
}

// Replace your updateDisplay() function
void updateDisplay() {
  // Show armed message if we're in the brief display period
  if (showingArmedMessage) {
    showBriefArmedMessage();
  } else {
    // Show normal display (with armed indicator if currently armed)
    showNormalDisplay();
  }
}

// Brief armed message display (shows for a few seconds)
void showBriefArmedMessage() {
  static unsigned long lastArmedRefresh = 0;
  
  // Refresh every 100ms for smooth blinking
  if (millis() - lastArmedRefresh >= 100) {
    tft.fillScreen(ST7735_RED);  // Red background
    
    // Large blinking ARMED text
    bool blink = (millis() / 300) % 2;  // Blink every 300ms
    tft.setTextSize(4);
    tft.setTextColor(blink ? ST7735_WHITE : ST7735_YELLOW);
    tft.setCursor(5, 40);
    tft.print("ARMED");
    
    // Show countdown timer
    unsigned long remaining = armedMessageDuration - (millis() - armedMessageStartTime);
    tft.setTextSize(2);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(30, 90);
    tft.print((remaining / 1000) + 1);  // Show seconds remaining
    
    // Flight mode
    tft.setTextSize(2);
    tft.setTextColor(ST7735_YELLOW);
    tft.setCursor(15, 115);
    tft.print(controlData.mode ? "ACRO MODE" : "STAB MODE");
    
    // Warning at bottom
    tft.setTextSize(1);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(25, 145);
    tft.print("DRONE IS ARMED!");
    
    lastArmedRefresh = millis();
  }
}

// Normal display (default view)
// Replace your showNormalDisplay() function with this version
void showNormalDisplay() {
  static unsigned long lastNormalRefresh = 0;
  
  if (millis() - lastNormalRefresh >= 100) {
    tft.fillScreen(simulatorMode ? ST7735_BLUE : ST7735_BLACK);
    
    // Title bar with mode indication
    tft.setTextSize(2);
    tft.setTextColor(ST7735_CYAN);
    tft.setCursor(5, 5);
    if (simulatorMode) {
      tft.print("SIM MODE");
    } else {
      tft.print("DRONE RC");
    }
    
    // Armed status indicator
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
    
    // Control values (same as before)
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

    // Battery Status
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
    
    // Flight Mode
    tft.setTextSize(2);
    tft.setTextColor(ST7735_YELLOW);
    tft.setCursor(5, 135);
    tft.print("MODE:");
    tft.print(controlData.mode ? "ACRO" : "STAB");
    
    // Status at bottom
    tft.setTextSize(1);
    
    // Connection status
    tft.setCursor(5, 155);
    tft.setTextColor(transmissionOK ? ST7735_GREEN : ST7735_RED);
    if (simulatorMode) {
      tft.print("SIM:OK");
    } else {
      tft.print("TX:");
      tft.print(transmissionOK ? "OK" : "FAIL");
    }
    
    // Success rate or mode indicator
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
  // Check battery voltage (disabled in test mode)
  if (!TEST_MODE && batteryVoltage < 10.5 && batteryVoltage > 5.0) {  // Low battery threshold
    if (!lowBattery) {
      lowBattery = true;
      Serial.print("LOW BATTERY WARNING: ");
      Serial.print(batteryVoltage);
      Serial.println("V");
    }
    tone(BUZZER_PIN, 2000, 100);  // Warning beep
  } else {
    lowBattery = false;
  }
  
  // Check transmission status
  if (!transmissionOK) {
    tone(BUZZER_PIN, 500, 100);   // Error beep
  }
  
  // Print periodic status
  static unsigned long lastStatusPrint = 0;
  if (millis() - lastStatusPrint > 10000) { // Every 10 seconds
    float successRate = transmissionCount > 0 ? 
                       ((float)(transmissionCount - failedTransmissions) / transmissionCount * 100) : 100;
    Serial.print("Status - TX Success: ");
    Serial.print(successRate);
    Serial.print("% (");
    Serial.print(transmissionCount - failedTransmissions);
    Serial.print("/");
    Serial.print(transmissionCount);
    Serial.print(") Battery: ");
    Serial.print(batteryVoltage);
    Serial.println("V");
    lastStatusPrint = millis();
  }
}

void handleMenu() {
  // Auto-cycle through menus every 4 seconds
  static unsigned long lastMenuChange = 0;
  
  if (millis() - lastMenuChange > 4000) {
    currentMenu = (currentMenu + 1) % 4;  // 4 menu screens
    lastMenuChange = millis();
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
    } else if (command == "test") {
      testTransmission();
    } else if (command == "reset") {
      resetStats();
    } else if (command == "help") {
      printHelp();
    } else if (command == "testmode") {
      toggleTestMode();
    } else if (command == "throttlemin") {  
      controlData.throttle = 1000;
      Serial.println("Throttle reset to minimum (1000)");
    } else {
      Serial.println("Unknown command. Type 'help' for available commands.");
    }
  }
}

void printDetailedStatus() {
  Serial.println("\n=== Controller Status ===");
  Serial.print("Throttle: "); 
  Serial.print(controlData.throttle);
  Serial.print(" | Roll: ");
  Serial.print(controlData.roll);
  Serial.print(" | Pitch: ");
  Serial.print(controlData.pitch);
  Serial.print(" | Yaw: ");
  Serial.println(controlData.yaw);
  Serial.print("ARM: ");
  Serial.print(controlData.armSwitch ? "ON" : "OFF");
  Serial.print(" | MODE: ");
  Serial.println(controlData.mode ? "ACRO" : "STABILIZE");
  Serial.print("AUX1: ");
  Serial.print(controlData.aux1);
  Serial.print(" | AUX2: ");
  Serial.println(controlData.aux2);
  Serial.print("Battery: ");
  Serial.print(batteryVoltage);
  Serial.print("V | Checksum: ");
  Serial.println(controlData.checksum);
  
  float successRate = transmissionCount > 0 ? 
                     ((float)(transmissionCount - failedTransmissions) / transmissionCount * 100) : 100;
  Serial.print("Transmissions: ");
  Serial.print(transmissionCount);
  Serial.print(" total, ");
  Serial.print(failedTransmissions);
  Serial.print(" failed (");
  Serial.print(successRate);
  Serial.println("% success)");
  Serial.print("Radio: Channel ");
  Serial.print(radio.getChannel());
  Serial.print(", Power ");
  Serial.print(radio.getPALevel());
  Serial.print(", Rate ");
  Serial.println(radio.getDataRate());
  Serial.println("========================\n");
}

void testTransmission() {
  Serial.println("Testing transmission...");
  for (int i = 0; i < 10; i++) {
    transmitData();
    Serial.print("Test ");
    Serial.print(i+1);
    Serial.print(": ");
    Serial.println(transmissionOK ? "OK" : "FAILED");
    delay(100);
  }
  Serial.println("Test complete!");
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
  Serial.println("test      - Test transmission");
  Serial.println("reset     - Reset statistics");
  Serial.println("throttlemin - Reset throttle to minimum"); 
  Serial.println("testmode  - Toggle test mode (disable battery checks)");
  Serial.println("help      - Show this help");
  Serial.println("==========================\n");
}

void toggleTestMode() {
  Serial.println("Test mode is currently set at compile time.");
  Serial.print("Current mode: ");
  Serial.println(TEST_MODE ? "TEST MODE" : "NORMAL MODE");
  Serial.println("To change mode, modify TEST_MODE define and recompile.");
}

void startupSequence() {
  Serial.println("Starting initialization sequence...");
  
  // LED and beep sequence
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    tone(BUZZER_PIN, 1000 + (i * 200), 200);
    delay(300);
    digitalWrite(LED_PIN, LOW);
    delay(200);
  }
  
  // Final confirmation beep
  tone(BUZZER_PIN, 2000, 500);
  delay(500);
  
  Serial.println("Startup sequence complete!");
}

void initSimulator() {
  // Setup physical switch for simulator mode toggle
  pinMode(SIM_SWITCH_PIN, INPUT_PULLUP);  // Internal pullup resistor
  simulatorMode = !digitalRead(SIM_SWITCH_PIN);  // LOW = simulator mode
  
  if (simulatorMode) {
    Serial.println("=== SIMULATOR MODE ACTIVE ===");
    Serial.println("Physical switch: ON (connected to GND)");
    Serial.println("Remote will send control data to PC via USB/Serial");
    Serial.println("Connect to flight simulator");
    
    // Show simulator mode on display
    tft.fillScreen(ST7735_BLUE);
    tft.setTextSize(2);
    tft.setTextColor(ST7735_WHITE);
    tft.setCursor(10, 30);
    tft.print("SIMULATOR");
    tft.setCursor(30, 50);
    tft.print("MODE");
    tft.setTextSize(1);
    tft.setCursor(10, 80);
    tft.print("Connect to PC");
    tft.setCursor(10, 90);
    tft.print("USB/Serial");
    delay(2000);
    
  } else {
    Serial.println("=== REAL FLIGHT MODE ACTIVE ===");
    Serial.println("Physical switch: OFF (not connected)");
    Serial.println("Using nRF24L01+ radio transmission");
  }
}

void checkSimulatorSwitch() {
  static bool lastSwitchState = false;
  static unsigned long lastSwitchCheck = 0;
  
  // Debounce switch reading (check every 50ms)
  if (millis() - lastSwitchCheck > 50) {
    bool currentSwitchState = !digitalRead(SIM_SWITCH_PIN);  // LOW = simulator mode
    
    // Mode change detection
    if (currentSwitchState != lastSwitchState) {
      simulatorMode = currentSwitchState;
      
      if (simulatorMode) {
        Serial.println("*** SWITCHED TO SIMULATOR MODE ***");
        Serial.println("Remote control data will be sent to PC");
        
        // Show mode change on display
        tft.fillScreen(ST7735_BLUE);
        tft.setTextSize(2);
        tft.setTextColor(ST7735_WHITE);
        tft.setCursor(20, 40);
        tft.print("SIM MODE");
        tft.setCursor(30, 60);
        tft.print("ACTIVE");
        delay(1500);
        
      } else {
        Serial.println("*** SWITCHED TO REAL FLIGHT MODE ***");
        Serial.println("Using nRF24L01+ radio transmission");
        
        // Show mode change on display
        tft.fillScreen(ST7735_GREEN);
        tft.setTextSize(2);
        tft.setTextColor(ST7735_WHITE);
        tft.setCursor(15, 40);
        tft.print("RADIO MODE");
        tft.setCursor(30, 60);
        tft.print("ACTIVE");
        delay(1500);
      }
      
      lastSwitchState = currentSwitchState;
    }
    lastSwitchCheck = millis();
  }
}

void sendSimulatorData() {
  // Send control data in MSP format to flight simulator
  if (Serial) {
    // MSP_SET_RAW_RC format
    uint8_t buffer[25];  // Header + data + checksum
    
    buffer[0] = '$';
    buffer[1] = 'M';
    buffer[2] = '<';
    buffer[3] = 16; // Data length (8 channels * 2 bytes)
    buffer[4] = MSP_SET_RAW_RC;
    
    // Pack 8 channels (16 bytes)
    uint16_t channels[8] = {
      controlData.roll,     // Channel 0: Aileron
      controlData.pitch,    // Channel 1: Elevator  
      controlData.throttle, // Channel 2: Throttle
      controlData.yaw,      // Channel 3: Rudder
      controlData.armSwitch ? 2000 : 1000,  // Channel 4: Aux1 (ARM)
      controlData.mode ? 2000 : 1000,       // Channel 5: Aux2 (MODE)
      controlData.aux1,     // Channel 6: Aux3
      controlData.aux2      // Channel 7: Aux4
    };
    
    for (int i = 0; i < 8; i++) {
      buffer[5 + i*2] = channels[i] & 0xFF;        // Low byte
      buffer[6 + i*2] = (channels[i] >> 8) & 0xFF; // High byte
    }
    
    // Calculate checksum
    uint8_t checksum = buffer[3] ^ buffer[4]; // Start with size and command
    for (int i = 5; i < 21; i++) {
      checksum ^= buffer[i];
    }
    buffer[21] = checksum;
    
    // Send to PC
    Serial.write(buffer, 22);
  }
}
