/*
 * ========================================================================
 * SIMPLE JETSON VOLTAGE PROTECTION SYSTEM - ARDUINO UNO VERSION
 * ========================================================================
 * 
 * MODIFIED RELAY LOGIC:
 * - LOW signal = Voltage fault/protection (relays OFF)
 * - HIGH signal = Normal operation (relays ON)
 * 
 * SIMPLIFIED FUNCTIONALITY:
 * 1. System starts → All relays LOW (protection mode)
 * 2. Monitor voltage for 10 seconds on all channels
 * 3. If voltage stable in range during 10s → Turn relays HIGH (normal operation)
 * 4. If voltage unstable during 10s → Keep relays LOW (protection mode)
 * 5. After 10s: Continuous voltage monitoring
 * 6. If voltage goes out of range → Immediately set relay LOW (protection)
 * 
 * DISPLAY SHOWS:
 * - Voltage values for all 4 channels
 * - Status: HIGH/LOW/OK for each channel
 * - System start time
 * - Relay states: ON/OFF
 * 
 * ARDUINO UNO LIMITATIONS:
 * - No nanosecond response (uses standard digitalWrite)
 * - Limited pins (uses pins 4,5,6,7 for relays)
 * - Same functionality but slower response time
 * 
 * Hardware Components:
 * - Arduino Uno (Main Controller)
 * - 4x 0-25V Voltage Sensors (A0, A1, A2, A3)
 * - 4-Channel Relay Module (Pins 4, 5, 6, 7)
 * - 1x OLED Display (0x3C) - Shows all channels
 * - Status LED (Pin 13)
 * - Reset Button (Pin 2)
 * - Buzzer (Pin 8)
 * 
 * Author: AI Assistant
 * Version: 3.1 (Arduino Uno Compatible - Inverted Logic)
 * Date: 2025
 * ========================================================================
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ========================================================================
// PINOUT CONFIGURATION - ARDUINO UNO
// ========================================================================

// VOLTAGE SENSORS (Only voltage sensors used)
#define VOLTAGE_SENSOR_1    A0    // 0-25V Voltage Sensor Channel 1
#define VOLTAGE_SENSOR_2    A1    // 0-25V Voltage Sensor Channel 2
#define VOLTAGE_SENSOR_3    A2    // 0-25V Voltage Sensor Channel 3
#define VOLTAGE_SENSOR_4    A3    // 0-25V Voltage Sensor Channel 4

// RELAY CONTROL (NEW LOGIC: HIGH = Normal Operation, LOW = Protection Mode)
#define RELAY_CHANNEL_1     4     // Relay Control Channel 1
#define RELAY_CHANNEL_2     5     // Relay Control Channel 2
#define RELAY_CHANNEL_3     6     // Relay Control Channel 3
#define RELAY_CHANNEL_4     7     // Relay Control Channel 4

// SYSTEM CONTROL
#define STATUS_LED          13    // System Status LED
#define RESET_BUTTON        2     // Manual Reset Button
#define BUZZER_PIN          8     // Passive Buzzer Module

// DISPLAY CONFIGURATION
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define DISPLAY_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ========================================================================
// VOLTAGE SENSOR CALIBRATION
// ========================================================================
#define USE_18K_RESISTOR    // 18kΩ + 5kΩ = 23kΩ total

#ifdef USE_18K_RESISTOR
  #define VOLTAGE_DIVIDER_RATIO   6.15    // Corrected calibration: 13.4V real / 11.53V measured ≈ 1.16, so 5.14 * 1.16 ≈ 6.15
  #define RESISTOR_CONFIG "18kΩ + 5kΩ (Recalibrated for 13.4V)"
#endif

#define VOLTAGE_REF             5.0     // Arduino reference voltage

// ========================================================================
// VOLTAGE THRESHOLDS WITH HYSTERESIS (CRITICAL FOR RELAY STABILITY)
// ========================================================================
// HYSTERESIS PREVENTS RELAY CHATTERING AT THRESHOLD BOUNDARIES
#define VOLTAGE_MIN_TURN_ON     11.2    // Voltage must be ABOVE this to turn relay ON
#define VOLTAGE_MAX_TURN_ON     12.6    // Voltage must be BELOW this to turn relay ON
#define VOLTAGE_MIN_TURN_OFF    10.8    // Voltage must be BELOW this to turn relay OFF
#define VOLTAGE_MAX_TURN_OFF    13.0    // Voltage must be ABOVE this to turn relay OFF

#define VOLTAGE_TOLERANCE       0.1     // ±0.1V tolerance for stability
#define EMERGENCY_VOLTAGE       13.5    // Emergency shutdown voltage

// HYSTERESIS EXPLANATION:
// Turn ON range:  11.2V to 12.6V (narrow, safe range)
// Turn OFF range: Below 10.8V or Above 13.0V (wider range for protection)
// This creates a "dead zone" that prevents chattering

// TIMING CONFIGURATION
#define STARTUP_MONITOR_TIME    10000   // 10 seconds monitoring period
#define VOLTAGE_CHECK_INTERVAL  50      // Check voltage every 50ms (slower for Uno)
#define STABILITY_SAMPLES       10      // Fewer samples for Uno (was 20)
#define DISPLAY_UPDATE_RATE     200     // Update display every 200ms (slower for Uno)

// ========================================================================
// SYSTEM VARIABLES
// ========================================================================

// Voltage readings (4 channels)
float voltage[4] = {0, 0, 0, 0};

// System timing
unsigned long systemStartTime = 0;
unsigned long startupStartTime = 0;
unsigned long lastVoltageCheck = 0;
unsigned long lastDisplayUpdate = 0;

// System states
bool startupComplete = false;
bool startupInProgress = true;
bool resetInProgress = false;
unsigned long resetStartTime = 0;

// Channel status
bool relayState[4] = {false, false, false, false};  // false = Protection Mode (LOW), true = Normal Operation (HIGH)
bool channelStable[4] = {false, false, false, false};
bool channelFault[4] = {false, false, false, false};
bool faultJustCleared[4] = {false, false, false, false}; // Track if fault was just cleared to prevent spam
int stableReadings[4] = {0, 0, 0, 0};

// Voltage stability tracking
float lastVoltage[4] = {0, 0, 0, 0};

// Statistics
unsigned long totalFaults = 0;

// ========================================================================
// FUNCTION DECLARATIONS
// ========================================================================
void initializeSystem();
void readAllVoltages();
void readVoltage(int channel);
void performStartupSequence();
void checkVoltageStability(int channel);
void performResetSequence();
void enableRelay(int channel);
void disableRelay(int channel);
void continuousVoltageMonitoring();
void emergencyShutdown(int channel);
void updateDisplay();
void showSystemStatus();
void resetButtonISR();
void updateStatusLED();
void printSystemStatus();
void playVoltageFaultSound(int channel);
void playEmergencySound();
void playStartupSound();
void playVoltageOkRelayOffSound(int channel);
void checkVoltageAndBuzz();

// ========================================================================
// ARDUINO SETUP FUNCTION
// ========================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("========================================"));
  Serial.println(F("SIMPLE JETSON VOLTAGE PROTECTION"));
  Serial.println(F("ARDUINO UNO VERSION - INVERTED LOGIC"));
  Serial.println(F("========================================"));
  
  // Initialize system
  initializeSystem();
  
  // Record system start time
  systemStartTime = millis();
  startupStartTime = millis();
  
  Serial.println(F("System Configuration:"));
  Serial.print(F("- Controller: Arduino Uno"));
  Serial.print(F("- Resistor Config: "));
  Serial.println(RESISTOR_CONFIG);
  Serial.println(F("- Voltage Range: 11.0V - 12.8V"));
  Serial.println(F("- Emergency Level: 13.0V"));
  Serial.println(F("- Startup Monitor: 10 seconds"));
  Serial.println(F("- Response Time: Standard (no nanosecond)"));
  Serial.println(F("- Relay Logic: HIGH=Normal, LOW=Protection"));
  Serial.println(F("========================================"));
  Serial.println(F("STARTUP MONITORING INITIATED"));
  Serial.println(F("All relays LOW (protection mode) - Monitoring voltage..."));
  Serial.println(F("========================================"));
}

// ========================================================================
// MAIN LOOP FUNCTION - ARDUINO UNO OPTIMIZED
// ========================================================================
void loop() {
  // PRIORITY 1: Continuous voltage monitoring (standard speed)
  continuousVoltageMonitoring();
  
  // PRIORITY 2: Read voltages for display and startup logic
  readAllVoltages();
  
  // PRIORITY 3: Startup sequence (first 10 seconds)
  if (startupInProgress && !startupComplete) {
    if (millis() - lastVoltageCheck >= VOLTAGE_CHECK_INTERVAL) {
      performStartupSequence();
      lastVoltageCheck = millis();
    }
  }
  
  // PRIORITY 3.5: Reset monitoring sequence (10 seconds after reset)
  if (resetInProgress) {
    if (millis() - lastVoltageCheck >= VOLTAGE_CHECK_INTERVAL) {
      performResetSequence();
      lastVoltageCheck = millis();
    }
  }
  
  // PRIORITY 4: Update display (lower priority)
  if (millis() - lastDisplayUpdate >= DISPLAY_UPDATE_RATE) {
    updateDisplay();
    lastDisplayUpdate = millis();
  }
  
  // PRIORITY 5: Check voltage and make buzzer sounds
  checkVoltageAndBuzz();
  
  // PRIORITY 6: Update status LED and serial output
  updateStatusLED();
  printSystemStatus();
  
  // Small delay for Arduino Uno stability
  delay(10);
}

// ========================================================================
// SYSTEM INITIALIZATION
// ========================================================================
void initializeSystem() {
  // Initialize pins
  pinMode(RELAY_CHANNEL_1, OUTPUT);
  pinMode(RELAY_CHANNEL_2, OUTPUT);
  pinMode(RELAY_CHANNEL_3, OUTPUT);
  pinMode(RELAY_CHANNEL_4, OUTPUT);
  pinMode(STATUS_LED, OUTPUT);
  pinMode(RESET_BUTTON, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  
  // CRITICAL: Start with ALL RELAYS LOW (Protection Mode)
  digitalWrite(RELAY_CHANNEL_1, LOW);
  digitalWrite(RELAY_CHANNEL_2, LOW);
  digitalWrite(RELAY_CHANNEL_3, LOW);
  digitalWrite(RELAY_CHANNEL_4, LOW);
  digitalWrite(STATUS_LED, LOW);
  
  // Initialize display
  if (!display.begin(SSD1306_SWITCHCAPVCC, DISPLAY_ADDRESS)) {
    Serial.println(F("ERROR: Display initialization failed!"));
    // Flash LED to indicate error
    for (int i = 0; i < 5; i++) {
      digitalWrite(STATUS_LED, HIGH);
      delay(200);
      digitalWrite(STATUS_LED, LOW);
      delay(200);
    }
  } else {
    Serial.println(F("Display initialized successfully"));
  }
  
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  
  // Main title - XAVIER (large text)
  display.setTextSize(2);
  display.setCursor(25, 5);
  display.print(F("XAVIER"));
  
  // Middle text - Jetson Guardian v0.1 (medium text)
  display.setTextSize(1);
  display.setCursor(15, 28);
  display.print(F("Jetson Guardian"));
  
  // Bottom text - Developer credit (small text)
  display.setTextSize(1);
  display.setCursor(5, 50);
  display.print(F("Inverted Logic"));
  display.setCursor(10, 58);
  display.print(F("Randika Prasad"));
  
  display.display();
  delay(3000); // Extended delay to read the credits
  
  // Attach interrupt for reset button
  attachInterrupt(digitalPinToInterrupt(RESET_BUTTON), resetButtonISR, FALLING);
  
  // Play startup sound
  playStartupSound();
}

// ========================================================================
// CONTINUOUS VOLTAGE MONITORING - ANTI-CHATTER VERSION
// ========================================================================
void continuousVoltageMonitoring() {
  // Standard Arduino monitoring with hysteresis to prevent relay chattering
  
  for (int channel = 0; channel < 4; channel++) {
    
    if (relayState[channel]) { 
      // Channel is in Normal Operation (HIGH) - use TURN_OFF thresholds (wider range)
      bool shouldTurnOff = (voltage[channel] < VOLTAGE_MIN_TURN_OFF || voltage[channel] > VOLTAGE_MAX_TURN_OFF);
      
      if (shouldTurnOff) {
        // Voltage fault detected - set relay to protection mode (LOW) immediately
        disableRelay(channel);
        channelFault[channel] = true;
        faultJustCleared[channel] = false; // Reset clear flag
        totalFaults++;
        
        Serial.print(F("PROTECTION: Channel "));
        Serial.print(channel + 1);
        Serial.print(F(" voltage out of safe range - "));
        Serial.print(voltage[channel], 2);
        Serial.print(F("V (Safe OFF range: <"));
        Serial.print(VOLTAGE_MIN_TURN_OFF, 1);
        Serial.print(F("V or >"));
        Serial.print(VOLTAGE_MAX_TURN_OFF, 1);
        Serial.println(F("V)"));
      }
    } else {
      // Channel is in Protection Mode (LOW) - check for auto-enable and fault clearing
      bool shouldTurnOn = (voltage[channel] >= VOLTAGE_MIN_TURN_ON && voltage[channel] <= VOLTAGE_MAX_TURN_ON);
      bool voltageInSafeRange = (voltage[channel] > VOLTAGE_MIN_TURN_OFF && voltage[channel] < VOLTAGE_MAX_TURN_OFF);
      
      // PRIORITY 1: Clear fault flag if voltage is in safe range
      if (voltageInSafeRange && channelFault[channel] && !faultJustCleared[channel]) {
        channelFault[channel] = false;
        faultJustCleared[channel] = true;
        Serial.print(F("FAULT CLEARED: Channel "));
        Serial.print(channel + 1);
        Serial.print(F(" - Voltage "));
        Serial.print(voltage[channel], 2);
        Serial.println(F("V now in safe range"));
      }
      
      // PRIORITY 2: Auto-enable if voltage is in turn-on range and no fault
      if (shouldTurnOn && startupComplete && !resetInProgress && !channelFault[channel]) {
        static unsigned long lastStabilityCheck[4] = {0, 0, 0, 0};
        static int stableCountForEnable[4] = {0, 0, 0, 0};
        
        if (millis() - lastStabilityCheck[channel] > 500) { // Check every 500ms
          
          // Check if voltage is in the safe TURN_ON range
          if (voltage[channel] >= VOLTAGE_MIN_TURN_ON && voltage[channel] <= VOLTAGE_MAX_TURN_ON) {
            stableCountForEnable[channel]++;
          } else {
            stableCountForEnable[channel] = 0; // Reset if out of range
          }
          
          // Require 6 consecutive stable readings (3 seconds) before enabling
          if (stableCountForEnable[channel] >= 6) {
            enableRelay(channel);
            stableCountForEnable[channel] = 0; // Reset counter
            Serial.print(F("AUTO-ENABLE: Channel "));
            Serial.print(channel + 1);
            Serial.print(F(" - Voltage stable at "));
            Serial.print(voltage[channel], 2);
            Serial.print(F("V (Safe ON range: "));
            Serial.print(VOLTAGE_MIN_TURN_ON, 1);
            Serial.print(F("V-"));
            Serial.print(VOLTAGE_MAX_TURN_ON, 1);
            Serial.println(F("V)"));
          }
          
          lastStabilityCheck[channel] = millis();
        }
      }
    }
  }
}

// ========================================================================
// VOLTAGE READING FUNCTIONS
// ========================================================================
void readAllVoltages() {
  for (int channel = 0; channel < 4; channel++) {
    readVoltage(channel);
  }
}

void readVoltage(int channel) {
  int analogPin = A0 + channel; // A0, A1, A2, A3
  
  // Take multiple readings for accuracy
  int sum = 0;
  for (int i = 0; i < 3; i++) {
    sum += analogRead(analogPin);
    delay(1); // Small delay between readings
  }
  int rawValue = sum / 3;
  
  // Convert to voltage
  voltage[channel] = (rawValue * VOLTAGE_REF / 1023.0) * VOLTAGE_DIVIDER_RATIO;
}

// ========================================================================
// STARTUP SEQUENCE FUNCTIONS
// ========================================================================
void performStartupSequence() {
  unsigned long elapsedTime = millis() - startupStartTime;
  
  // Check if 10 seconds have passed
  if (elapsedTime >= STARTUP_MONITOR_TIME) {
    // Startup monitoring period complete
    startupInProgress = false;
    startupComplete = true;
    
    Serial.println(F("========================================"));
    Serial.println(F("STARTUP MONITORING COMPLETE"));
    Serial.println(F("========================================"));
    
    // Enable relays (set to HIGH for normal operation) for stable channels
    bool anyChannelEnabled = false;
    for (int channel = 0; channel < 4; channel++) {
      if (channelStable[channel] && !channelFault[channel]) {
        enableRelay(channel);
        anyChannelEnabled = true;
        Serial.print(F("Channel "));
        Serial.print(channel + 1);
        Serial.println(F(": STABLE - RELAY HIGH (Normal Operation)"));
      } else {
        Serial.print(F("Channel "));
        Serial.print(channel + 1);
        Serial.println(F(": UNSTABLE - RELAY LOW (Protection Mode)"));
      }
    }
    
    if (anyChannelEnabled) {
      Serial.println(F("System operational - Jetson devices powered"));
    } else {
      Serial.println(F("All channels failed - No devices powered"));
    }
    
    return;
  }
  
  // Continue monitoring voltage stability during startup
  for (int channel = 0; channel < 4; channel++) {
    if (!channelFault[channel]) {
      checkVoltageStability(channel);
    }
  }
}

void checkVoltageStability(int channel) {
  // Check if voltage is in TURN_ON range (narrower, safer range)
  bool voltageInTurnOnRange = (voltage[channel] >= VOLTAGE_MIN_TURN_ON && 
                              voltage[channel] <= VOLTAGE_MAX_TURN_ON);
  
  // Check voltage stability (small changes)
  bool voltageStable = (abs(voltage[channel] - lastVoltage[channel]) <= VOLTAGE_TOLERANCE);
  
  if (voltageInTurnOnRange && voltageStable) {
    stableReadings[channel]++;
    if (stableReadings[channel] >= STABILITY_SAMPLES) {
      channelStable[channel] = true;
      // Clear any previous fault if voltage is stable and in safe range
      channelFault[channel] = false;
    }
  } else {
    // Voltage unstable or out of safe range - reset counter
    stableReadings[channel] = 0;
    channelStable[channel] = false;
    if (!voltageInTurnOnRange) {
      channelFault[channel] = true;
      Serial.print(F("STARTUP FAULT: Channel "));
      Serial.print(channel + 1);
      Serial.print(F(" voltage "));
      Serial.print(voltage[channel], 2);
      Serial.print(F("V - Outside safe range ("));
      Serial.print(VOLTAGE_MIN_TURN_ON, 1);
      Serial.print(F("V-"));
      Serial.print(VOLTAGE_MAX_TURN_ON, 1);
      Serial.println(F("V)"));
    }
  }
  
  lastVoltage[channel] = voltage[channel];
}

void performResetSequence() {
  unsigned long elapsedTime = millis() - resetStartTime;
  
  // Check if 10 seconds have passed
  if (elapsedTime >= STARTUP_MONITOR_TIME) {
    // Reset monitoring period complete
    resetInProgress = false;
    
    Serial.println(F("========================================"));
    Serial.println(F("RESET MONITORING COMPLETE"));
    Serial.println(F("========================================"));
    
    // Enable relays (set to HIGH) for stable channels that were reset
    bool anyChannelEnabled = false;
    for (int channel = 0; channel < 4; channel++) {
      // Only check channels that don't already have relays in normal operation
      if (!relayState[channel] && channelStable[channel] && !channelFault[channel]) {
        enableRelay(channel);
        anyChannelEnabled = true;
        Serial.print(F("Channel "));
        Serial.print(channel + 1);
        Serial.println(F(": RESET SUCCESSFUL - RELAY HIGH (Normal Operation)"));
      } else if (!relayState[channel]) {
        Serial.print(F("Channel "));
        Serial.print(channel + 1);
        Serial.println(F(": STILL UNSTABLE - RELAY LOW (Protection Mode)"));
      }
    }
    
    if (anyChannelEnabled) {
      Serial.println(F("Reset successful - Additional channels powered"));
    } else {
      Serial.println(F("Reset complete - No additional channels enabled"));
    }
    
    return;
  }
  
  // Continue monitoring voltage stability during reset period
  for (int channel = 0; channel < 4; channel++) {
    // Only monitor channels that don't already have relays in normal operation
    if (!relayState[channel] && !channelFault[channel]) {
      checkVoltageStability(channel);
    }
  }
}

// ========================================================================
// RELAY CONTROL FUNCTIONS - MODIFIED FOR INVERTED LOGIC
// ========================================================================
void enableRelay(int channel) {
  if (!channelFault[channel]) {
    relayState[channel] = true;
    digitalWrite(RELAY_CHANNEL_1 + channel, HIGH); // HIGH = Normal Operation
    
    Serial.print(F("RELAY HIGH (Normal Operation) - Channel "));
    Serial.println(channel + 1);
  }
}

void disableRelay(int channel) {
  relayState[channel] = false;
  digitalWrite(RELAY_CHANNEL_1 + channel, LOW); // LOW = Protection Mode
  
  Serial.print(F("RELAY LOW (Protection Mode) - Channel "));
  Serial.println(channel + 1);
}

// ========================================================================
// DISPLAY FUNCTIONS
// ========================================================================
void updateDisplay() {
  display.clearDisplay();
  
  // Title and system status
  display.setTextSize(1);
  display.setCursor(0, 0);
  if (startupInProgress) {
    display.print(F("STARTUP MONITOR"));
    unsigned long remaining = STARTUP_MONITOR_TIME - (millis() - startupStartTime);
    display.setCursor(90, 0);
    display.print(remaining / 1000);
    display.print(F("s"));
  } else if (resetInProgress) {
    display.print(F("RESET MONITOR"));
    unsigned long remaining = STARTUP_MONITOR_TIME - (millis() - resetStartTime);
    display.setCursor(90, 0);
    display.print(remaining / 1000);
    display.print(F("s"));
  } else {
    display.print(F("VOLTAGE MONITOR"));
    // Show how many relays are in normal operation
    int relaysOn = 0;
    for (int i = 0; i < 4; i++) {
      if (relayState[i]) relaysOn++;
    }
    display.setCursor(90, 0);
    display.print(relaysOn);
    display.print(F("/4 HIGH"));
  }
  
  // System start time
  display.setCursor(0, 8);
  display.print(F("Start: "));
  display.print((millis() - systemStartTime) / 1000);
  display.print(F("s ago"));
  
  // Separator line
  display.drawLine(0, 18, 127, 18, SSD1306_WHITE);
  
  // Show all 4 channels
  for (int ch = 0; ch < 4; ch++) {
    int yPos = 22 + (ch * 10);
    
    display.setCursor(0, yPos);
    display.print(F("CH"));
    display.print(ch + 1);
    display.print(F(":"));
    
    // Voltage
    display.setCursor(25, yPos);
    display.print(voltage[ch], 1);
    display.print(F("V"));
    
    // Voltage status with hysteresis ranges
    display.setCursor(65, yPos);
    if (relayState[ch]) {
      // Show turn-off thresholds when relay is ON
      if (voltage[ch] < VOLTAGE_MIN_TURN_OFF) {
        display.print(F("LOW"));
      } else if (voltage[ch] > VOLTAGE_MAX_TURN_OFF) {
        display.print(F("HIGH"));
      } else {
        display.print(F("OK"));
      }
    } else {
      // Show turn-on thresholds when relay is OFF
      if (voltage[ch] < VOLTAGE_MIN_TURN_ON) {
        display.print(F("LOW"));
      } else if (voltage[ch] > VOLTAGE_MAX_TURN_ON) {
        display.print(F("HIGH"));
      } else {
        display.print(F("SAFE"));
      }
    }
    
    // Relay status - Modified for new logic
    display.setCursor(90, yPos);
    if (relayState[ch]) {
      display.print(F("HIGH")); // Normal operation
    } else {
      display.print(F("LOW"));  // Protection mode
    }
    
    // Fault indicator
    if (channelFault[ch]) {
      display.setCursor(110, yPos);
      display.print(F("F"));
    }
  }
  
  display.display();
}

// ========================================================================
// SYSTEM CONTROL FUNCTIONS
// ========================================================================
void resetButtonISR() {
  static unsigned long lastInterrupt = 0;
  if (millis() - lastInterrupt > 1000) { // Increased debounce time
    Serial.println(F("========================================"));
    Serial.println(F("RESET INITIATED - 10s MONITORING"));
    Serial.println(F("========================================"));
    
    // Start reset monitoring period
    resetInProgress = true;
    resetStartTime = millis();
    
    // Reset ALL channels to start fresh monitoring
    for (int i = 0; i < 4; i++) {
      // Set all channels to protection mode and clear all states
      disableRelay(i);
      channelFault[i] = false;        // Clear fault flags
      channelStable[i] = false;       // Reset stability
      stableReadings[i] = 0;          // Reset stability counter
      faultJustCleared[i] = false;    // Reset clear flag
      
      Serial.print(F("Channel "));
      Serial.print(i + 1);
      Serial.println(F(": RESET - Starting fresh 10s monitoring"));
    }
    
    Serial.println(F("All channels reset - 10-second monitoring started"));
    Serial.println(F("========================================"));
    lastInterrupt = millis();
  }
}

void updateStatusLED() {
  static unsigned long lastBlink = 0;
  static bool ledState = false;
  
  if (startupInProgress) {
    // Slow blink during startup
    if (millis() - lastBlink > 500) {
      ledState = !ledState;
      digitalWrite(STATUS_LED, ledState);
      lastBlink = millis();
    }
  } else {
    // Count active relays
    int activeRelays = 0;
    int faultChannels = 0;
    for (int i = 0; i < 4; i++) {
      if (relayState[i]) activeRelays++;
      if (channelFault[i]) faultChannels++;
    }
    
    if (faultChannels > 0) {
      // Fast blink for faults
      if (millis() - lastBlink > 200) {
        ledState = !ledState;
        digitalWrite(STATUS_LED, ledState);
        lastBlink = millis();
      }
    } else if (activeRelays > 0) {
      // Solid on when operational
      digitalWrite(STATUS_LED, HIGH);
    } else {
      // Off when no relays active
      digitalWrite(STATUS_LED, LOW);
    }
  }
}

void printSystemStatus() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 3000) { // Print every 3 seconds (slower for Uno)
    Serial.println(F("========== SYSTEM STATUS =========="));
    
    if (startupInProgress) {
      unsigned long remaining = STARTUP_MONITOR_TIME - (millis() - startupStartTime);
      Serial.print(F("STARTUP MODE - Time remaining: "));
      Serial.print(remaining / 1000);
      Serial.println(F(" seconds"));
    } else {
      Serial.println(F("OPERATIONAL MODE"));
    }
    
    for (int ch = 0; ch < 4; ch++) {
      Serial.print(F("CH"));
      Serial.print(ch + 1);
      Serial.print(F(": "));
      Serial.print(voltage[ch], 2);
      Serial.print(F("V | "));
      
      // Voltage status with hysteresis info
      if (relayState[ch]) {
        // Show turn-off thresholds when relay is ON
        if (voltage[ch] < VOLTAGE_MIN_TURN_OFF) {
          Serial.print(F("LOW(OFF)"));
        } else if (voltage[ch] > VOLTAGE_MAX_TURN_OFF) {
          Serial.print(F("HIGH(OFF)"));
        } else {
          Serial.print(F("OK"));
        }
      } else {
        // Show turn-on thresholds when relay is OFF
        if (voltage[ch] >= VOLTAGE_MIN_TURN_ON && voltage[ch] <= VOLTAGE_MAX_TURN_ON) {
          Serial.print(F("SAFE(ON)"));
        } else {
          Serial.print(F("OUT_RANGE"));
        }
      }
      
      Serial.print(F(" | Relay: "));
      Serial.print(relayState[ch] ? F("HIGH (Normal)") : F("LOW (Protection)"));
      
      if (channelFault[ch]) {
        Serial.print(F(" | FAULT"));
      }
      
      Serial.println();
    }
    
    Serial.print(F("System uptime: "));
    Serial.print((millis() - systemStartTime) / 1000);
    Serial.print(F("s | Total faults: "));
    Serial.println(totalFaults);
    Serial.println(F("==================================="));
    
    lastPrint = millis();
  }
}

// ========================================================================
// BUZZER FUNCTIONS
// ========================================================================
void playStartupSound() {
  // Three ascending tones
  tone(BUZZER_PIN, 1000, 200);
  delay(250);
  tone(BUZZER_PIN, 1500, 200);
  delay(250);
  tone(BUZZER_PIN, 2000, 200);
  delay(250);
}

void playVoltageFaultSound(int channel) {
  // Different pitch for each channel + fault type
  int baseFreq = 800 + (channel * 200); // CH1=800Hz, CH2=1000Hz, CH3=1200Hz, CH4=1400Hz
  
  if (voltage[channel] < VOLTAGE_MIN_TURN_OFF) {
    // Low voltage: Descending tones
    tone(BUZZER_PIN, baseFreq, 150);
    delay(200);
    tone(BUZZER_PIN, baseFreq - 200, 150);
    delay(200);
  } else if (voltage[channel] > VOLTAGE_MAX_TURN_OFF) {
    // High voltage: Ascending tones
    tone(BUZZER_PIN, baseFreq, 150);
    delay(200);
    tone(BUZZER_PIN, baseFreq + 200, 150);
    delay(200);
  }
}

void playEmergencySound() {
  // Urgent alternating alarm for emergency conditions
  for (int i = 0; i < 3; i++) {
    tone(BUZZER_PIN, 2500, 100);
    delay(100);
    tone(BUZZER_PIN, 1000, 100);
    delay(100);
  }
}

void playVoltageOkRelayOffSound(int channel) {
  // Unique sound for voltage OK but relay in protection mode
  // Gentle pulsing tone to indicate "ready but not enabled"
  int baseFreq = 600 + (channel * 150); // CH1=600Hz, CH2=750Hz, CH3=900Hz, CH4=1050Hz
  
  // Three gentle pulses with pauses
  for (int i = 0; i < 3; i++) {
    tone(BUZZER_PIN, baseFreq, 100);
    delay(150);
    tone(BUZZER_PIN, baseFreq + 100, 100);
    delay(150);
    // Short pause between pulses
    delay(200);
  }
}

void checkVoltageAndBuzz() {
  static unsigned long lastBuzzCheck = 0;
  static bool lastChannelOK[4] = {true, true, true, true};
  static bool lastRelayOkVoltageOff[4] = {false, false, false, false};
  
  // Check voltage status every 1000ms to avoid constant buzzing (slower for Uno)
  if (millis() - lastBuzzCheck > 1000) {
    for (int ch = 0; ch < 4; ch++) {
      // Use hysteresis thresholds for determining "OK" status
      bool currentlyOK = (voltage[ch] >= VOLTAGE_MIN_TURN_OFF && voltage[ch] <= VOLTAGE_MAX_TURN_OFF);
      bool voltageOkRelayProtection = (currentlyOK && !relayState[ch] && startupComplete);
      
      // If voltage just became NOT OK, play fault sound
      if (lastChannelOK[ch] && !currentlyOK) {
        playVoltageFaultSound(ch);
        Serial.print(F("BUZZER: Channel "));
        Serial.print(ch + 1);
        Serial.print(F(" voltage fault - "));
        Serial.println(voltage[ch], 2);
      }
      
      // If voltage is in emergency range, play emergency sound
      if (voltage[ch] >= EMERGENCY_VOLTAGE) {
        playEmergencySound();
        Serial.print(F("BUZZER: Emergency voltage on Channel "));
        Serial.print(ch + 1);
        Serial.print(F(" - "));
        Serial.println(voltage[ch], 2);
      }
      
      // NEW: If voltage is OK but relay is in protection mode (after startup), play unique sound
      if (!lastRelayOkVoltageOff[ch] && voltageOkRelayProtection) {
        playVoltageOkRelayOffSound(ch);
        Serial.print(F("BUZZER: Channel "));
        Serial.print(ch + 1);
        Serial.print(F(" voltage OK but relay in protection mode - "));
        Serial.println(voltage[ch], 2);
      }
      
      lastChannelOK[ch] = currentlyOK;
      lastRelayOkVoltageOff[ch] = voltageOkRelayProtection;
    }
    lastBuzzCheck = millis();
  }
}