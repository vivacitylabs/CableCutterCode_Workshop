#include <Arduino.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AccelStepper.h>
#include <ESP32Servo.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <driver/gpio.h>  // For GPIO drive strength control
#include <ArduinoOTA.h>   // For Over-The-Air updates
#include <esp_task_wdt.h> // For watchdog timer

// ============================================================================
// CONFIGURATION -  hardware setup
// ============================================================================

// Firmware Version
#define FIRMWARE_VERSION "1.0.0"

// WiFi Settings - Choose AP mode or Station mode
#define USE_AP_MODE false  // true = Create Access Point, false = Connect to existing WiFi

// AP Mode Settings (when USE_AP_MODE = true)
const char* AP_SSID = "CableCutter";
const char* AP_PASSWORD = "usual vivaMK**** password";  // Min 8 characters - team knows this

// Station Mode Settings (when USE_AP_MODE = false)
const char* WIFI_SSID = "Vivacity Labs";
const char* WIFI_PASSWORD = "skirt********";  // Team knows the full password

// Static IP Configuration (for Station Mode)
IPAddress local_IP(192, 168, 1, 100);      // ESP32 static IP address
IPAddress gateway(192, 168, 1, 254);        // Your router's IP
IPAddress subnet(255, 255, 255, 0);         // Subnet mask
IPAddress primaryDNS(192, 168, 1, 254);     // Primary DNS (usually router)
IPAddress secondaryDNS(8, 8, 8, 8);         // Secondary DNS (Google DNS)

// Motor 1 (Cable Feed) - TB6600 Driver Pins
// Physical pins on ESP32 breakout board SIDE 2:
#define MOTOR1_STEP_PIN 16    // RX2 pin (GPIO 16) → Driver 1 PUL+
#define MOTOR1_DIR_PIN 17     // TX2 pin (GPIO 17) → Driver 1 DIR+
#define MOTOR1_ENABLE_PIN 5   // D5 pin (GPIO 5) → Driver 1 ENA+

// Motor 2 (Cutter/Crimper) - TB6600 Driver Pins
// Physical pins on ESP32 breakout board SIDE 2:
#define MOTOR2_STEP_PIN 18    // D18 pin (GPIO 18) → Driver 2 PUL+
#define MOTOR2_DIR_PIN 19     // D19 pin (GPIO 19) → Driver 2 DIR+
#define MOTOR2_ENABLE_PIN 21  // D21 pin (GPIO 21) → Driver 2 ENA+

// Servo Pin (Cable exit position control)
// Physical pin on ESP32 breakout board SIDE 1:
#define SERVO_PIN 13          // D13 pin (GPIO 13) → Servo Signal

// Built-in LED Pin (for WiFi status indication)
#define LED_PIN 2             // D2 pin (GPIO 2) - Built-in LED on ESP32-WROOM-32D

// Motor Settings
#define MOTOR_MAX_SPEED 1000      // Steps per second
#define MOTOR_ACCELERATION 500    // Steps per second^2
#define STEPS_PER_MM 200          // Calibrate this based on your setup (200 for NEMA 17)

// Servo Positions
#define SERVO_CUT_POSITION 22     // Servo angle for cutting position
#define SERVO_CRIMP_POSITION 3    // Servo angle for crimping/default position

// ============================================================================
// HARDWARE OBJECTS
// ============================================================================

// Stepper motors (using DRIVER mode for TB6600)
// Enable pins are set in setup() using setEnablePin() for automatic management
AccelStepper motor1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);
AccelStepper motor2(AccelStepper::DRIVER, MOTOR2_STEP_PIN, MOTOR2_DIR_PIN);

// Servo
Servo exitServo;

// Web server on port 80
AsyncWebServer server(80);

// Preferences for persistent storage
Preferences preferences;

// ============================================================================
// GLOBAL STATE
// ============================================================================

struct MachineState {
    bool isRunning = false;
    float startCrimp = 0.0;        // First crimp length in mm
    float cableInner = 0.0;        // Cable inner length in mm
    float endCrimp = 0.0;          // Second crimp length in mm
    int quantity = 1;              // Number of cables to cut
    int completed = 0;             // Number completed
    String currentOperation = "Idle";
} machineState;

struct CablePreset {
    String partNumber;
    String partName;
    float startCrimp;
    float cableInner;
    float endCrimp;
};

struct LastJob {
    float startCrimp = 10.0;
    float cableInner = 100.0;
    float endCrimp = 10.0;
    int quantity = 1;
} lastJob;

struct AdvancedSettings {
    // Motor 1 (Feed) settings
    int motor1MaxSpeed = MOTOR_MAX_SPEED;
    int motor1Acceleration = MOTOR_ACCELERATION;
    int stepsPerMM = STEPS_PER_MM;

    // Motor 2 (Cutter) settings
    int motor2MaxSpeed = MOTOR_MAX_SPEED;
    int motor2Acceleration = MOTOR_ACCELERATION;
    int motor2StepsPerRev = 1600;  // 1/8 microstepping = 200 * 8 = 1600 steps/revolution

    // Servo settings
    int servoCutPosition = SERVO_CUT_POSITION;
    int servoCrimpPosition = SERVO_CRIMP_POSITION;
} advancedSettings;

// Idle timeout tracking
unsigned long lastMotorActivity = 0;
const unsigned long IDLE_TIMEOUT = 60000; // 1 minute in milliseconds
bool motorsIdleDisabled = false;

// ============================================================================
// MACHINE CONTROL FUNCTIONS
// ============================================================================

void enableMotors() {
    motor1.enableOutputs();  // AccelStepper manages enable pin (active LOW)
    motor2.enableOutputs();
    delayMicroseconds(10);  // Allow TB6600 drivers to stabilize after enable
    lastMotorActivity = millis();
    motorsIdleDisabled = false;
}

void disableMotors() {
    motor1.disableOutputs();  // AccelStepper manages enable pin (HIGH = disabled)
    motor2.disableOutputs();
}
void checkIdleTimeout() {

    if (!motorsIdleDisabled && !machineState.isRunning) {
        if (millis() - lastMotorActivity > IDLE_TIMEOUT) {
            disableMotors();
            motorsIdleDisabled = true;
            Serial.println("Motors disabled due to idle timeout");
        }
    }
}

void setServoPosition(int position) {
    exitServo.write(position);
    delay(200); // Allow servo to reach position
}

void feedCable(float lengthMM) {
    machineState.currentOperation = "Feeding cable";
    long steps = (long)(lengthMM * advancedSettings.stepsPerMM);
    motor1.move(steps);

    while (motor1.distanceToGo() != 0 && machineState.isRunning) {
        motor1.run();
        yield(); // Allow ESP32 to handle WiFi tasks
    }

    // E-stop: halt motor immediately
    if (!machineState.isRunning) {
        motor1.stop();
    }
}

// Perform one full rotation of cutter motor
// Action depends on servo position: Default=Crimp, Cut=Cut
void cutterRotation() {
    // One full rotation forward (uses configured steps per revolution)
    motor2.move(advancedSettings.motor2StepsPerRev);
    while (motor2.distanceToGo() != 0 && machineState.isRunning) {
        motor2.run();
        yield();
    }

    // E-stop: halt motor immediately
    if (!machineState.isRunning) {
        motor2.stop();
        return;
    }

    // Return to home position
    motor2.move(-advancedSettings.motor2StepsPerRev);
    while (motor2.distanceToGo() != 0 && machineState.isRunning) {
        motor2.run();
        yield();
    }

    // E-stop: halt motor immediately
    if (!machineState.isRunning) {
        motor2.stop();
    }
}

void cutCable() {
    machineState.currentOperation = "Cutting cable";
    cutterRotation();
}

void crimpCable() {
    machineState.currentOperation = "Crimping cable";
    cutterRotation();
}

void processCable(float startCrimpLength, float cableInnerLength, float endCrimpLength) {
    enableMotors();

    // Ensure servo starts at default/crimp position
    setServoPosition(advancedSettings.servoCrimpPosition);

    Serial.printf("Processing cable: Start=%0.1fmm, Inner=%0.1fmm, End=%0.1fmm\n",
                  startCrimpLength, cableInnerLength, endCrimpLength);

    // Step 1: Feed first crimp length
    if (startCrimpLength > 0 && machineState.isRunning) {
        feedCable(startCrimpLength);
        if (!machineState.isRunning) { disableMotors(); return; }  // E-stop

        // Step 2: Crimp first end (servo already in crimp position)
        crimpCable();
        if (!machineState.isRunning) { disableMotors(); return; }  // E-stop
    }

    // Step 3: Feed cable inner length
    if (cableInnerLength > 0 && machineState.isRunning) {
        feedCable(cableInnerLength);
        if (!machineState.isRunning) { disableMotors(); return; }  // E-stop

        // Step 4: Crimp second end (servo still in crimp position)
        crimpCable();
        if (!machineState.isRunning) { disableMotors(); return; }  // E-stop
    }

    // Step 5: Feed end crimp length (material to be cut off)
    if (endCrimpLength > 0 && machineState.isRunning) {
        feedCable(endCrimpLength);
        if (!machineState.isRunning) { disableMotors(); return; }  // E-stop
    }

    if (!machineState.isRunning) { disableMotors(); return; }  // E-stop

    // Step 6: Move servo to cut position
    setServoPosition(advancedSettings.servoCutPosition);

    if (!machineState.isRunning) { disableMotors(); return; }  // E-stop

    // Step 7: Cut the cable (servo in cut position)
    cutCable();

    if (!machineState.isRunning) { disableMotors(); return; }  // E-stop

    // Step 8: Return servo to default position
    setServoPosition(advancedSettings.servoCrimpPosition);

    machineState.currentOperation = "Complete";
    disableMotors();
}

void startJob() {
    if (machineState.isRunning) {
        Serial.println("Job already running!");
        return;
    }

    machineState.isRunning = true;
    machineState.completed = 0;

    float totalLength = machineState.startCrimp + machineState.cableInner + machineState.endCrimp;
    Serial.printf("Starting job: %d cables, Total: %.1fmm (%.1f + %.1f + %.1f)\n",
                  machineState.quantity,
                  totalLength,
                  machineState.startCrimp,
                  machineState.cableInner,
                  machineState.endCrimp);

    for (int i = 0; i < machineState.quantity; i++) {
        if (!machineState.isRunning) {
            break; // Job stopped
        }

        Serial.printf("Processing cable %d/%d\n", i+1, machineState.quantity);
        processCable(machineState.startCrimp, machineState.cableInner, machineState.endCrimp);
        machineState.completed = i + 1;

        delay(100); // Brief pause between cables
    }

    machineState.isRunning = false;
    machineState.currentOperation = "Job Complete";
    Serial.println("Job complete!");
}

void stopJob() {
    machineState.isRunning = false;
    machineState.currentOperation = "Stopped";
    disableMotors();
    Serial.println("Job stopped");
}

// ============================================================================
// MANUAL CONTROL FUNCTIONS
// ============================================================================

// Motor 1 (Feed) manual control
void jogMotor1(int steps, int speed) {
    enableMotors();
    motor1.setMaxSpeed(speed);
    motor1.move(steps);

    while (motor1.distanceToGo() != 0) {
        motor1.run();
        yield();
    }
}

// Motor 2 (Cutter) manual control
void jogMotor2(int steps, int speed) {
    enableMotors();
    motor2.setMaxSpeed(speed);
    motor2.move(steps);

    while (motor2.distanceToGo() != 0) {
        motor2.run();
        yield();
    }
}

// Servo manual control - move to specific angle
void moveServoTo(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    enableMotors();
    exitServo.write(angle);
    delay(500);

    Serial.printf("Servo moved to %d degrees\n", angle);
}

// ============================================================================
// EEPROM / PREFERENCES FUNCTIONS
// ============================================================================

void loadAdvancedSettings() {
    preferences.begin("settings", true);  // Read-only mode

    advancedSettings.motor1MaxSpeed = preferences.getInt("m1Speed", MOTOR_MAX_SPEED);
    advancedSettings.motor1Acceleration = preferences.getInt("m1Accel", MOTOR_ACCELERATION);
    advancedSettings.stepsPerMM = preferences.getInt("stepsPerMM", STEPS_PER_MM);

    advancedSettings.motor2MaxSpeed = preferences.getInt("m2Speed", MOTOR_MAX_SPEED);
    advancedSettings.motor2Acceleration = preferences.getInt("m2Accel", MOTOR_ACCELERATION);
    advancedSettings.motor2StepsPerRev = preferences.getInt("m2StepsRev", 1600);

    advancedSettings.servoCutPosition = preferences.getInt("servoCut", SERVO_CUT_POSITION);
    advancedSettings.servoCrimpPosition = preferences.getInt("servoCrimp", SERVO_CRIMP_POSITION);

    preferences.end();

    Serial.println("Advanced settings loaded from EEPROM");
    Serial.printf("  Motor1: Speed=%d Accel=%d Steps/MM=%d | Motor2: Speed=%d Accel=%d Steps/Rev=%d\n",
                  advancedSettings.motor1MaxSpeed,
                  advancedSettings.motor1Acceleration,
                  advancedSettings.stepsPerMM,
                  advancedSettings.motor2MaxSpeed,
                  advancedSettings.motor2Acceleration,
                  advancedSettings.motor2StepsPerRev);
}

void saveAdvancedSettings() {
    preferences.begin("settings", false);  // Read-write mode

    preferences.putInt("m1Speed", advancedSettings.motor1MaxSpeed);
    preferences.putInt("m1Accel", advancedSettings.motor1Acceleration);
    preferences.putInt("stepsPerMM", advancedSettings.stepsPerMM);

    preferences.putInt("m2Speed", advancedSettings.motor2MaxSpeed);
    preferences.putInt("m2Accel", advancedSettings.motor2Acceleration);
    preferences.putInt("m2StepsRev", advancedSettings.motor2StepsPerRev);

    preferences.putInt("servoCut", advancedSettings.servoCutPosition);
    preferences.putInt("servoCrimp", advancedSettings.servoCrimpPosition);

    preferences.end();

    Serial.println("Advanced settings saved to EEPROM");
}

void savePreset(int index, const CablePreset& preset) {
    if (index < 0 || index > 9) {
        Serial.println("ERROR: Preset index out of range (0-9)");
        return;
    }

    String ns = "preset" + String(index);
    preferences.begin(ns.c_str(), false);  // Read-write mode

    preferences.putString("partNum", preset.partNumber);
    preferences.putString("partName", preset.partName);
    preferences.putFloat("startCrimp", preset.startCrimp);
    preferences.putFloat("cableInner", preset.cableInner);
    preferences.putFloat("endCrimp", preset.endCrimp);

    preferences.end();

    Serial.printf("Preset %d saved: %s - %s\n", index, preset.partNumber.c_str(), preset.partName.c_str());
}

CablePreset loadPreset(int index) {
    CablePreset preset;

    if (index < 0 || index > 9) {
        Serial.println("ERROR: Preset index out of range (0-9)");
        return preset;
    }

    String ns = "preset" + String(index);
    preferences.begin(ns.c_str(), true);  // Read-only mode

    preset.partNumber = preferences.getString("partNum", "");
    preset.partName = preferences.getString("partName", "");
    preset.startCrimp = preferences.getFloat("startCrimp", 0.0);
    preset.cableInner = preferences.getFloat("cableInner", 0.0);
    preset.endCrimp = preferences.getFloat("endCrimp", 0.0);

    preferences.end();

    return preset;
}

void deletePreset(int index) {
    if (index < 0 || index > 9) {
        Serial.println("ERROR: Preset index out of range (0-9)");
        return;
    }

    String ns = "preset" + String(index);
    preferences.begin(ns.c_str(), false);
    preferences.clear();  // Clear all keys in this namespace
    preferences.end();

    Serial.printf("Preset %d deleted\n", index);
}

String loadPresetList() {
    JsonDocument doc;
    JsonArray presets = doc["presets"].to<JsonArray>();

    for (int i = 0; i < 10; i++) {
        CablePreset preset = loadPreset(i);

        // Only include presets that have been saved (non-empty part number)
        if (preset.partNumber.length() > 0) {
            JsonObject presetObj = presets.add<JsonObject>();
            presetObj["index"] = i;
            presetObj["partNumber"] = preset.partNumber;
            presetObj["partName"] = preset.partName;
            presetObj["startCrimp"] = preset.startCrimp;
            presetObj["cableInner"] = preset.cableInner;
            presetObj["endCrimp"] = preset.endCrimp;

            float totalLength = preset.startCrimp + preset.cableInner + preset.endCrimp;
            presetObj["totalLength"] = totalLength;
        }
    }

    String response;
    serializeJson(doc, response);
    return response;
}

void saveLastJob() {
    preferences.begin("lastJob", false);  // Read-write mode

    preferences.putFloat("startCrimp", lastJob.startCrimp);
    preferences.putFloat("cableInner", lastJob.cableInner);
    preferences.putFloat("endCrimp", lastJob.endCrimp);
    preferences.putInt("quantity", lastJob.quantity);

    preferences.end();

    Serial.println("Last job saved to EEPROM");
}

void loadLastJob() {
    preferences.begin("lastJob", true);  // Read-only mode

    lastJob.startCrimp = preferences.getFloat("startCrimp", 10.0);
    lastJob.cableInner = preferences.getFloat("cableInner", 100.0);
    lastJob.endCrimp = preferences.getFloat("endCrimp", 10.0);
    lastJob.quantity = preferences.getInt("quantity", 1);

    preferences.end();

    Serial.printf("Last job loaded: %.1f + %.1f + %.1f mm, qty %d\n",
                  lastJob.startCrimp, lastJob.cableInner, lastJob.endCrimp, lastJob.quantity);
}

// ============================================================================
// WEB SERVER HANDLERS
// ============================================================================

// Serve the main HTML page - stored in PROGMEM (flash) to save RAM
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Cable Cutter Control</title>
    <style>
        * { margin: 0; padding: 0; box-sizing: border-box; }
        body {
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
            background: linear-gradient(135deg, #0a0e27 0%, #16213e 100%);
            min-height: 100vh;
            padding: 20px;
            color: #e0e0e0;
        }
        .container {
            max-width: 1400px;
            margin: 0 auto;
        }
        .grid-2col {
            display: grid;
            grid-template-columns: 35fr 65fr;
            gap: 20px;
        }
        @media (max-width: 1024px) {
            .grid-2col {
                grid-template-columns: 1fr;
            }
        }
        .header {
            display: flex;
            justify-content: space-between;
            align-items: center;
            margin-bottom: 30px;
            padding: 20px 30px;
            background: rgba(15, 52, 96, 0.4);
            backdrop-filter: blur(10px);
            border-radius: 16px;
            border: 1px solid rgba(26, 84, 144, 0.5);
        }
        .header-left {
            display: flex;
            flex-direction: column;
            gap: 8px;
        }
        .firmware-version {
            font-size: 11px;
            color: #7fa3c7;
            letter-spacing: 1px;
            text-transform: uppercase;
        }
        .header h1 {
            color: #00d9ff;
            font-size: 28px;
            text-shadow: 0 0 20px rgba(0, 217, 255, 0.5);
            margin: 0;
            letter-spacing: 3px;
            font-weight: 700;
            cursor: pointer;
            transition: all 0.5s ease;
        }
        .connection-status {
            display: flex;
            align-items: center;
            gap: 10px;
            background: rgba(0, 0, 0, 0.4);
            padding: 10px 20px;
            border-radius: 24px;
            border: 1px solid #1a5490;
            font-size: 14px;
            font-weight: 600;
        }
        .status-dot {
            width: 12px;
            height: 12px;
            border-radius: 50%;
            background: #06ffa5;
            box-shadow: 0 0 10px #06ffa5;
            animation: pulse-dot 2s infinite;
        }
        .status-dot.offline {
            background: #ff006e;
            box-shadow: 0 0 10px #ff006e;
        }
        @keyframes pulse-dot {
            0%, 100% { opacity: 1; transform: scale(1); }
            50% { opacity: 0.7; transform: scale(1.1); }
        }
        .card {
            background: rgba(15, 52, 96, 0.5);
            backdrop-filter: blur(10px);
            border-radius: 16px;
            padding: 24px;
            margin-bottom: 20px;
            box-shadow: 0 4px 20px rgba(0, 0, 0, 0.4);
            border: 1px solid rgba(26, 84, 144, 0.4);
            transition: all 0.3s ease;
        }
        .card:hover {
            border-color: rgba(0, 217, 255, 0.3);
            box-shadow: 0 8px 32px rgba(0, 0, 0, 0.5);
        }
        .card-title {
            color: #00d9ff;
            font-size: 16px;
            font-weight: 700;
            margin-bottom: 20px;
            text-transform: uppercase;
            letter-spacing: 2px;
            padding-bottom: 12px;
            border-bottom: 2px solid rgba(0, 217, 255, 0.2);
        }
        .notification {
            position: fixed;
            top: 20px;
            right: 20px;
            max-width: 350px;
            padding: 15px 20px;
            background: linear-gradient(135deg, #00d9ff 0%, #00a8cc 100%);
            color: #0f3460;
            border-radius: 8px;
            box-shadow: 0 4px 12px rgba(0, 217, 255, 0.4);
            display: none;
            z-index: 1000;
            font-weight: 600;
            animation: slideIn 0.3s ease;
        }
        @keyframes slideIn {
            from { transform: translateX(400px); opacity: 0; }
            to { transform: translateX(0); opacity: 1; }
        }
        .notification.show { display: block; }
        .status-grid {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(200px, 1fr));
            gap: 16px;
        }
        .status-item {
            background: rgba(0, 0, 0, 0.3);
            padding: 16px;
            border-radius: 12px;
            border: 1px solid rgba(26, 84, 144, 0.3);
            text-align: center;
        }
        .status-label {
            font-size: 12px;
            color: #7fa3c7;
            text-transform: uppercase;
            letter-spacing: 1px;
            margin-bottom: 8px;
        }
        .status-value {
            font-size: 24px;
            font-weight: 700;
            color: #00d9ff;
            text-shadow: 0 0 10px rgba(0, 217, 255, 0.3);
        }
        .status-value.running {
            animation: pulse-glow 1.5s infinite;
        }
        @keyframes pulse-glow {
            0%, 100% { text-shadow: 0 0 10px rgba(0, 217, 255, 0.5); }
            50% { text-shadow: 0 0 20px rgba(0, 217, 255, 0.8); }
        }
        .progress-bar-container {
            width: 100%;
            height: 8px;
            background: rgba(0, 0, 0, 0.3);
            border-radius: 4px;
            overflow: hidden;
            margin-top: 12px;
        }
        .progress-bar {
            height: 100%;
            background: linear-gradient(90deg, #06ffa5, #00d9ff);
            width: 0%;
            transition: width 0.3s ease;
            box-shadow: 0 0 10px rgba(6, 255, 165, 0.5);
        }
        .input-group {
            margin: 20px 0;
        }
        .input-group.small {
            max-width: 200px;
        }
        .cable-layout {
            display: flex;
            align-items: center;
            gap: 10px;
            margin: 25px 0;
            padding: 20px 0;
        }
        .cable-segment {
            flex: 2;
            text-align: center;
        }
        .quantity-segment {
            flex: 1;
            text-align: center;
            padding-left: 20px;
            border-left: 2px solid rgba(0, 217, 255, 0.2);
        }
        .quantity-segment input {
            border-color: #06ffa5 !important;
            background: rgba(6, 255, 165, 0.05) !important;
        }
        .quantity-segment input:focus {
            border-color: #06ffa5 !important;
            box-shadow: 0 0 10px rgba(6, 255, 165, 0.3) !important;
        }
        .cable-segment label,
        .quantity-segment label {
            display: block;
            margin-bottom: 12px;
            font-weight: bold;
            color: #00d9ff;
            font-size: 16px;
        }
        .cable-segment input,
        .quantity-segment input {
            padding: 16px;
            font-size: 18px;
        }
        .cable-divider {
            font-size: 28px;
            color: #00d9ff;
            font-weight: bold;
            text-shadow: 0 0 10px rgba(0, 217, 255, 0.5);
        }
        label {
            display: block;
            margin-bottom: 8px;
            font-weight: bold;
            color: #00d9ff;
        }
        input[type="number"] {
            width: 100%;
            padding: 12px;
            border: 2px solid #1a5490;
            border-radius: 8px;
            font-size: 16px;
            transition: all 0.3s;
            text-align: center;
            background: #16213e;
            color: #e0e0e0;
        }
        input[type="number"]:focus {
            outline: none;
            border-color: #00d9ff;
            box-shadow: 0 0 10px rgba(0, 217, 255, 0.3);
        }
        .controls-grid {
            display: grid;
            grid-template-columns: repeat(2, 1fr);
            gap: 12px;
            margin-top: 20px;
        }
        .control-btn {
            padding: 18px 24px;
            font-size: 15px;
            font-weight: 600;
            border: none;
            border-radius: 12px;
            cursor: pointer;
            transition: all 0.3s;
            text-transform: uppercase;
            letter-spacing: 1.5px;
            position: relative;
            overflow: hidden;
        }
        .control-btn::before {
            content: '';
            position: absolute;
            top: 50%;
            left: 50%;
            width: 0;
            height: 0;
            border-radius: 50%;
            background: rgba(255, 255, 255, 0.2);
            transform: translate(-50%, -50%);
            transition: width 0.6s, height 0.6s;
        }
        .control-btn:active::before {
            width: 300px;
            height: 300px;
        }
        .btn-full {
            grid-column: 1 / -1;
        }
        .btn-primary {
            background: linear-gradient(135deg, #00d9ff 0%, #00a8cc 100%);
            color: #0f3460;
            box-shadow: 0 4px 15px rgba(0, 217, 255, 0.3);
        }
        .btn-primary:hover {
            transform: translateY(-3px);
            box-shadow: 0 12px 30px rgba(0, 217, 255, 0.6);
        }
        .btn-secondary {
            background: rgba(26, 84, 144, 0.3);
            color: #00d9ff;
            border: 2px solid #1a5490;
        }
        .btn-secondary:hover {
            background: rgba(26, 84, 144, 0.5);
            border-color: #00d9ff;
            box-shadow: 0 8px 20px rgba(0, 217, 255, 0.2);
        }
        .btn-danger {
            background: linear-gradient(135deg, #ff006e 0%, #cc0055 100%);
            color: white;
            box-shadow: 0 4px 15px rgba(255, 0, 110, 0.4);
        }
        .btn-danger:hover {
            background: linear-gradient(135deg, #ff1a7f 0%, #dd0066 100%);
            transform: translateY(-3px);
            box-shadow: 0 12px 30px rgba(255, 0, 110, 0.6);
        }
        .btn-success {
            background: linear-gradient(135deg, #06ffa5 0%, #00cc7e 100%);
            color: #0f3460;
            box-shadow: 0 4px 15px rgba(6, 255, 165, 0.4);
        }
        .btn-success:hover {
            background: linear-gradient(135deg, #1affa8 0%, #00dd88 100%);
            transform: translateY(-3px);
            box-shadow: 0 12px 30px rgba(6, 255, 165, 0.6);
        }
        .btn-disabled {
            opacity: 0.5;
            cursor: not-allowed;
            pointer-events: none;
        }
        .hidden {
            display: none !important;
        }
        /* Total Length Display */
        .total-length {
            margin-top: 20px;
            padding: 18px;
            background: rgba(6, 255, 165, 0.1);
            border: 2px solid #06ffa5;
            border-radius: 8px;
            text-align: center;
            font-weight: bold;
            color: #06ffa5;
            font-size: 20px;
        }
        /* Modal Styles */
        .modal-overlay {
            display: none;
            position: fixed;
            top: 0;
            left: 0;
            right: 0;
            bottom: 0;
            background: rgba(0, 0, 0, 0.8);
            backdrop-filter: blur(5px);
            z-index: 2000;
            align-items: center;
            justify-content: center;
        }
        .modal-overlay.show {
            display: flex;
        }
        .modal {
            background: rgba(15, 52, 96, 0.95);
            border: 2px solid #00d9ff;
            border-radius: 16px;
            padding: 30px;
            max-width: 500px;
            width: 90%;
            box-shadow: 0 20px 60px rgba(0, 0, 0, 0.8);
        }
        .modal-title {
            color: #00d9ff;
            font-size: 22px;
            font-weight: 700;
            margin-bottom: 24px;
            text-transform: uppercase;
            letter-spacing: 2px;
        }
        .modal-buttons {
            display: flex;
            gap: 12px;
            margin-top: 24px;
        }
        .modal-buttons .control-btn {
            flex: 1;
        }
        /* Preset List */
        .preset-list {
            max-height: 300px;
            overflow-y: auto;
            margin-top: 16px;
        }
        .preset-item {
            background: rgba(0, 0, 0, 0.3);
            border: 1px solid #1a5490;
            border-radius: 8px;
            padding: 12px;
            margin-bottom: 8px;
            display: flex;
            justify-content: space-between;
            align-items: center;
            transition: all 0.3s;
            cursor: pointer;
        }
        .preset-item:hover {
            border-color: #00d9ff;
            background: rgba(0, 217, 255, 0.05);
            transform: translateY(-2px);
            box-shadow: 0 4px 12px rgba(0, 217, 255, 0.2);
        }
        .preset-info {
            flex: 1;
        }
        .preset-part {
            color: #00d9ff;
            font-weight: 700;
            font-size: 14px;
        }
        .preset-name {
            color: #7fa3c7;
            font-size: 12px;
            margin-top: 4px;
        }
        .preset-length {
            color: #06ffa5;
            font-size: 12px;
            margin-top: 4px;
        }
        .preset-actions {
            display: flex;
            gap: 8px;
        }
        .btn-icon {
            padding: 8px 12px;
            font-size: 12px;
            border: none;
            border-radius: 6px;
            cursor: pointer;
            transition: all 0.3s;
            font-weight: 600;
        }
        .btn-load {
            background: linear-gradient(135deg, #00d9ff 0%, #00a8cc 100%);
            color: #0f3460;
        }
        .btn-delete {
            background: linear-gradient(135deg, #ff006e 0%, #cc0055 100%);
            color: white;
        }
        /* Collapsible Section */
        .collapsible {
            cursor: pointer;
            user-select: none;
            display: flex;
            justify-content: space-between;
            align-items: center;
        }
        .collapsible-indicator {
            font-size: 14px;
            transition: transform 0.3s;
        }
        .collapsible.active .collapsible-indicator {
            transform: rotate(180deg);
        }
        .collapsible-content {
            max-height: 0;
            overflow: hidden;
            transition: max-height 0.3s ease;
        }
        .collapsible-content.active {
            max-height: 2500px;
            overflow-y: auto;
        }
        /* Tuning Section Containers */
        .tuning-section {
            background: rgba(0, 0, 0, 0.4);
            border: 2px solid rgba(0, 217, 255, 0.3);
            border-radius: 12px;
            padding: 20px;
            margin-bottom: 20px;
        }
        .tuning-section h3 {
            color: #06ffa5;
            font-size: 14px;
            margin-bottom: 16px;
            text-transform: uppercase;
            letter-spacing: 1px;
            padding-bottom: 12px;
            border-bottom: 2px solid rgba(6, 255, 165, 0.3);
        }
        /* Settings Grid */
        .settings-grid {
            display: grid;
            grid-template-columns: repeat(2, 1fr);
            gap: 16px;
            margin-top: 20px;
        }
        .settings-grid .input-group {
            margin: 0;
        }
        .settings-grid label {
            font-size: 13px;
        }
        /* Preset Modal Input Styling */
        .modal input[type="text"],
        .modal input[type="number"] {
            padding: 16px;
            font-size: 18px;
            font-weight: 600;
        }
        .modal label {
            font-size: 15px;
            margin-bottom: 10px;
        }
        /* Pause Banner */
        .pause-banner {
            display: none;
            position: fixed;
            top: 50%;
            left: 50%;
            transform: translate(-50%, -50%);
            background: rgba(15, 52, 96, 0.98);
            border: 3px solid #ff006e;
            border-radius: 16px;
            padding: 40px 60px;
            z-index: 3000;
            box-shadow: 0 20px 60px rgba(0, 0, 0, 0.9);
            text-align: center;
        }
        .pause-banner.show {
            display: block;
        }
        .pause-banner h2 {
            color: #ff006e;
            font-size: 32px;
            margin-bottom: 30px;
            text-transform: uppercase;
            letter-spacing: 3px;
        }
        .pause-banner-buttons {
            display: flex;
            gap: 20px;
            justify-content: center;
        }
        /* Status Banner */
        .status-banner {
            padding: 20px;
            border-radius: 12px;
            margin-bottom: 20px;
            text-align: center;
            transition: all 0.5s ease;
            border: 2px solid transparent;
        }
        .status-banner.idle {
            background: linear-gradient(135deg, rgba(0, 123, 255, 0.2) 0%, rgba(0, 87, 181, 0.2) 100%);
            border-color: #007bff;
        }
        .status-banner.running {
            background: linear-gradient(135deg, rgba(255, 193, 7, 0.2) 0%, rgba(230, 138, 0, 0.2) 100%);
            border-color: #ffc107;
            animation: pulse-border 2s infinite;
        }
        .status-banner.complete {
            background: linear-gradient(135deg, rgba(6, 255, 165, 0.2) 0%, rgba(0, 204, 126, 0.2) 100%);
            border-color: #06ffa5;
        }
        @keyframes pulse-border {
            0%, 100% { border-color: #ffc107; }
            50% { border-color: #ffeb3b; }
        }
        .status-banner-title {
            font-size: 28px;
            font-weight: 700;
            text-transform: uppercase;
            letter-spacing: 3px;
            margin-bottom: 10px;
        }
        .status-banner.idle .status-banner-title { color: #007bff; }
        .status-banner.running .status-banner-title { color: #ffc107; }
        .status-banner.complete .status-banner-title { color: #06ffa5; }
        .status-banner-subtitle {
            font-size: 18px;
            color: #7fa3c7;
        }
        .status-banner-progress {
            margin-top: 15px;
            font-size: 24px;
            font-weight: 700;
        }
        .status-banner.running .status-banner-progress { color: #ffc107; }
        /* Two-column instructions layout */
        .instructions-columns {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 30px;
        }
        @media (max-width: 1024px) {
            .instructions-columns {
                grid-template-columns: 1fr;
            }
        }
        /* Instruction section containers */
        .instruction-section {
            background: rgba(0, 0, 0, 0.3);
            border-left: 4px solid;
            padding: 20px;
            border-radius: 8px;
            margin-bottom: 20px;
        }
        .instruction-section:last-child {
            margin-bottom: 0;
        }
        .instruction-section.safety { border-color: #ff006e; }
        .instruction-section.loading { border-color: #00d9ff; }
        .instruction-section.startup { border-color: #06ffa5; }
        .instruction-section.operation { border-color: #00d9ff; }
        .instruction-section.debugging { border-color: #ffc107; }
        .instruction-section h3 {
            margin-top: 0;
            margin-bottom: 15px;
        }
        .instruction-section ul,
        .instruction-section ol {
            line-height: 1.8;
            color: #e0e0e0;
            margin: 0;
        }
        .instruction-section li {
            margin-bottom: 8px;
        }
        .instruction-section li:last-child {
            margin-bottom: 0;
        }
    </style>
</head>
<body>
    <div id="notification" class="notification"></div>

    <div class="container">
        <div class="header">
            <div class="header-left">
                <h1 id="mainTitle">CABLE CUTTER CONTROL</h1>
                <div class="firmware-version">Firmware v1.0.0</div>
            </div>
            <div class="connection-status">
                <div class="status-dot" id="connectionDot"></div>
                <span id="connectionText">Connected</span>
            </div>
        </div>

        <!-- Status Banner -->
        <div id="statusBanner" class="status-banner idle">
            <div class="status-banner-title" id="bannerTitle">MACHINE IDLE</div>
            <div class="status-banner-subtitle" id="bannerSubtitle">Awaiting Job</div>
            <div class="status-banner-progress" id="bannerProgress" style="display: none;"></div>
        </div>

        <!-- Two Column Layout -->
        <div class="grid-2col">
            <!-- LEFT COLUMN -->
            <div>
                <!-- Main Controls Card -->
                <div class="card">
                    <div class="card-title">Main Controls</div>
                    <div class="controls-grid">
                        <button id="startJobBtn" class="control-btn btn-primary btn-full" onclick="startJob()">Start Job</button>
                        <button id="repeatLastBtn" class="control-btn btn-success" onclick="repeatLastJob()">Repeat Last</button>
                        <button id="emergencyStopBtn" class="control-btn btn-danger btn-full hidden" onclick="stopJob()">Emergency Stop</button>
                        <button id="pauseBtn" class="control-btn btn-secondary hidden" onclick="pauseJob()">Pause</button>
                    </div>
                </div>

                <!-- Cable Presets Card -->
                <div class="card">
                    <div class="card-title">Cable Presets</div>
                    <button class="control-btn btn-primary btn-full" onclick="openPresetModal()">Create New Preset</button>
                    <div class="preset-list" id="presetList">
                        <!-- Presets will be loaded here -->
                    </div>
                </div>
            </div>

            <!-- RIGHT COLUMN -->
            <div>
                <!-- System Status Card -->
                <div class="card">
                    <div class="card-title">System Status</div>
                    <div class="status-grid">
                        <div class="status-item">
                            <div class="status-label">Operation</div>
                            <div class="status-value" id="status">Idle</div>
                        </div>
                        <div class="status-item">
                            <div class="status-label">Progress</div>
                            <div class="status-value" id="progress">0/0</div>
                        </div>
                        <div class="status-item">
                            <div class="status-label">Loaded Preset</div>
                            <div class="status-value" id="loadedPreset" style="font-size: 16px;">None</div>
                        </div>
                    </div>
                    <div class="progress-bar-container">
                        <div class="progress-bar" id="progressBar"></div>
                    </div>
                </div>

                <!-- Cable Configuration Card -->
                <div class="card">
                    <div class="card-title">Cable Configuration</div>
                    <div class="cable-layout">
                        <div class="cable-segment">
                            <label for="startCrimp">Start Crimp (mm)</label>
                            <input type="number" id="startCrimp" value="10" min="0" step="0.1" oninput="calculateTotalLength()">
                        </div>
                        <div class="cable-divider">━━</div>
                        <div class="cable-segment">
                            <label for="cableInner">Cable Inner (mm)</label>
                            <input type="number" id="cableInner" value="100" min="1" step="0.1" oninput="calculateTotalLength()">
                        </div>
                        <div class="cable-divider">━━</div>
                        <div class="cable-segment">
                            <label for="endCrimp">End Crimp (mm)</label>
                            <input type="number" id="endCrimp" value="10" min="0" step="0.1" oninput="calculateTotalLength()">
                        </div>
                        <div class="cable-divider">│</div>
                        <div class="quantity-segment">
                            <label for="quantity">Quantity</label>
                            <input type="number" id="quantity" value="1" min="1">
                        </div>
                    </div>
                    <div class="total-length" id="totalLength">Total Length: 120.0 mm</div>
                </div>

                <!-- Advanced Settings Card -->
                <div class="card">
                    <div class="card-title collapsible" onclick="toggleCollapsible(this)">
                        Advanced Settings & Tuning
                        <span class="collapsible-indicator">▼</span>
                    </div>
                    <div class="collapsible-content">

                        <!-- System Tools Section -->
                        <div class="tuning-section">
                            <h3>System Tools</h3>
                            <div class="controls-grid">
                                <button class="control-btn btn-secondary" onclick="testServo()">Test Servo</button>
                                <button class="control-btn btn-secondary" onclick="flashLED()">Flash LED</button>
                            </div>
                        </div>

                        <!-- Motor 1 Configuration (Feed Motor) -->
                        <div class="tuning-section">
                            <h3>Motor 1 - Feed Motor (1/8 Microstepping)</h3>
                            <div class="settings-grid">
                                <div class="input-group">
                                    <label for="motor1MaxSpeed">Max Speed (steps/s)</label>
                                    <input type="number" id="motor1MaxSpeed" min="100" max="5000" step="100">
                                </div>
                                <div class="input-group">
                                    <label for="motor1Acceleration">Acceleration (steps/s²)</label>
                                    <input type="number" id="motor1Acceleration" min="100" max="2000" step="50">
                                </div>
                            </div>
                            <div class="input-group">
                                <label for="stepsPerMM">Steps Per MM (Feed Calibration)</label>
                                <input type="number" id="stepsPerMM" min="1" max="500" step="1">
                            </div>
                            <div class="input-group">
                                <label for="motor1TestDistance">Test Distance (mm)</label>
                                <input type="number" id="motor1TestDistance" min="1" max="100" step="1" value="10">
                            </div>
                            <div style="display: flex; gap: 8px; margin-top: 12px;">
                                <button class="control-btn btn-secondary" onclick="testMotor1Reverse()" style="flex: 1; font-size: 13px; padding: 10px;">◀ Rev</button>
                                <button class="control-btn btn-secondary" onclick="testMotor1Forward()" style="flex: 1; font-size: 13px; padding: 10px;">▶ Fwd</button>
                            </div>
                            <button class="control-btn btn-success btn-full" onclick="updateMotor1Config()" style="margin-top: 12px;">Update Motor 1 Config</button>
                        </div>

                        <!-- Motor 2 Configuration (Cutter Motor) -->
                        <div class="tuning-section">
                            <h3>Motor 2 - Cutter Motor (1/8 Microstepping)</h3>
                            <div class="settings-grid">
                                <div class="input-group">
                                    <label for="motor2MaxSpeed">Max Speed (steps/s)</label>
                                    <input type="number" id="motor2MaxSpeed" min="100" max="5000" step="100">
                                </div>
                                <div class="input-group">
                                    <label for="motor2Acceleration">Acceleration (steps/s²)</label>
                                    <input type="number" id="motor2Acceleration" min="100" max="2000" step="50">
                                </div>
                            </div>
                            <div class="input-group">
                                <label for="motor2StepsPerRev">Steps Per Revolution</label>
                                <input type="number" id="motor2StepsPerRev" min="100" max="10000" step="1">
                            </div>
                            <div class="input-group">
                                <label for="motor2TestDistance">Test Distance (mm)</label>
                                <input type="number" id="motor2TestDistance" min="1" max="100" step="1" value="10">
                            </div>
                            <div style="display: flex; gap: 8px; margin-top: 12px;">
                                <button class="control-btn btn-secondary" onclick="testMotor2Reverse()" style="flex: 1; font-size: 13px; padding: 10px;">◀ Rev</button>
                                <button class="control-btn btn-secondary" onclick="testMotor2Forward()" style="flex: 1; font-size: 13px; padding: 10px;">▶ Fwd</button>
                            </div>
                            <button class="control-btn btn-success btn-full" onclick="updateMotor2Config()" style="margin-top: 12px;">Update Motor 2 Config</button>
                        </div>

                        <!-- Servo Tuning Section -->
                        <div class="tuning-section">
                            <h3>Servo Position Tuning</h3>
                            <div style="padding: 16px; background: rgba(0, 0, 0, 0.3); border-radius: 8px; margin-bottom: 16px;">
                                <label style="font-size: 13px; color: #00d9ff; margin-bottom: 12px; display: block;">Test Servo Position</label>
                                <input type="range" id="servoTestAngle" min="0" max="180" value="90"
                                       oninput="document.getElementById('servoTestValue').textContent = this.value"
                                       style="width: 100%; margin-bottom: 12px;">
                                <div style="text-align: center; color: #00d9ff; font-size: 24px; font-weight: bold; margin-bottom: 12px;">
                                    <span id="servoTestValue">90</span>°
                                </div>
                                <button class="control-btn btn-secondary btn-full" onclick="testServoPosition()">Test Position</button>
                            </div>
                            <div class="settings-grid">
                                <div class="input-group">
                                    <label for="servoCutPosition">Cut Position (°)</label>
                                    <input type="number" id="servoCutPosition" min="0" max="180" step="1">
                                    <button class="control-btn btn-secondary btn-full" onclick="setCurrentAsCut()" style="margin-top: 8px; font-size: 12px; padding: 8px;">Set Current as Cut</button>
                                </div>
                                <div class="input-group">
                                    <label for="servoCrimpPosition">Default/Crimp Position (°)</label>
                                    <input type="number" id="servoCrimpPosition" min="0" max="180" step="1">
                                    <button class="control-btn btn-secondary btn-full" onclick="setCurrentAsDefault()" style="margin-top: 8px; font-size: 12px; padding: 8px;">Set Current as Default</button>
                                </div>
                            </div>
                            <button class="control-btn btn-success btn-full" onclick="updateServoConfig()" style="margin-top: 16px;">Update Servo Config</button>
                        </div>

                        <!-- Save All Section -->
                        <div style="text-align: center; padding-top: 12px; padding-bottom: 12px;">
                            <button class="control-btn btn-primary btn-full" onclick="saveAllSettings()" style="font-size: 16px; padding: 20px;">Save All Settings to EEPROM</button>
                        </div>
                    </div>
                </div>
            </div>
        </div>

        <!-- User Instructions & Safety Card (Full Width) -->
        <div class="card">
            <div class="card-title collapsible" onclick="toggleCollapsible(this)">
                User Instructions & Safety
                <span class="collapsible-indicator">▼</span>
            </div>
            <div class="collapsible-content">
                <div class="instructions-columns">
                    <div>
                        <div class="instruction-section safety">
                            <h3 style="color: #ff006e;">⚠️ SAFETY PRECAUTIONS</h3>
                            <ul>
                                <li><strong style="color: #ff006e;">Keep fingers clear</strong> - Cutter blade is dangerous</li>
                                <li><strong style="color: #ff006e;">Clear cable path</strong> - Ensure reel and feed path are obstruction-free</li>
                                <li><strong style="color: #ff006e;">Check toolhead</strong> - Verify cutter is free from obstruction and debris</li>
                                <li><strong style="color: #ff006e;">Power supply</strong> - Ensure proper connection before operation</li>
                                <li><strong style="color: #ff006e;">Clean machine</strong> - Remove cable strands and cutting debris regularly</li>
                                <li><strong style="color: #ff006e;">Monitor operations</strong> - Supervise machine during cutting jobs</li>
                            </ul>
                        </div>

                        <div class="instruction-section loading">
                            <h3 style="color: #00d9ff;">🔧 LOADING NEW CABLE</h3>
                            <ol>
                                <li><strong style="color: #00d9ff;">Power OFF</strong> - Turn machine off to prevent accidents</li>
                                <li><strong style="color: #00d9ff;">Mount reel</strong> - Place cable reel on holder with cable exiting from bottom for cleaner feed angle</li>
                                <li><strong style="color: #00d9ff;">Insert cable</strong> - Feed cable into entry point of feeder extruder</li>
                                <li><strong style="color: #00d9ff;">Seat between gears</strong> - Ensure cable sits properly between feeder gears</li>
                                <li><strong style="color: #00d9ff;">Push through</strong> - Continue pushing until cable appears in clear tube</li>
                                <li><strong style="color: #00d9ff;">Exit brass fitting</strong> - Keep pushing until cable exits fitting by cutter blades</li>
                                <li><strong style="color: #00d9ff;">Check servo position</strong> - Verify servo is straight ahead (default on boot)</li>
                                <li><strong style="color: #00d9ff;">Cutter position</strong> - Ensure cutter is fully open and at top position</li>
                            </ol>
                        </div>

                        <div class="instruction-section startup">
                            <h3 style="color: #06ffa5;">🚀 STARTUP PROCEDURE</h3>
                            <ol>
                                <li><strong style="color: #06ffa5;">Connect power</strong> - Plug in barrel jack to energize machine</li>
                                <li><strong style="color: #06ffa5;">Wait for boot</strong> - Allow a few moments for system startup</li>
                                <li><strong style="color: #06ffa5;">Check LED</strong> - Blue LED flashing = WiFi connection failed, Steady blue = Connected successfully</li>
                                <li><strong style="color: #06ffa5;">Access interface</strong> - Navigate to <a href="http://192.168.1.100/" target="_blank" style="color: #00d9ff;">http://192.168.1.100/</a></li>
                            </ol>
                        </div>
                    </div>

                    <div>
                        <div class="instruction-section operation">
                            <h3 style="color: #00d9ff;">✂️ OPERATION</h3>
                            <ul>
                                <li><strong style="color: #00d9ff;">Manual entry</strong> - Enter cable measurements directly in configuration fields</li>
                                <li><strong style="color: #00d9ff;">Use presets</strong> - Create/load preset configurations for known cable lengths</li>
                                <li><strong style="color: #00d9ff;">Start job</strong> - Click "Start Job" when machine is in ready state</li>
                                <li><strong style="color: #00d9ff;">Emergency stop</strong> - Use Stop button or press <strong style="color: #ff006e;">SPACEBAR</strong> to halt operation</li>
                                <li><strong style="color: #00d9ff;">Monitor progress</strong> - Watch machine during cutting to ensure correct operation</li>
                            </ul>
                        </div>

                        <div class="instruction-section debugging">
                            <h3 style="color: #ffc107;">🔍 DEBUGGING TIPS</h3>
                            <ul>
                                <li><strong style="color: #ffc107;">Cable not feeding</strong> - Check feeder gear alignment and tension</li>
                                <li><strong style="color: #ffc107;">Incomplete cuts</strong> - Verify servo cut position and blade sharpness</li>
                                <li><strong style="color: #ffc107;">Motor sounds bad</strong> - Check DIP switch microstepping settings (recommend "4")</li>
                                <li><strong style="color: #ffc107;">WiFi connection issues</strong> - Verify network settings and router connection</li>
                                <li><strong style="color: #ffc107;">Inconsistent lengths</strong> - Calibrate "Steps Per MM" in Advanced Settings</li>
                            </ul>
                        </div>
                    </div>
                </div>
            </div>
        </div>
    </div>

    <!-- Preset Modal -->
    <div id="presetModal" class="modal-overlay" onclick="closePresetModal(event)">
        <div class="modal" onclick="event.stopPropagation()">
            <div class="modal-title">Cable Preset</div>
            <div class="input-group">
                <label for="presetPartNumber">Part Number</label>
                <input type="text" id="presetPartNumber" placeholder="e.g., CB-001">
            </div>
            <div class="input-group">
                <label for="presetPartName">Part Name</label>
                <input type="text" id="presetPartName" placeholder="e.g., USB Cable">
            </div>
            <div class="input-group">
                <label for="presetStartCrimp">Start Crimp (mm)</label>
                <input type="number" id="presetStartCrimp" min="0" step="0.1" value="10">
            </div>
            <div class="input-group">
                <label for="presetCableInner">Cable Inner (mm)</label>
                <input type="number" id="presetCableInner" min="1" step="0.1" value="100">
            </div>
            <div class="input-group">
                <label for="presetEndCrimp">End Crimp (mm)</label>
                <input type="number" id="presetEndCrimp" min="0" step="0.1" value="10">
            </div>
            <input type="hidden" id="presetIndex" value="-1">
            <div class="modal-buttons">
                <button class="control-btn btn-primary" onclick="savePreset()">Save Preset</button>
                <button class="control-btn btn-secondary" onclick="closePresetModal()">Cancel</button>
            </div>
        </div>
    </div>

    <!-- Pause Banner -->
    <div id="pauseBanner" class="pause-banner">
        <h2>⏸ JOB PAUSED</h2>
        <div class="pause-banner-buttons">
            <button class="control-btn btn-success" onclick="resumeJob()" style="padding: 20px 40px; font-size: 18px;">Resume Job</button>
            <button class="control-btn btn-danger" onclick="cancelJob()" style="padding: 20px 40px; font-size: 18px;">Cancel Job</button>
        </div>
    </div>

    <script>
        let isConnected = true;
        let connectionCheckInterval;
        let currentLoadedPreset = null;  // Track currently loaded preset name

        function showNotification(message, duration = 3000) {
            const notification = document.getElementById('notification');
            notification.textContent = message;
            notification.classList.add('show');

            setTimeout(() => {
                notification.classList.remove('show');
            }, duration);
        }

        function updateConnectionStatus(connected) {
            const dot = document.getElementById('connectionDot');
            const text = document.getElementById('connectionText');

            if (connected) {
                dot.classList.remove('offline');
                text.textContent = 'Connected';
                isConnected = true;
            } else {
                dot.classList.add('offline');
                text.textContent = 'Disconnected';
                isConnected = false;
            }
        }

        function updateStatus() {
            fetch('/status')
                .then(response => {
                    if (!response.ok) throw new Error('Connection failed');
                    updateConnectionStatus(true);
                    return response.json();
                })
                .then(data => {
                    // Update status displays
                    const statusEl = document.getElementById('status');
                    statusEl.textContent = data.currentOperation;

                    if (data.isRunning) {
                        statusEl.classList.add('running');
                    } else {
                        statusEl.classList.remove('running');
                    }

                    // Update progress
                    document.getElementById('progress').textContent = data.completed + '/' + data.quantity;

                    // Update progress bar
                    const progressPercent = data.quantity > 0 ? (data.completed / data.quantity) * 100 : 0;
                    document.getElementById('progressBar').style.width = progressPercent + '%';

                    // Dynamic button visibility based on job state
                    const startJobBtn = document.getElementById('startJobBtn');
                    const repeatLastBtn = document.getElementById('repeatLastBtn');
                    const emergencyStopBtn = document.getElementById('emergencyStopBtn');
                    const pauseBtn = document.getElementById('pauseBtn');

                    if (data.isRunning) {
                        // Job running: hide Start/Repeat, show Emergency Stop/Pause (full width)
                        startJobBtn.classList.add('hidden');
                        repeatLastBtn.classList.add('hidden');
                        emergencyStopBtn.classList.remove('hidden');
                        pauseBtn.classList.remove('hidden');
                    } else {
                        // Job idle: show Start/Repeat, hide Emergency Stop/Pause
                        startJobBtn.classList.remove('hidden');
                        repeatLastBtn.classList.remove('hidden');
                        emergencyStopBtn.classList.add('hidden');
                        pauseBtn.classList.add('hidden');
                    }

                    // Update status banner
                    const banner = document.getElementById('statusBanner');
                    const bannerTitle = document.getElementById('bannerTitle');
                    const bannerSubtitle = document.getElementById('bannerSubtitle');
                    const bannerProgress = document.getElementById('bannerProgress');

                    if (data.isRunning) {
                        // AMBER - Job in progress
                        // Reset acknowledgment flag when a new job starts
                        if (data.completed < lastCompletedCount) {
                            userHasAcknowledgedCompletion = false;
                        }
                        lastCompletedCount = data.completed;

                        banner.className = 'status-banner running';
                        bannerTitle.textContent = 'JOB IN PROGRESS';
                        bannerSubtitle.textContent = data.currentOperation;
                        bannerProgress.style.display = 'block';
                        bannerProgress.textContent = `${data.completed} / ${data.quantity} Complete (${progressPercent.toFixed(0)}%)`;
                    } else if (data.completed > 0 && data.completed === data.quantity && data.quantity > 0 && !userHasAcknowledgedCompletion) {
                        // GREEN - Job completed (only show if user hasn't acknowledged yet)
                        jobJustCompleted = true;
                        banner.className = 'status-banner complete';
                        bannerTitle.textContent = 'JOB COMPLETE';
                        bannerSubtitle.textContent = `${data.completed} cables processed successfully`;
                        bannerProgress.style.display = 'none';
                    } else {
                        // BLUE - Idle/awaiting job
                        banner.className = 'status-banner idle';
                        bannerTitle.textContent = 'MACHINE IDLE';
                        bannerSubtitle.textContent = 'Awaiting Job';
                        bannerProgress.style.display = 'none';
                    }
                })
                .catch(error => {
                    updateConnectionStatus(false);
                    console.error('Status update failed:', error);
                });
        }

        function pauseJob() {
            // Trigger spacebar pause functionality
            if (jobPaused) {
                // Already paused, resume
                resumeJob();
            } else {
                // Pause the running job
                fetch('/status')
                    .then(response => response.json())
                    .then(data => {
                        if (data.isRunning) {
                            // Store job parameters for resume
                            pausedJobParams = {
                                startCrimp: data.startCrimp,
                                cableInner: data.cableInner,
                                endCrimp: data.endCrimp,
                                quantity: data.quantity,
                                completed: data.completed
                            };

                            // Pause the job (stop it)
                            stopJob();
                            jobPaused = true;

                            // Show pause banner
                            document.getElementById('pauseBanner').classList.add('show');
                        }
                    });
            }
        }

        function startJob() {
            const startCrimp = parseFloat(document.getElementById('startCrimp').value);
            const cableInner = parseFloat(document.getElementById('cableInner').value);
            const endCrimp = parseFloat(document.getElementById('endCrimp').value);

            const data = {
                startCrimp: startCrimp,
                cableInner: cableInner,
                endCrimp: endCrimp,
                quantity: parseInt(document.getElementById('quantity').value)
            };

            fetch('/start', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(data)
            })
            .then(response => response.json())
            .then(data => showNotification(data.message));
        }

        function stopJob() {
            fetch('/stop', { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(data.message));
        }

        function testServo() {
            fetch('/test-servo', { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(data.message));
        }

        function flashLED() {
            fetch('/flash-led', { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(data.message));
        }

        // Calculate total cable length
        function calculateTotalLength() {
            const startCrimp = parseFloat(document.getElementById('startCrimp').value) || 0;
            const cableInner = parseFloat(document.getElementById('cableInner').value) || 0;
            const endCrimp = parseFloat(document.getElementById('endCrimp').value) || 0;
            const total = startCrimp + cableInner + endCrimp;
            document.getElementById('totalLength').textContent = `Total Length: ${total.toFixed(1)} mm`;
        }

        // Repeat last job
        function repeatLastJob() {
            fetch('/api/repeatjob', { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(data.message));
        }

        // Toggle collapsible sections
        function toggleCollapsible(element) {
            const content = element.nextElementSibling;
            const isExpanding = !element.classList.contains('active');

            // Check if this is the advanced settings section
            const isAdvancedSettings = element.textContent.includes('Advanced Settings');

            if (isAdvancedSettings && isExpanding) {
                // Show warning for advanced settings
                if (!confirm('⚠️ SYSTEM CONFIGURATION SETTINGS\n\nOnly modify these settings if you know what you\'re doing.\nIncorrect settings may cause malfunction.\n\nContinue?')) {
                    return; // User cancelled, don't expand
                }
            }

            element.classList.toggle('active');
            content.classList.toggle('active');
        }

        // Load advanced settings from ESP32
        function loadSettings() {
            fetch('/api/settings')
                .then(response => response.json())
                .then(data => {
                    document.getElementById('motor1MaxSpeed').value = data.motor1MaxSpeed;
                    document.getElementById('motor1Acceleration').value = data.motor1Acceleration;
                    document.getElementById('stepsPerMM').value = data.stepsPerMM;
                    document.getElementById('motor2MaxSpeed').value = data.motor2MaxSpeed;
                    document.getElementById('motor2Acceleration').value = data.motor2Acceleration;
                    document.getElementById('motor2StepsPerRev').value = data.motor2StepsPerRev;
                    document.getElementById('servoCutPosition').value = data.servoCutPosition;
                    document.getElementById('servoCrimpPosition').value = data.servoCrimpPosition;
                    // Also set the test slider to current cut position
                    document.getElementById('servoTestAngle').value = data.servoCutPosition;
                    document.getElementById('servoTestValue').textContent = data.servoCutPosition;
                });
        }

        // Open preset modal
        function openPresetModal() {
            document.getElementById('presetIndex').value = '-1';
            document.getElementById('presetPartNumber').value = '';
            document.getElementById('presetPartName').value = '';
            document.getElementById('presetStartCrimp').value = '10';
            document.getElementById('presetCableInner').value = '100';
            document.getElementById('presetEndCrimp').value = '10';
            document.getElementById('presetModal').classList.add('show');
        }

        // Edit existing preset
        function editPreset(index) {
            fetch(`/api/preset?index=${index}`)
                .then(response => response.json())
                .then(data => {
                    document.getElementById('presetIndex').value = index;
                    document.getElementById('presetPartNumber').value = data.partNumber;
                    document.getElementById('presetPartName').value = data.partName;
                    document.getElementById('presetStartCrimp').value = data.startCrimp;
                    document.getElementById('presetCableInner').value = data.cableInner;
                    document.getElementById('presetEndCrimp').value = data.endCrimp;
                    document.getElementById('presetModal').classList.add('show');
                });
        }

        // Close preset modal
        function closePresetModal(event) {
            if (!event || event.target === event.currentTarget) {
                document.getElementById('presetModal').classList.remove('show');
            }
        }

        // Save preset
        function savePreset() {
            const partNumber = document.getElementById('presetPartNumber').value.trim();
            const partName = document.getElementById('presetPartName').value.trim();
            const existingIndex = parseInt(document.getElementById('presetIndex').value);

            if (!partNumber || !partName) {
                showNotification('Please fill in Part Number and Part Name');
                return;
            }

            // Check if editing existing preset
            if (existingIndex >= 0) {
                // Update existing preset
                const preset = {
                    index: existingIndex,
                    partNumber: partNumber,
                    partName: partName,
                    startCrimp: parseFloat(document.getElementById('presetStartCrimp').value),
                    cableInner: parseFloat(document.getElementById('presetCableInner').value),
                    endCrimp: parseFloat(document.getElementById('presetEndCrimp').value)
                };

                fetch('/api/preset', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(preset)
                })
                .then(response => response.json())
                .then(data => {
                    showNotification('Preset updated successfully');
                    closePresetModal();
                    loadPresets();
                });
            } else {
                // Create new preset - find first available slot (0-9)
                fetch('/api/presets')
                    .then(response => response.json())
                    .then(data => {
                        const usedIndices = data.presets.map(p => p.index);
                        let index = -1;
                        for (let i = 0; i < 10; i++) {
                            if (!usedIndices.includes(i)) {
                                index = i;
                                break;
                            }
                        }

                        if (index === -1) {
                            showNotification('Maximum 10 presets allowed. Delete one first.');
                            return;
                        }

                        const preset = {
                            index: index,
                            partNumber: partNumber,
                            partName: partName,
                            startCrimp: parseFloat(document.getElementById('presetStartCrimp').value),
                            cableInner: parseFloat(document.getElementById('presetCableInner').value),
                            endCrimp: parseFloat(document.getElementById('presetEndCrimp').value)
                        };

                        fetch('/api/preset', {
                            method: 'POST',
                            headers: { 'Content-Type': 'application/json' },
                            body: JSON.stringify(preset)
                        })
                        .then(response => response.json())
                        .then(data => {
                            showNotification(data.message);
                            closePresetModal();
                            loadPresets();
                        });
                    });
            }
        }

        // Load all presets
        function loadPresets() {
            fetch('/api/presets')
                .then(response => response.json())
                .then(data => {
                    const presetList = document.getElementById('presetList');
                    if (data.presets.length === 0) {
                        presetList.innerHTML = '<div style="text-align: center; color: #7fa3c7; padding: 20px;">No presets saved</div>';
                        return;
                    }

                    presetList.innerHTML = data.presets.map(preset => `
                        <div class="preset-item">
                            <div class="preset-info" onclick="loadPresetToForm(${preset.index})">
                                <div class="preset-part">${preset.partNumber}</div>
                                <div class="preset-name">${preset.partName}</div>
                                <div class="preset-length">${preset.totalLength.toFixed(1)} mm (${preset.startCrimp} + ${preset.cableInner} + ${preset.endCrimp})</div>
                            </div>
                            <div class="preset-actions">
                                <button class="btn-icon btn-load" onclick="loadPresetToForm(${preset.index})">Load</button>
                                <button class="btn-icon btn-load" onclick="editPreset(${preset.index})">Edit</button>
                                <button class="btn-icon btn-delete" onclick="deletePresetFunc(${preset.index})">Delete</button>
                            </div>
                        </div>
                    `).join('');
                });
        }

        // Load preset to cable configuration form
        function loadPresetToForm(index) {
            fetch(`/api/preset?index=${index}`)
                .then(response => response.json())
                .then(data => {
                    document.getElementById('startCrimp').value = data.startCrimp;
                    document.getElementById('cableInner').value = data.cableInner;
                    document.getElementById('endCrimp').value = data.endCrimp;
                    calculateTotalLength();

                    // Update loaded preset display
                    const presetName = `${data.partNumber} - ${data.partName}`;
                    document.getElementById('loadedPreset').textContent = presetName;
                    currentLoadedPreset = presetName;

                    showNotification(`Loaded: ${presetName}`);
                });
        }

        // Delete preset
        function deletePresetFunc(index) {
            if (confirm('Delete this preset?')) {
                fetch(`/api/preset?index=${index}`, { method: 'DELETE' })
                    .then(response => response.json())
                    .then(data => {
                        showNotification(data.message);
                        loadPresets();
                    });
            }
        }

        // Motor 1 Testing Functions
        function testMotor1Forward() {
            const speed = parseInt(document.getElementById('motor1MaxSpeed').value);
            const distance = parseFloat(document.getElementById('motor1TestDistance').value);
            const stepsPerMM = parseInt(document.getElementById('stepsPerMM').value);
            const steps = Math.round(distance * stepsPerMM);

            fetch(`/api/motor1/jog?steps=${steps}&speed=${speed}`, { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(`Motor 1 Forward ${distance}mm (${steps} steps)`));
        }

        function testMotor1Reverse() {
            const speed = parseInt(document.getElementById('motor1MaxSpeed').value);
            const distance = parseFloat(document.getElementById('motor1TestDistance').value);
            const stepsPerMM = parseInt(document.getElementById('stepsPerMM').value);
            const steps = -Math.round(distance * stepsPerMM);

            fetch(`/api/motor1/jog?steps=${steps}&speed=${speed}`, { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(`Motor 1 Reverse ${distance}mm (${Math.abs(steps)} steps)`));
        }

        // Update Motor 1 Configuration
        function updateMotor1Config() {
            const settings = {
                motor1MaxSpeed: parseInt(document.getElementById('motor1MaxSpeed').value),
                motor1Acceleration: parseInt(document.getElementById('motor1Acceleration').value),
                stepsPerMM: parseInt(document.getElementById('stepsPerMM').value),
                motor2MaxSpeed: parseInt(document.getElementById('motor2MaxSpeed').value),
                motor2Acceleration: parseInt(document.getElementById('motor2Acceleration').value),
                motor2StepsPerRev: parseInt(document.getElementById('motor2StepsPerRev').value),
                servoCutPosition: parseInt(document.getElementById('servoCutPosition').value),
                servoCrimpPosition: parseInt(document.getElementById('servoCrimpPosition').value)
            };

            fetch('/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(settings)
            })
            .then(response => response.json())
            .then(data => showNotification('Motor 1 Config Updated!'));
        }

        // Motor 2 Testing Functions
        function testMotor2Forward() {
            const speed = parseInt(document.getElementById('motor2MaxSpeed').value);
            const distance = parseFloat(document.getElementById('motor2TestDistance').value);
            const motor2StepsPerRev = parseInt(document.getElementById('motor2StepsPerRev').value);
            const steps = Math.round(distance * motor2StepsPerRev);

            fetch(`/api/motor2/jog?steps=${steps}&speed=${speed}`, { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(`Motor 2 Forward ${distance}mm (${steps} steps)`));
        }

        function testMotor2Reverse() {
            const speed = parseInt(document.getElementById('motor2MaxSpeed').value);
            const distance = parseFloat(document.getElementById('motor2TestDistance').value);
            const motor2StepsPerRev = parseInt(document.getElementById('motor2StepsPerRev').value);
            const steps = -Math.round(distance * motor2StepsPerRev);

            fetch(`/api/motor2/jog?steps=${steps}&speed=${speed}`, { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(`Motor 2 Reverse ${distance}mm (${Math.abs(steps)} steps)`));
        }

        // Update Motor 2 Configuration
        function updateMotor2Config() {
            const settings = {
                motor1MaxSpeed: parseInt(document.getElementById('motor1MaxSpeed').value),
                motor1Acceleration: parseInt(document.getElementById('motor1Acceleration').value),
                stepsPerMM: parseInt(document.getElementById('stepsPerMM').value),
                motor2MaxSpeed: parseInt(document.getElementById('motor2MaxSpeed').value),
                motor2Acceleration: parseInt(document.getElementById('motor2Acceleration').value),
                motor2StepsPerRev: parseInt(document.getElementById('motor2StepsPerRev').value),
                servoCutPosition: parseInt(document.getElementById('servoCutPosition').value),
                servoCrimpPosition: parseInt(document.getElementById('servoCrimpPosition').value)
            };

            fetch('/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(settings)
            })
            .then(response => response.json())
            .then(data => showNotification('Motor 2 Config Updated!'));
        }

        // Servo Testing Functions
        function testServoPosition() {
            const angle = parseInt(document.getElementById('servoTestAngle').value);

            fetch(`/api/servo/move?angle=${angle}`, { method: 'POST' })
                .then(response => response.json())
                .then(data => showNotification(`Testing Servo at ${angle}°`));
        }

        function setCurrentAsCut() {
            const currentAngle = parseInt(document.getElementById('servoTestAngle').value);
            document.getElementById('servoCutPosition').value = currentAngle;
            showNotification(`Cut Position set to ${currentAngle}°`);
        }

        function setCurrentAsDefault() {
            const currentAngle = parseInt(document.getElementById('servoTestAngle').value);
            document.getElementById('servoCrimpPosition').value = currentAngle;
            showNotification(`Default Position set to ${currentAngle}°`);
        }

        // Update Servo Configuration
        function updateServoConfig() {
            const settings = {
                motor1MaxSpeed: parseInt(document.getElementById('motor1MaxSpeed').value),
                motor1Acceleration: parseInt(document.getElementById('motor1Acceleration').value),
                stepsPerMM: parseInt(document.getElementById('stepsPerMM').value),
                motor2MaxSpeed: parseInt(document.getElementById('motor2MaxSpeed').value),
                motor2Acceleration: parseInt(document.getElementById('motor2Acceleration').value),
                motor2StepsPerRev: parseInt(document.getElementById('motor2StepsPerRev').value),
                servoCutPosition: parseInt(document.getElementById('servoCutPosition').value),
                servoCrimpPosition: parseInt(document.getElementById('servoCrimpPosition').value)
            };

            fetch('/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(settings)
            })
            .then(response => response.json())
            .then(data => showNotification('Servo Config Updated!'));
        }

        // Save All Settings
        function saveAllSettings() {
            const settings = {
                motor1MaxSpeed: parseInt(document.getElementById('motor1MaxSpeed').value),
                motor1Acceleration: parseInt(document.getElementById('motor1Acceleration').value),
                stepsPerMM: parseInt(document.getElementById('stepsPerMM').value),
                motor2MaxSpeed: parseInt(document.getElementById('motor2MaxSpeed').value),
                motor2Acceleration: parseInt(document.getElementById('motor2Acceleration').value),
                motor2StepsPerRev: parseInt(document.getElementById('motor2StepsPerRev').value),
                servoCutPosition: parseInt(document.getElementById('servoCutPosition').value),
                servoCrimpPosition: parseInt(document.getElementById('servoCrimpPosition').value)
            };

            fetch('/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(settings)
            })
            .then(response => response.json())
            .then(data => showNotification('✓ All Settings Saved to EEPROM!'));
        }

        // Easter egg: Title hover effect
        (function() {
            const title = document.getElementById('mainTitle');
            const originalText = 'CABLE CUTTER CONTROL';
            const secretText = 'WELCOME TO THE F*****G FUTURE!';
            let hoverTimer = null;

            title.addEventListener('mouseenter', function() {
                hoverTimer = setTimeout(function() {
                    title.textContent = secretText;
                    title.style.color = '#06ffa5';
                    title.style.textShadow = '0 0 30px rgba(6, 255, 165, 0.8)';
                }, 3000); // 3 seconds
            });

            title.addEventListener('mouseleave', function() {
                clearTimeout(hoverTimer);
                title.textContent = originalText;
                title.style.color = '#00d9ff';
                title.style.textShadow = '0 0 20px rgba(0, 217, 255, 0.5)';
            });
        })();

        // Spacebar pause functionality
        let jobPaused = false;
        let pausedJobParams = null;

        document.addEventListener('keydown', function(event) {
            // Check if spacebar was pressed
            if (event.code === 'Space') {
                // Prevent default spacebar behavior (page scroll)
                event.preventDefault();

                if (jobPaused) {
                    // Second spacebar press - resume job
                    resumeJob();
                } else {
                    // First spacebar press - pause job if running
                    fetch('/status')
                        .then(response => response.json())
                        .then(data => {
                            if (data.isRunning) {
                                // Store job parameters for resume
                                pausedJobParams = {
                                    startCrimp: data.startCrimp,
                                    cableInner: data.cableInner,
                                    endCrimp: data.endCrimp,
                                    quantity: data.quantity,
                                    completed: data.completed
                                };

                                // Pause the job (stop it)
                                stopJob();
                                jobPaused = true;

                                // Show pause banner
                                document.getElementById('pauseBanner').classList.add('show');
                            }
                        });
                }
            }
        });

        function resumeJob() {
            if (jobPaused && pausedJobParams) {
                // Hide pause banner
                document.getElementById('pauseBanner').classList.remove('show');
                jobPaused = false;

                // Calculate remaining quantity
                const remainingQty = pausedJobParams.quantity - pausedJobParams.completed;

                if (remainingQty > 0) {
                    // Resume with remaining quantity
                    const data = {
                        startCrimp: pausedJobParams.startCrimp,
                        cableInner: pausedJobParams.cableInner,
                        endCrimp: pausedJobParams.endCrimp,
                        quantity: remainingQty
                    };

                    fetch('/start', {
                        method: 'POST',
                        headers: { 'Content-Type': 'application/json' },
                        body: JSON.stringify(data)
                    })
                    .then(response => response.json())
                    .then(data => showNotification('Job resumed'));
                } else {
                    showNotification('Job already complete');
                }

                pausedJobParams = null;
            }
        }

        function cancelJob() {
            // Hide pause banner
            document.getElementById('pauseBanner').classList.remove('show');
            jobPaused = false;
            pausedJobParams = null;
            showNotification('Job cancelled');
        }

        // Reset banner to idle on user interaction after job completion
        let jobJustCompleted = false;
        let userHasAcknowledgedCompletion = false;
        let lastCompletedCount = 0;

        function resetBannerOnInteraction() {
            if (jobJustCompleted) {
                userHasAcknowledgedCompletion = true;
                jobJustCompleted = false;
            }
        }

        // Add event listeners for user interaction
        document.addEventListener('click', resetBannerOnInteraction);
        document.addEventListener('keydown', resetBannerOnInteraction);

        // Initialize on page load
        calculateTotalLength();
        loadSettings();
        loadPresets();

        // Update status every second
        setInterval(updateStatus, 1000);
        updateStatus();
    </script>
</body>
</html>
)rawliteral";

void handleRoot(AsyncWebServerRequest *request) {
    request->send_P(200, "text/html", index_html);
}

// API endpoint: Get machine status
void handleStatus(AsyncWebServerRequest *request) {
    JsonDocument doc;
    doc["isRunning"] = machineState.isRunning;
    doc["currentOperation"] = machineState.currentOperation;
    doc["completed"] = machineState.completed;
    doc["quantity"] = machineState.quantity;
    doc["startCrimp"] = machineState.startCrimp;
    doc["cableInner"] = machineState.cableInner;
    doc["endCrimp"] = machineState.endCrimp;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

// API endpoint: Start job
void handleStart(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, data);

    // Check for JSON parsing errors
    if (error) {
        Serial.printf("JSON parse error: %s\n", error.c_str());
        request->send(400, "application/json", "{\"error\":\"Invalid JSON format\"}");
        return;
    }

    // Validate required fields exist
    if (doc["startCrimp"].isNull() || doc["cableInner"].isNull() ||
        doc["endCrimp"].isNull() || doc["quantity"].isNull()) {
        request->send(400, "application/json", "{\"error\":\"Missing required fields\"}");
        return;
    }

    // Extract and validate values
    float startCrimp = doc["startCrimp"];
    float cableInner = doc["cableInner"];
    float endCrimp = doc["endCrimp"];
    int quantity = doc["quantity"];

    // Input validation
    if (startCrimp < 0 || startCrimp > 500) {
        request->send(400, "application/json", "{\"error\":\"Start crimp must be between 0-500mm\"}");
        return;
    }
    if (cableInner <= 0 || cableInner > 5000) {
        request->send(400, "application/json", "{\"error\":\"Cable inner must be between 1-5000mm\"}");
        return;
    }
    if (endCrimp < 0 || endCrimp > 500) {
        request->send(400, "application/json", "{\"error\":\"End crimp must be between 0-500mm\"}");
        return;
    }
    if (quantity < 1 || quantity > 1000) {
        request->send(400, "application/json", "{\"error\":\"Quantity must be between 1-1000\"}");
        return;
    }

    // Calculate total length and warn if excessive
    float totalLength = startCrimp + cableInner + endCrimp;
    if (totalLength > 3000) {
        Serial.printf("WARNING: Total cable length %.1fmm is unusually long\n", totalLength);
    }

    // Values are valid - proceed
    machineState.startCrimp = startCrimp;
    machineState.cableInner = cableInner;
    machineState.endCrimp = endCrimp;
    machineState.quantity = quantity;

    // Save job parameters to lastJob for "Repeat Last Job" feature
    lastJob.startCrimp = startCrimp;
    lastJob.cableInner = cableInner;
    lastJob.endCrimp = endCrimp;
    lastJob.quantity = quantity;
    saveLastJob();

    // Start job in separate task on Core 1 (away from WiFi on Core 0)
    xTaskCreatePinnedToCore([](void* param) {
        startJob();
        vTaskDelete(NULL);
    }, "JobTask", 8192, NULL, 2, NULL, 1);  // Core 1, priority 2, stack 8KB

    request->send(200, "application/json", "{\"message\":\"Job started\"}");
}

// API endpoint: Stop job
void handleStop(AsyncWebServerRequest *request) {
    stopJob();
    request->send(200, "application/json", "{\"message\":\"Job stopped\"}");
}

// API endpoint: Test servo
void handleTestServo(AsyncWebServerRequest *request) {
    setServoPosition(advancedSettings.servoCutPosition);
    delay(1000);
    setServoPosition(advancedSettings.servoCrimpPosition);
    delay(1000);
    setServoPosition(advancedSettings.servoCutPosition);
    delay(1000);
    setServoPosition(advancedSettings.servoCrimpPosition);  // Return to default

    request->send(200, "application/json", "{\"message\":\"Servo test complete\"}");
}

// API endpoint: Flash LED
void handleFlashLED(AsyncWebServerRequest *request) {
    // Flash LED 5 times
    for (int i = 0; i < 5; i++) {
        digitalWrite(LED_PIN, LOW);
        delay(100);
        digitalWrite(LED_PIN, HIGH);
        delay(100);
    }
    // Leave LED in solid ON state (connected)
    digitalWrite(LED_PIN, HIGH);

    request->send(200, "application/json", "{\"message\":\"LED flashed 5 times\"}");
}

// API endpoint: Get all presets
void handleGetPresets(AsyncWebServerRequest *request) {
    String response = loadPresetList();
    request->send(200, "application/json", response);
}

// API endpoint: Get specific preset
void handleGetPreset(AsyncWebServerRequest *request) {
    if (!request->hasParam("index")) {
        request->send(400, "application/json", "{\"error\":\"Missing index parameter\"}");
        return;
    }

    int index = request->getParam("index")->value().toInt();
    CablePreset preset = loadPreset(index);

    JsonDocument doc;
    doc["index"] = index;
    doc["partNumber"] = preset.partNumber;
    doc["partName"] = preset.partName;
    doc["startCrimp"] = preset.startCrimp;
    doc["cableInner"] = preset.cableInner;
    doc["endCrimp"] = preset.endCrimp;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

// API endpoint: Save preset
void handleSavePreset(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, data);

    if (error) {
        Serial.printf("JSON parse error in savePreset: %s\n", error.c_str());
        request->send(400, "application/json", "{\"error\":\"Invalid JSON format\"}");
        return;
    }

    // Validate required fields
    if (doc["index"].isNull() || doc["partNumber"].isNull() || doc["partName"].isNull() ||
        doc["startCrimp"].isNull() || doc["cableInner"].isNull() || doc["endCrimp"].isNull()) {
        request->send(400, "application/json", "{\"error\":\"Missing required fields\"}");
        return;
    }

    int presetIndex = doc["index"];
    if (presetIndex < 0 || presetIndex >= 10) {
        request->send(400, "application/json", "{\"error\":\"Invalid preset index (0-9)\"}");
        return;
    }

    CablePreset preset;
    preset.partNumber = doc["partNumber"].as<String>();
    preset.partName = doc["partName"].as<String>();
    preset.startCrimp = doc["startCrimp"];
    preset.cableInner = doc["cableInner"];
    preset.endCrimp = doc["endCrimp"];

    // Validate ranges
    if (preset.startCrimp < 0 || preset.startCrimp > 500 ||
        preset.cableInner <= 0 || preset.cableInner > 5000 ||
        preset.endCrimp < 0 || preset.endCrimp > 500) {
        request->send(400, "application/json", "{\"error\":\"Values out of valid range\"}");
        return;
    }

    savePreset(presetIndex, preset);

    request->send(200, "application/json", "{\"message\":\"Preset saved successfully\"}");
}

// API endpoint: Delete preset
void handleDeletePreset(AsyncWebServerRequest *request) {
    if (!request->hasParam("index")) {
        request->send(400, "application/json", "{\"error\":\"Missing index parameter\"}");
        return;
    }

    int index = request->getParam("index")->value().toInt();
    deletePreset(index);

    request->send(200, "application/json", "{\"message\":\"Preset deleted successfully\"}");
}

// API endpoint: Get advanced settings
void handleGetSettings(AsyncWebServerRequest *request) {
    JsonDocument doc;
    doc["motor1MaxSpeed"] = advancedSettings.motor1MaxSpeed;
    doc["motor1Acceleration"] = advancedSettings.motor1Acceleration;
    doc["stepsPerMM"] = advancedSettings.stepsPerMM;
    doc["motor2MaxSpeed"] = advancedSettings.motor2MaxSpeed;
    doc["motor2Acceleration"] = advancedSettings.motor2Acceleration;
    doc["motor2StepsPerRev"] = advancedSettings.motor2StepsPerRev;
    doc["servoCutPosition"] = advancedSettings.servoCutPosition;
    doc["servoCrimpPosition"] = advancedSettings.servoCrimpPosition;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

// API endpoint: Save advanced settings
void handleSaveSettings(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, data);

    // Check for JSON parsing errors
    if (error) {
        Serial.printf("JSON parse error in saveSettings: %s\n", error.c_str());
        request->send(400, "application/json", "{\"error\":\"Invalid JSON format\"}");
        return;
    }

    // Validate required fields exist
    if (doc["motor1MaxSpeed"].isNull() || doc["motor1Acceleration"].isNull() ||
        doc["stepsPerMM"].isNull() || doc["motor2MaxSpeed"].isNull() ||
        doc["motor2Acceleration"].isNull() || doc["motor2StepsPerRev"].isNull() ||
        doc["servoCutPosition"].isNull() || doc["servoCrimpPosition"].isNull()) {
        request->send(400, "application/json", "{\"error\":\"Missing required fields\"}");
        return;
    }

    advancedSettings.motor1MaxSpeed = doc["motor1MaxSpeed"];
    advancedSettings.motor1Acceleration = doc["motor1Acceleration"];
    advancedSettings.stepsPerMM = doc["stepsPerMM"];
    advancedSettings.motor2MaxSpeed = doc["motor2MaxSpeed"];
    advancedSettings.motor2Acceleration = doc["motor2Acceleration"];
    advancedSettings.motor2StepsPerRev = doc["motor2StepsPerRev"];
    advancedSettings.servoCutPosition = doc["servoCutPosition"];
    advancedSettings.servoCrimpPosition = doc["servoCrimpPosition"];

    saveAdvancedSettings();

    // Apply new settings to motors immediately
    motor1.setMaxSpeed(advancedSettings.motor1MaxSpeed);
    motor1.setAcceleration(advancedSettings.motor1Acceleration);
    motor2.setMaxSpeed(advancedSettings.motor2MaxSpeed);
    motor2.setAcceleration(advancedSettings.motor2Acceleration);

    request->send(200, "application/json", "{\"message\":\"Settings saved and applied\"}");
}

// API endpoint: Get last job
void handleGetLastJob(AsyncWebServerRequest *request) {
    JsonDocument doc;
    doc["startCrimp"] = lastJob.startCrimp;
    doc["cableInner"] = lastJob.cableInner;
    doc["endCrimp"] = lastJob.endCrimp;
    doc["quantity"] = lastJob.quantity;

    float totalLength = lastJob.startCrimp + lastJob.cableInner + lastJob.endCrimp;
    doc["totalLength"] = totalLength;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
}

// API endpoint: Repeat last job
void handleRepeatJob(AsyncWebServerRequest *request) {
    machineState.startCrimp = lastJob.startCrimp;
    machineState.cableInner = lastJob.cableInner;
    machineState.endCrimp = lastJob.endCrimp;
    machineState.quantity = lastJob.quantity;

    // Start job in separate task on Core 1 (away from WiFi on Core 0)
    xTaskCreatePinnedToCore([](void* param) {
        startJob();
        vTaskDelete(NULL);
    }, "RepeatJobTask", 8192, NULL, 2, NULL, 1);  // Core 1, priority 2, stack 8KB

    request->send(200, "application/json", "{\"message\":\"Repeating last job\"}");
}

// API endpoint: Manual Motor 1 jog
void handleJogMotor1(AsyncWebServerRequest *request) {
    if (!request->hasParam("steps") || !request->hasParam("speed")) {
        request->send(400, "application/json", "{\"error\":\"Missing parameters\"}");
        return;
    }

    int steps = request->getParam("steps")->value().toInt();
    int speed = request->getParam("speed")->value().toInt();

    xTaskCreatePinnedToCore([](void* params) {
        int* values = (int*)params;
        jogMotor1(values[0], values[1]);
        delete[] values;
        vTaskDelete(NULL);
    }, "JogMotor1Task", 8192, new int[2]{steps, speed}, 2, NULL, 1);  // Core 1, priority 2, stack 8KB

    request->send(200, "application/json", "{\"message\":\"Motor 1 jogging\"}");
}

// API endpoint: Manual Motor 2 jog
void handleJogMotor2(AsyncWebServerRequest *request) {
    if (!request->hasParam("steps") || !request->hasParam("speed")) {
        request->send(400, "application/json", "{\"error\":\"Missing parameters\"}");
        return;
    }

    int steps = request->getParam("steps")->value().toInt();
    int speed = request->getParam("speed")->value().toInt();

    xTaskCreatePinnedToCore([](void* params) {
        int* values = (int*)params;
        jogMotor2(values[0], values[1]);
        delete[] values;
        vTaskDelete(NULL);
    }, "JogMotor2Task", 8192, new int[2]{steps, speed}, 2, NULL, 1);  // Core 1, priority 2, stack 8KB

    request->send(200, "application/json", "{\"message\":\"Motor 2 jogging\"}");
}

// API endpoint: Move servo to angle
void handleMoveServo(AsyncWebServerRequest *request) {
    if (!request->hasParam("angle")) {
        request->send(400, "application/json", "{\"error\":\"Missing angle parameter\"}");
        return;
    }

    int angle = request->getParam("angle")->value().toInt();
    moveServoTo(angle);

    request->send(200, "application/json", "{\"message\":\"Servo moved\"}");
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    Serial.begin(115200);
    Serial.println("\n\n=================================");
    Serial.println("Cable Cutter ESP32 Starting...");
    Serial.println("=================================\n");

    // Configure LED pin
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);  // Start with LED off

    // Load saved settings and last job from EEPROM
    loadAdvancedSettings();
    loadLastJob();

    // Configure motor enable pins - AccelStepper will manage them automatically
    pinMode(MOTOR1_ENABLE_PIN, OUTPUT);
    pinMode(MOTOR2_ENABLE_PIN, OUTPUT);

    // Set enable pins with active-low logic (TB6600 requires LOW to enable)
    motor1.setEnablePin(MOTOR1_ENABLE_PIN);
    motor1.setPinsInverted(false, false, true);  // invert enable pin (LOW = enabled)
    motor2.setEnablePin(MOTOR2_ENABLE_PIN);
    motor2.setPinsInverted(false, false, true);  // invert enable pin (LOW = enabled)

    disableMotors();

    // Configure stepper motors using advanced settings
    motor1.setMaxSpeed(advancedSettings.motor1MaxSpeed);
    motor1.setAcceleration(advancedSettings.motor1Acceleration);
    motor1.setMinPulseWidth(50);  // TB6600 requires minimum 2.5us, using 50us for ESP32 compatibility

    motor2.setMaxSpeed(advancedSettings.motor2MaxSpeed);
    motor2.setAcceleration(advancedSettings.motor2Acceleration);
    motor2.setMinPulseWidth(50);  // TB6600 requires minimum 2.5us, using 50us for ESP32 compatibility

    // Increase GPIO drive strength for cleaner step pulses (reduces noise/jitter)
    gpio_set_drive_capability((gpio_num_t)MOTOR1_STEP_PIN, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability((gpio_num_t)MOTOR1_DIR_PIN, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability((gpio_num_t)MOTOR2_STEP_PIN, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability((gpio_num_t)MOTOR2_DIR_PIN, GPIO_DRIVE_CAP_3);

    // Configure servo using advanced settings - start at crimp/default position
    exitServo.attach(SERVO_PIN);
    setServoPosition(advancedSettings.servoCrimpPosition);

    // Disable WiFi power saving to prevent timing jitter during motor operations
    WiFi.setSleep(false);

    // Setup WiFi
    if (USE_AP_MODE) {
        Serial.println("Starting Access Point mode...");

        // Blink LED while setting up AP
        for (int i = 0; i < 3; i++) {
            digitalWrite(LED_PIN, HIGH);
            delay(100);
            digitalWrite(LED_PIN, LOW);
            delay(100);
        }

        WiFi.softAP(AP_SSID, AP_PASSWORD);
        IPAddress IP = WiFi.softAPIP();
        Serial.printf("AP SSID: %s\n", AP_SSID);
        Serial.printf("AP IP address: %s\n", IP.toString().c_str());
        Serial.println("\nConnect to WiFi and navigate to: http://" + IP.toString());

        // Turn LED solid ON when AP is ready
        digitalWrite(LED_PIN, HIGH);
    } else {
        Serial.printf("Connecting to WiFi: %s\n", WIFI_SSID);

        // Configure static IP before connecting
        if (!WiFi.config(local_IP, gateway, subnet, primaryDNS, secondaryDNS)) {
            Serial.println("STA Failed to configure static IP");
        }

        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

        int attempts = 0;
        bool ledState = false;
        while (WiFi.status() != WL_CONNECTED && attempts < 20) {
            // Blink LED while connecting
            ledState = !ledState;
            digitalWrite(LED_PIN, ledState ? HIGH : LOW);

            delay(500);
            Serial.print(".");
            attempts++;
        }

        if (WiFi.status() == WL_CONNECTED) {
            Serial.println("\nWiFi connected!");
            Serial.printf("IP address: %s\n", WiFi.localIP().toString().c_str());
            Serial.printf("Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
            Serial.printf("Subnet: %s\n", WiFi.subnetMask().toString().c_str());
            Serial.println("\n===========================================");
            Serial.println("Access web interface at: http://" + WiFi.localIP().toString());
            Serial.println("===========================================");

            // Turn LED solid ON when connected
            digitalWrite(LED_PIN, HIGH);
        } else {
            Serial.println("\nWiFi connection failed! Check credentials.");

            // Rapid blink to indicate error
            for (int i = 0; i < 10; i++) {
                digitalWrite(LED_PIN, HIGH);
                delay(100);
                digitalWrite(LED_PIN, LOW);
                delay(100);
            }
        }
    }

    // Setup OTA (Over-The-Air) Updates
    ArduinoOTA.setHostname("CableCutter");
    ArduinoOTA.setPassword(AP_PASSWORD);  // Same as AP password for consistency

    ArduinoOTA.onStart([]() {
        String type;
        if (ArduinoOTA.getCommand() == U_FLASH) {
            type = "sketch";
        } else {  // U_SPIFFS
            type = "filesystem";
        }
        Serial.println("Start updating " + type);
        // Disable motors during OTA update
        disableMotors();
    });

    ArduinoOTA.onEnd([]() {
        Serial.println("\nOTA Update Complete!");
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        Serial.printf("OTA Progress: %u%%\r", (progress / (total / 100)));
    });

    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("OTA Error[%u]: ", error);
        if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
        else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
        else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
        else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
        else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

    ArduinoOTA.begin();
    Serial.println("OTA Update enabled");
    Serial.printf("Hostname: CableCutter.local\n");
    Serial.printf("Firmware Version: %s\n", FIRMWARE_VERSION);

    // Setup Watchdog Timer (30 second timeout)
    esp_task_wdt_init(30, true);  // 30 second timeout, panic on timeout
    esp_task_wdt_add(NULL);       // Add current task to WDT watch
    Serial.println("Watchdog timer enabled (30s timeout)");

    // Setup web server routes
    server.on("/", HTTP_GET, handleRoot);
    server.on("/status", HTTP_GET, handleStatus);
    server.on("/stop", HTTP_POST, handleStop);
    server.on("/test-servo", HTTP_POST, handleTestServo);
    server.on("/flash-led", HTTP_POST, handleFlashLED);

    server.on("/start", HTTP_POST, [](AsyncWebServerRequest *request) {}, NULL, handleStart);

    // New API endpoints for presets, settings, and last job
    server.on("/api/presets", HTTP_GET, handleGetPresets);
    server.on("/api/preset", HTTP_GET, handleGetPreset);
    server.on("/api/preset", HTTP_DELETE, handleDeletePreset);
    server.on("/api/settings", HTTP_GET, handleGetSettings);
    server.on("/api/lastjob", HTTP_GET, handleGetLastJob);
    server.on("/api/repeatjob", HTTP_POST, handleRepeatJob);

    server.on("/api/preset", HTTP_POST, [](AsyncWebServerRequest *request) {}, NULL, handleSavePreset);
    server.on("/api/settings", HTTP_POST, [](AsyncWebServerRequest *request) {}, NULL, handleSaveSettings);

    // Manual control endpoints
    server.on("/api/motor1/jog", HTTP_POST, handleJogMotor1);
    server.on("/api/motor2/jog", HTTP_POST, handleJogMotor2);
    server.on("/api/servo/move", HTTP_POST, handleMoveServo);

    // Start web server
    server.begin();
    Serial.println("\nWeb server started!");
    Serial.println("=================================\n");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    // Reset watchdog timer
    esp_task_wdt_reset();

    // Handle OTA updates
    ArduinoOTA.handle();

    // Check for idle timeout to auto-disable motors
    checkIdleTimeout();

    // WiFi reconnection logic (Station mode only)
    if (!USE_AP_MODE) {
        static unsigned long lastWiFiCheck = 0;
        if (millis() - lastWiFiCheck > 10000) {  // Check every 10 seconds
            lastWiFiCheck = millis();

            if (WiFi.status() != WL_CONNECTED) {
                Serial.println("WiFi disconnected! Attempting to reconnect...");
                digitalWrite(LED_PIN, LOW);  // Turn off LED to indicate disconnection

                WiFi.disconnect();
                delay(100);
                WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

                int attempts = 0;
                while (WiFi.status() != WL_CONNECTED && attempts < 20) {
                    delay(500);
                    Serial.print(".");
                    attempts++;
                }

                if (WiFi.status() == WL_CONNECTED) {
                    Serial.println("\nWiFi reconnected!");
                    digitalWrite(LED_PIN, HIGH);  // Turn LED back on
                } else {
                    Serial.println("\nWiFi reconnection failed!");
                }
            }
        }
    }

    // Motor updates are handled in job task
    // Web server runs asynchronously
    delay(10);
}
