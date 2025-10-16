# Cable Cutter ESP32 Control System

Web-based control system for automated cable cutting machine using ESP32-WROOM-32D.

## Features

### Core Functionality
- **WiFi Control**: Access via web browser (AP mode or connect to existing WiFi with static IP)
- **3-Segment Cable Configuration**: Start crimp, cable inner length, end crimp
- **Dual Stepper Control**: Independent Motor 1 (Feed) and Motor 2 (Cutter) with separate tuning
- **Servo Position Control**: Automated switching between cut and crimp positions
- **Job Queue**: Process multiple cables in a single job with quantity control
- **Real-time Status**: Live updates of machine state and progress with progress bar

### Advanced Features
- **Cable Presets**: Store up to 10 cable configurations (Part Number, Part Name, 3 lengths)
- **Repeat Last Job**: Quick button to repeat previous job
- **Total Length Calculator**: Real-time calculation of cable length
- **Independent Motor Tuning**: Separate speed/acceleration for each motor
- **Servo Position Tuning**: Test and save cut/crimp positions via web interface
- **EEPROM Storage**: All settings and presets persist across reboots
- **Idle Timeout**: Motors auto-disable after 1 minute of inactivity
- **LED Status Indicator**: Built-in LED shows WiFi connection status

### Modern Web Interface
- Dark theme with cyan/blue color scheme
- Responsive 2-column layout
- Toast notifications for all actions
- Collapsible Advanced Settings & Tuning card
- Connection status indicator

## Hardware Requirements

- ESP32-WROOM-32D development board
- 2x Nema 17 Stepper Motors
- 2x TB6600 Stepper Motor Drivers (4A 9-42V)
- 1x Servo Motor (5V)
- Power supply (9-42V for TB6600 drivers, 5V for servo)

## Wiring Diagram

### ESP32 Breakout Board Connections

**SIDE 2 (Right Side) - All Motor Drivers:**
```
Pin   → Connection
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
D21   → Motor 2 ENA+ (Driver 2 Enable)
D19   → Motor 2 DIR+ (Driver 2 Direction)
D18   → Motor 2 PUL+ (Driver 2 Pulse/Step)
D5    → Motor 1 ENA+ (Driver 1 Enable)
TX2   → Motor 1 DIR+ (Driver 1 Direction)
RX2   → Motor 1 PUL+ (Driver 1 Pulse/Step)
D2    → Built-in LED (no wiring needed)
GND   → ALL drivers' ground (DIR-, PUL-, ENA- from both drivers)
```

**SIDE 1 (Left Side) - Servo:**
```
Pin   → Connection
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
D13   → Servo Signal (Orange/Yellow wire)
GND   → Servo GND (Brown/Black wire)
VIN   → Servo VCC (Red wire) - or external 5V supply
```

### TB6600 Driver Settings

**Driver 1 (Motor 1 - Feed Motor):**
- Microstepping: 1/8 (1600 steps/revolution)
- Current: 2.5A peak
- Decay mode: Half decay
- DIP switches: 1=ON, 2=OFF, 3=OFF, 4=ON, 5=ON, 6=OFF

**Driver 2 (Motor 2 - Cutter Motor):**
- Microstepping: 1/16 (3200 steps/revolution)
- Current: 2.0A peak
- Decay mode: Full decay
- DIP switches: 1=OFF, 2=OFF, 3=ON, 4=OFF, 5=ON, 6=ON

**Ground Connection:**
- Jumper DIR-, PUL-, and ENA- of both drivers together
- Connect jumpered ground to ESP32 GND pin

## Software Setup

### 1. Install PlatformIO
If you haven't already, install PlatformIO:
- **VS Code**: Install "PlatformIO IDE" extension
- **CLI**: `pip install platformio`

### 2. Configure WiFi

**IMPORTANT SECURITY NOTE**: WiFi credentials are stored directly in `src/main.cpp`. Before committing to a public repository, either:
- Keep the repository private
- Use environment variables or a separate credentials file (not yet implemented)
- Reset credentials to placeholder values before committing

Edit `src/main.cpp` (lines 19-35) and set your WiFi preferences:

**Option A: Access Point Mode**
```cpp
#define USE_AP_MODE true
const char* AP_SSID = "CableCutter";
const char* AP_PASSWORD = "your_password_here";  // Min 8 characters
```

**Option B: Connect to Existing WiFi with Static IP (Recommended)**
```cpp
#define USE_AP_MODE false
const char* WIFI_SSID = "YourWiFiName";
const char* WIFI_PASSWORD = "your_wifi_password";

// Static IP Configuration - adjust to match your network
IPAddress local_IP(192, 168, 1, 100);      // ESP32 IP
IPAddress gateway(192, 168, 1, 254);        // Your router's IP
IPAddress subnet(255, 255, 255, 0);         // Subnet mask
IPAddress primaryDNS(192, 168, 1, 254);     // Primary DNS
IPAddress secondaryDNS(8, 8, 8, 8);         // Secondary DNS (Google)
```

**Note**: Static IP ensures the ESP32 always has the same IP address for easy bookmarking.

### 3. Upload to ESP32

```bash
cd cable_cutter_esp32
pio run --target upload
```

Or in VS Code: Click "Upload" button in PlatformIO toolbar

### 4. Monitor Serial Output (Optional)

```bash
pio device monitor
```

This shows WiFi connection status, IP address, and job progress.

### 5. OTA (Over-The-Air) Updates

Once the firmware is uploaded initially, you can update it wirelessly:

```bash
pio run --target upload --upload-port 192.168.1.100
```

**OTA Configuration:**
- Hostname: `CableCutter`
- Password: Same as AP_PASSWORD variable (set in main.cpp)
- Port: 3232 (default)

**Note**: OTA is available in both AP mode and Station mode. Use the ESP32's IP address as the upload port.

## Cable Cutting Process Sequence

The machine follows this sequence for each cable:

```
1. Servo at DEFAULT/CRIMP POSITION
   ↓
2. Feed Motor → Push FIRST CRIMP LENGTH
   ↓
3. Cutter Motor → Full Rotation (CRIMP first end)
   ↓
4. Feed Motor → Push CABLE INNER LENGTH
   ↓
5. Cutter Motor → Full Rotation (CRIMP second end)
   ↓
6. Servo → Move to CUT POSITION
   ↓
7. Cutter Motor → Full Rotation (CUT the cable)
   ↓
8. Servo → Return to DEFAULT POSITION
   ↓
9. REPEAT for next cable in quantity
```

**Key Point**: The servo position determines whether the cutter motor crimps or cuts:
- **Default Position (Crimp)**: Cutter motor crimps the cable
- **Cut Position**: Cutter motor cuts the cable

## Usage

### LED Status Indicators

**AP Mode (when USE_AP_MODE = true):**
- 3 quick blinks → Setting up Access Point
- Solid ON → AP ready, waiting for connections

**Station Mode (when USE_AP_MODE = false):**
- Slow blinking (500ms) → Attempting to connect to WiFi
- Solid ON → Successfully connected
- 10 rapid blinks → Connection failed

### Connecting to the Web Interface

**AP Mode:**
1. Watch for 3 quick LED blinks followed by solid ON
2. Connect to WiFi network "CableCutter" (password: 12345678)
3. Open browser → `http://192.168.4.1`

**Station Mode (with Static IP):**
1. Watch LED blink while connecting, then turn solid when connected
2. Open browser → `http://192.168.1.100` (or your configured IP)
3. Bookmark this URL - the IP never changes!

### Operating the Machine

#### Basic Job Workflow:
1. **Set Cable Configuration**:
   - Start Crimp (mm): First crimp length
   - Cable Inner (mm): Middle section length
   - End Crimp (mm): Second crimp length
   - Quantity: Number of cables to process
   - Total Length updates automatically

2. **Start Job**: Click "Start Job" button

3. **Monitor Progress**:
   - Status card shows current operation
   - Progress bar shows completion
   - Real-time cable count (e.g., "3/10")

4. **Emergency Stop**: Click "Stop" button to halt operation

#### Advanced Features:

**Cable Presets:**
1. Click "Create New Preset" in Cable Presets card
2. Enter Part Number and Part Name
3. Set the 3 cable lengths
4. Click "Save Preset"
5. Click preset to load into Cable Configuration

**Repeat Last Job:**
- Click "Repeat Last" button to run the same job again
- Last job parameters are saved automatically

### Advanced Settings & Tuning

Click "Advanced Settings & Tuning" card to expand calibration options.

#### System Tools
- **Test Servo**: Cycles servo between cut and crimp positions
- **Flash LED**: Tests LED responsiveness

#### Motor 1 Tuning (Feed Motor)
1. Set **Max Speed** (steps/s): 100-5000
   - Default: 1000
   - Higher = faster cable feeding
2. Set **Acceleration** (steps/s²): 100-2000
   - Default: 500
   - Higher = faster acceleration
3. Set **Steps Per MM**: 1-500
   - Default: 80
   - Calibrate by measuring actual feed distance
4. Click **▶ Fwd** or **◀ Rev** to test (1000 steps)
5. Click **"Update Motor 1 Config"** to save

**Calibration Example:**
```
1. Set Steps Per MM to 80
2. Click ▶ Fwd
3. Measure actual distance moved
4. If it moved 10mm instead of 12.5mm:
   New Steps/MM = (80 × 12.5) / 10 = 100
5. Update Steps Per MM to 100
6. Test again until accurate
```

#### Motor 2 Tuning (Cutter Motor)
1. Set **Max Speed** (steps/s): 100-5000
   - Default: 1000
   - Lower = smoother crimping/cutting
2. Set **Acceleration** (steps/s²): 100-2000
   - Default: 500
3. Click **▶ Fwd** or **◀ Rev** to test (200 steps)
4. Click **"Update Motor 2 Config"** to save

**Note**: Motor 2 has finer resolution (1/16 microstepping) for precision.

#### Servo Position Tuning
1. **Find Cut Position:**
   - Move slider to different angles (0-180°)
   - Click "Test Position" to move servo
   - Find angle where blade is in cutting position
   - Click "Set Current as Cut"

2. **Find Default/Crimp Position:**
   - Move slider to find rest/crimp position
   - Click "Test Position" to verify
   - Click "Set Current as Default"

3. Click **"Update Servo Config"** to apply

4. **Save All Settings to EEPROM** for permanent storage

## Code Architecture

### Repository Structure
```
cable_cutter_esp32/
├── src/
│   └── main.cpp           # Main firmware (2700+ lines)
├── include/               # Header files (empty - all in main.cpp)
├── data/                  # File system data (empty - HTML served from PROGMEM)
├── platformio.ini         # PlatformIO configuration
├── .gitignore            # Git ignore rules
└── README.md             # This file
```

### Main Components (main.cpp)

**1. Configuration Section (Lines 1-64)**
- WiFi settings (AP/Station mode)
- Pin definitions for motors, servo, LED
- Default motor and servo parameters
- Hardware constants

**2. Hardware Objects (Lines 66-82)**
- AccelStepper instances for Motor 1 & 2
- Servo instance for position control
- AsyncWebServer instance (port 80)
- Preferences instance for EEPROM storage

**3. State Management (Lines 84-115)**
- `MachineState`: Tracks job status, lengths, quantities
- `CablePreset`: Structure for stored configurations
- Global arrays for presets and settings

**4. Core Functions**
- `initializePins()`: Configures GPIO pins with drive strength
- `initializeMotors()`: Sets up stepper parameters from EEPROM
- `initializeServo()`: Configures servo with stored positions
- `loadSettings()`: Reads configuration from EEPROM
- `saveSettings()`: Writes configuration to EEPROM
- `loadPresets()`: Reads all 10 cable presets
- `savePreset()`: Stores a single preset
- `deletePreset()`: Removes a preset from EEPROM

**5. Job Control Functions**
- `startJob()`: Initiates cable cutting sequence
- `stopJob()`: Emergency stop handler
- `processCable()`: Main state machine for cutting one cable
- `repeatLastJob()`: Reloads and starts previous job

**6. Motor Control Functions**
- `feedMotor1()`: Moves feed motor by distance in mm
- `rotateMotor2()`: Full rotation for crimp/cut
- `jogMotor1()`: Manual control for testing
- `jogMotor2()`: Manual control for testing
- `disableMotorsAfterTimeout()`: Auto-disable on idle

**7. Servo Functions**
- `moveServoToPosition()`: Smooth servo movement
- `testServo()`: Cycle between cut and crimp positions

**8. Web Server Setup (Lines 2100-2600)**
- HTML page generation (embedded in PROGMEM)
- REST API endpoint handlers:
  - `/` - Serves main page
  - `/start` - Start job endpoint
  - `/stop` - Stop job endpoint
  - `/status` - JSON status updates
  - `/api/settings` - Get/set all settings
  - `/api/presets` - Preset management
  - `/api/motor1/jog` - Manual motor control
  - `/api/motor2/jog` - Manual motor control
  - `/api/servo/move` - Servo positioning
  - `/test-servo` - Servo test
  - `/flash-led` - LED test

**9. WiFi Setup Functions**
- `setupWiFiAP()`: Creates access point
- `setupWiFiStation()`: Connects to existing network with static IP
- `indicateWiFiStatus()`: LED feedback patterns

**10. OTA Update Handler (Lines 2651-2683)**
- Configures ArduinoOTA with hostname and password
- Handles update lifecycle (start, progress, end, error)
- Stops motors during updates for safety

**11. Main Loop Functions**
- `setup()`: Initializes all systems, WiFi, web server, OTA
- `loop()`: Handles motor stepping, idle timeout, OTA updates

### Web Interface Design

The HTML/CSS/JavaScript is embedded directly in `main.cpp` as a string constant. Key features:
- **Single Page Application**: No file system needed
- **AJAX Communication**: Fetch API for all server requests
- **Real-time Updates**: Status polling every 500ms during jobs
- **Toast Notifications**: User feedback for all actions
- **Responsive Layout**: 2-column grid for desktop, stacks on mobile
- **Dark Theme**: Modern cyan/blue color scheme
- **Collapsible Sections**: Advanced settings hidden by default

### Persistent Storage (EEPROM via Preferences)

Three separate namespaces:
1. **"settings"**: Motor speeds, acceleration, servo positions, steps/mm
2. **"lastJob"**: Automatically saves each job for repeat function
3. **"preset0" - "preset9"**: Up to 10 cable configurations

Storage is non-volatile and survives power cycles.

### State Machine Flow

```
IDLE → START JOB → FEED CRIMP 1 → ROTATE (CRIMP) →
FEED INNER → ROTATE (CRIMP) → MOVE SERVO → ROTATE (CUT) →
RETURN SERVO → INCREMENT → REPEAT or COMPLETE → IDLE
```

Each state updates `machineState.currentOperation` for real-time display.

### Safety Features

- **Watchdog Timer**: Prevents system lockups (configurable)
- **Idle Timeout**: Auto-disables motors after 60 seconds
- **Emergency Stop**: Immediate halt via web interface
- **Motor Enable Control**: TB6600 drivers can cut power instantly
- **OTA Safety**: Motors disabled during firmware updates

## Configuration Reference

### Default Settings
```cpp
// Motor Settings (can be tuned via web interface)
#define MOTOR_MAX_SPEED 1000      // Steps/second
#define MOTOR_ACCELERATION 500    // Steps/second²
#define STEPS_PER_MM 80           // Feed motor calibration

// Servo Positions (can be tuned via web interface)
#define SERVO_CUT_POSITION 90     // Cutting position angle
#define SERVO_CRIMP_POSITION 45   // Default/crimp position angle

// Idle Timeout
const unsigned long IDLE_TIMEOUT = 60000; // 1 minute in ms
```

### Network Settings
- **AP Mode**: Creates network "CableCutter" at `192.168.4.1`
- **Station Mode**: Connects with static IP `192.168.1.100` (configurable)
- **Web Server**: Port 80 (standard HTTP)
- **Connection Status**: Live indicator in header

### EEPROM Storage Structure
```
Namespace: "settings"
━━━━━━━━━━━━━━━━━━━━━━
m1Speed       → Motor 1 Max Speed
m1Accel       → Motor 1 Acceleration
stepsPerMM    → Steps Per MM
m2Speed       → Motor 2 Max Speed
m2Accel       → Motor 2 Acceleration
servoCut      → Cut Position Angle
servoCrimp    → Default/Crimp Position Angle

Namespace: "lastJob"
━━━━━━━━━━━━━━━━━━━━━━
startCrimp    → Last job start crimp
cableInner    → Last job cable inner
endCrimp      → Last job end crimp
quantity      → Last job quantity

Namespace: "preset0" through "preset9"
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
partNum       → Part number
partName      → Part name
startCrimp    → Start crimp length
cableInner    → Cable inner length
endCrimp      → End crimp length
```

## Troubleshooting

### Motors Not Moving
- **Check Enable Pins**: LOW = enabled for TB6600
- **Verify Power Supply**: 9-42V to drivers, adequate current
- **Check Motor Wiring**: A+, A-, B+, B- correctly connected
- **Microstepping Switches**: Verify DIP switch settings match documentation
- **Test via Web Interface**: Use Motor 1/2 test buttons in Advanced Settings
- **Check Idle Timeout**: Motors disable after 1 minute - start new job to re-enable

### WiFi Connection Fails (Station Mode)
- **Verify Credentials**: Check SSID and password in code
- **Signal Strength**: ESP32 must be within WiFi range
- **Static IP Conflict**: Ensure 192.168.1.100 isn't used by another device
- **Try AP Mode**: Switch to AP mode for isolated testing
- **Serial Monitor**: Check for detailed error messages via `pio device monitor`

### Servo Not Responding
- **Power Connection**: Verify 5V VCC and GND connections
- **Signal Wire**: Check D13 (GPIO 13) connection
- **Test Servo**: Use "Test Servo" button in Advanced Settings
- **Tune Positions**: Adjust cut and crimp angles via servo tuning
- **Check Movement**: Use servo slider to test 0-180° range

### Motors Skipping Steps
- **Reduce Speed**: Lower Motor Max Speed in Advanced Settings
- **Increase Acceleration Time**: Lower acceleration value
- **Driver Current**: Check TB6600 current setting matches motor specs
- **Power Supply**: Verify adequate voltage and current capacity
- **Mechanical Binding**: Check for physical obstructions

### Incorrect Feed Distance
- **Calibrate Steps Per MM**: Use Motor 1 tuning to adjust
- **Microstepping**: Verify Driver 1 is set to 1/8 microstepping
- **Test Movement**: Use ▶ Fwd button to measure actual vs expected distance
- **Pulley/Belt**: Check for slippage or wear

### Web Page Not Loading
- **WiFi Connection**: Verify ESP32 LED is solid ON
- **Ping Test**: Ping 192.168.1.100 from computer
- **Browser Cache**: Clear cache or try different browser
- **Firewall**: Check if firewall is blocking port 80
- **Serial Monitor**: Verify web server started successfully

### Settings Not Saving
- **Click Update Button**: Each section has its own update button
- **Save All to EEPROM**: Click big blue button to save permanently
- **Check Serial Output**: Verify "Settings saved to EEPROM" message
- **EEPROM Corruption**: Clear EEPROM via serial commands if needed

## API Reference

### Endpoints

**Job Control:**
- `POST /start` - Start cable cutting job
- `POST /stop` - Stop current job
- `POST /api/repeatjob` - Repeat last job

**Status:**
- `GET /status` - Get machine state (JSON)

**Settings:**
- `GET /api/settings` - Get all settings
- `POST /api/settings` - Save settings

**Presets:**
- `GET /api/presets` - List all presets
- `GET /api/preset?index=X` - Get specific preset
- `POST /api/preset` - Save preset
- `DELETE /api/preset?index=X` - Delete preset

**Manual Control:**
- `POST /api/motor1/jog?steps=X&speed=Y` - Jog Motor 1
- `POST /api/motor2/jog?steps=X&speed=Y` - Jog Motor 2
- `POST /api/servo/move?angle=X` - Move servo

**Testing:**
- `POST /test-servo` - Test servo cycling
- `POST /flash-led` - Flash LED

## Safety Notes

⚠️ **Important Safety Information**

- **Emergency Stop**: Always know where the Stop button is
- **Keep Clear**: Keep fingers and objects away from cutting mechanism
- **Test First**: Run single cable tests before batch jobs
- **Verify Positions**: Test servo positions at low speed before full operation
- **Power Safety**: Ensure all power connections are secure
- **Supervision**: Never leave machine unattended during operation
- **Blade Caution**: Replace dull blades to prevent cable damage and motor strain

## Future Enhancements

- [x] EEPROM settings storage
- [x] Cable preset configurations
- [x] Independent motor tuning
- [x] Idle timeout auto-disable
- [x] OTA (Over-The-Air) firmware updates
- [ ] Add limit switches for proper homing
- [ ] Add cutting force adjustment
- [ ] WebSocket for real-time updates
- [ ] Machine statistics and logging
- [ ] Mobile app version

## Contributing

This is a personal project. If you have suggestions or improvements:
1. Open an issue on GitHub
2. Submit a pull request with detailed description
3. Follow existing code style and conventions

## License

This project is provided as-is for personal and educational use.

## Credits

- ESP32 Framework: Arduino/ESP-IDF
- Web Server: ESPAsyncWebServer
- Motor Control: AccelStepper library
- Servo Control: ESP32Servo library
- JSON Processing: ArduinoJson

---

**Firmware Version**: 1.0.0
**Documentation Version**: 2.1
**Last Updated**: 2025-10-16
**Hardware**: ESP32-WROOM-32D
**Platform**: PlatformIO
**Author**: Freddy
