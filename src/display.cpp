#include "display.h"
#include "config.h"
#include "xbee.h"
#include "motor_control.h"
#include <ACAN2517FD.h>
#include <Moteus.h>

// Forward declare motor objects from main.cpp
extern Moteus* motors[14];
extern bool bus1_ok;
extern bool bus2_ok;
extern ACAN2517FD can_bus1;
extern ACAN2517FD can_bus2;
extern Moteus::PositionMode::Format position_fmt;

// XBee control state from xbee.cpp
extern bool xbeeControlActive;

// Cached motor values for display (owned by display.cpp)
float cachedM1Abs = 0.0;
float cachedM1Current = 0.0;
float cachedM1Temp = 0.0;

float cachedM6Abs = 0.0;
float cachedM6Current = 0.0;
float cachedM6Temp = 0.0;

// M4, M5 Differential Joint values
extern float cachedM4M5_Axis1;
extern float cachedM4M5_Axis2;
extern float cachedM4M5_Axis1_Target;
extern float cachedM4M5_Axis2_Target;

// M2, M3 Differential Joint values (Left Shoulder)
extern float cachedM2M3_AxisX;
extern float cachedM2M3_AxisY;
extern float cachedM2M3_AxisX_Target;
extern float cachedM2M3_AxisY_Target;

// XBee raw data values (0~255) for display
extern uint8_t xbeeRawM1;     // data[0] - M1 position
extern uint8_t xbeeRawM4Axis1; // data[5] - M4/M5 Axis1
extern uint8_t xbeeRawM4Axis2; // data[6] - M4/M5 Axis2
extern uint8_t xbeeRawM6;     // data[8] - M6 position
extern uint8_t xbeeRawM7;     // data[10] - M7 position
extern uint8_t xbeeRawM12;    // data[18] - M12 position
extern uint8_t xbeeRawNeckX;  // data[20] - Neck X
extern uint8_t xbeeRawNeckY;  // data[21] - Neck Y

// Create display object using Wire1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, OLED_RESET);

// Debug message buffer (stores last 6 messages)
#define MAX_DEBUG_MESSAGES 6
String debugMessages[MAX_DEBUG_MESSAGES];
int debugMessageIndex = 0;
unsigned long lastDebugTime = 0;
bool showDebugScreen = false;

void initDisplay() {
  // Initialize Wire1 for I2C communication
  Wire1.begin();
  Wire1.setClock(400000); // Set I2C frequency to 400kHz
  
  delay(100); // Give display time to power up
  
  // Initialize display with I2C address
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    Serial.println(F("Check I2C connections on Wire1"));
    Serial.println(F("Expected address: 0x3C"));
    // Don't halt - allow motor control to work even without display
    return;
  }
  
  // Clear the buffer
  display.clearDisplay();
  
  // Display startup message
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("Moteus Control"));
  display.println(F("Initializing..."));
  display.display();
  
  Serial.println(F("OLED display initialized successfully"));
}

// Draw one OLED row: label, left-arm angle, right-arm angle.
// A trailing '!' marks a moteus fault on that motor.
static void drawAngleRow(int y, const char* label, float left_rev, int left_idx,
                         float right_rev, int right_idx) {
  display.setCursor(0, y);
  display.print(label);
  const float revs[2] = {left_rev, right_rev};
  const int idxs[2] = {left_idx, right_idx};
  const int xs[2] = {30, 80};
  for (int k = 0; k < 2; k++) {
    display.setCursor(xs[k], y);
    if (!busOkForMotor(idxs[k]) || !isfinite(revs[k])) {
      display.print(F("  --"));
      continue;
    }
    float deg = revs[k] * 360.0f;
    if (deg >= 0) display.print(F(" "));
    display.print(deg, 0);
    display.print((char)247);
    int fault = static_cast<int>(motors[idxs[k]]->last_result().values.fault);
    if (fault != 0) display.print(F("!"));
  }
}

void updateDisplay() {
  static unsigned long lastUpdateTime = 0;
  unsigned long currentTime = millis();
  
  // Update display at 10Hz (every 100ms)
  if (currentTime - lastUpdateTime < 100) {
    return;
  }
  lastUpdateTime = currentTime;
  
  // Auto-return to normal display after 3 seconds of debug display
  if (showDebugScreen && (currentTime - lastDebugTime > 3000)) {
    showDebugScreen = false;
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  // Show debug screen if active
  if (showDebugScreen) {
    display.setCursor(0, 0);
    display.println(F("DEBUG LOG:"));
    display.drawLine(0, 9, 127, 9, SSD1306_WHITE);
    
    // Display last 6 debug messages
    int yPos = 12;
    for (int i = 0; i < MAX_DEBUG_MESSAGES; i++) {
      int idx = (debugMessageIndex + i) % MAX_DEBUG_MESSAGES;
      if (debugMessages[idx].length() > 0) {
        display.setCursor(0, yPos);
        display.print(debugMessages[idx]);
        yPos += 9;
      }
    }
    display.display();
    return;
  }

  // Header: column titles for left / right arm (degrees)
  display.setCursor(0, 0);
  display.print(F("deg"));
  display.setCursor(30, 0);
  display.print(bus1_ok ? F(" LEFT") : F(" L-X"));
  display.setCursor(80, 0);
  display.print(bus2_ok ? F(" RIGHT") : F(" R-X"));
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);

  const int R0 = RIGHT_ARM_BASE;
  drawAngleRow(12, "S Z", cachedM1Current,  0, cachedM7Current,     R0 + 0);
  drawAngleRow(21, "S X", cachedM2M3_AxisX, 1, cachedM8M9_AxisX,    R0 + 1);
  drawAngleRow(30, "S Y", cachedM2M3_AxisY, 2, cachedM8M9_AxisY,    R0 + 2);
  drawAngleRow(39, "E1",  cachedM4M5_Axis1, 3, cachedM10M11_Axis1,  R0 + 3);
  drawAngleRow(48, "E2",  cachedM4M5_Axis2, 4, cachedM10M11_Axis2,  R0 + 4);
  drawAngleRow(57, "W X", cachedM6Current,  5, cachedM12Current,    R0 + 5);
  
  display.display();
}

void displayStatus(const char* message) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("STATUS:"));
  display.setCursor(0, 12);
  display.println(message);
  display.display();
}

void displayError(const char* error) {
  // Print to serial FIRST before any display operations
  Serial.println(F("!!! displayError() CALLED !!!"));
  Serial.print(F("Error message: "));
  Serial.println(error);
  
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("ERROR!"));
  display.setTextSize(1);
  display.setCursor(0, 24);
  display.println(error);
  display.display();
  display.invertDisplay(true);
  
  Serial.println(F("Display inverted via displayError()"));
}

void displayDebug(const char* message) {
  // Add message to circular buffer
  debugMessages[debugMessageIndex] = String(message);
  debugMessageIndex = (debugMessageIndex + 1) % MAX_DEBUG_MESSAGES;
  
  // Set flag to show debug screen
  showDebugScreen = true;
  lastDebugTime = millis();
  
  // Also print to serial
  Serial.print(F("DEBUG: "));
  Serial.println(message);
}

void scanI2C() {
  Serial.println(F("\nScanning I2C bus (Wire1)..."));
  byte error, address;
  int nDevices = 0;
  
  for(address = 1; address < 127; address++) {
    Wire1.beginTransmission(address);
    error = Wire1.endTransmission();
    
    if (error == 0) {
      Serial.print(F("I2C device found at address 0x"));
      if (address < 16) Serial.print("0");
      Serial.print(address, HEX);
      Serial.println(" !");
      nDevices++;
    }
    else if (error == 4) {
      Serial.print(F("Unknown error at address 0x"));
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
    }
  }
  
  if (nDevices == 0) {
    Serial.println(F("No I2C devices found"));
    Serial.println(F("Check wiring on Wire1:"));
    Serial.println(F("  SDA -> Wire1 SDA pin"));
    Serial.println(F("  SCL -> Wire1 SCL pin"));
    Serial.println(F("  VCC -> 3.3V or 5V"));
    Serial.println(F("  GND -> GND"));
  }
  else {
    Serial.print(F("Found "));
    Serial.print(nDevices);
    Serial.println(F(" device(s)"));
  }
}

// Per-arm cache pointers used by queryMotorsForDisplay()
struct ArmDisplayCache {
  const char* tag;
  int base;                // firmware index of the arm's first motor (0 or 6)
  bool* bus_ok;
  ACAN2517FD* bus;
  float* z_abs; float* z_cur; float* z_temp;      // Shoulder Z  (M1 / M7)
  float* sh_x;  float* sh_y;                      // Shoulder X/Y (M2M3 / M8M9)
  float* el_a1; float* el_a2;                     // Elbow A1/A2 (M4M5 / M10M11)
  float* w_abs; float* w_cur; float* w_temp;      // Wrist X     (M6 / M12)
};

static ArmDisplayCache kArmCaches[2] = {
  {"L", 0, &bus1_ok, &can_bus1,
   &cachedM1Abs, &cachedM1Current, &cachedM1Temp,
   &cachedM2M3_AxisX, &cachedM2M3_AxisY,
   &cachedM4M5_Axis1, &cachedM4M5_Axis2,
   &cachedM6Abs, &cachedM6Current, &cachedM6Temp},
  {"R", RIGHT_ARM_BASE, &bus2_ok, &can_bus2,
   &cachedM7Abs, &cachedM7Current, &cachedM7Temp,
   &cachedM8M9_AxisX, &cachedM8M9_AxisY,
   &cachedM10M11_Axis1, &cachedM10M11_Axis2,
   &cachedM12Abs, &cachedM12Current, &cachedM12Temp},
};

static Moteus::Query::Format displayQueryFormat() {
  Moteus::Query::Format query_fmt;
  query_fmt.mode = Moteus::kInt8;
  query_fmt.position = Moteus::kFloat;
  query_fmt.abs_position = Moteus::kFloat;  // External encoder
  query_fmt.motor_temperature = Moteus::kInt8;
  return query_fmt;
}

static bool armReady(const ArmDisplayCache& a) {
  return *a.bus_ok && motors[a.base] != nullptr;
}

// Single-axis joints (Shoulder Z, Wrist X): query both arms, then poll once.
static void querySingleAxisBothArms(int local_idx, bool is_wrist) {
  Moteus::Query::Format query_fmt = displayQueryFormat();
  for (auto& a : kArmCaches) {
    if (armReady(a)) motors[a.base + local_idx]->SetQuery(&query_fmt);
  }
  for (int r = 0; r < 3; r++) {
    pollAllBuses();
    delay(2);
  }
  for (auto& a : kArmCaches) {
    if (!armReady(a)) continue;
    const auto& result = motors[a.base + local_idx]->last_result().values;
    float abs_v = isfinite(result.abs_position) ? result.abs_position : result.position;
    const float dir = controlDirectionForMotor(a.base + local_idx);  // 컨트롤 방향으로 표시
    // 0.5를 0점으로. No wrap-around needed (±90° range, mechanical stops)
    if (is_wrist) {
      *a.w_abs = abs_v; *a.w_temp = result.motor_temperature; *a.w_cur = dir * (abs_v - 0.5f);
    } else {
      *a.z_abs = abs_v; *a.z_temp = result.motor_temperature; *a.z_cur = dir * (abs_v - 0.5f);
    }
  }
}

// Elbow pair: read last_result() directly - abs_position is always included via
// options_.query_format. Do NOT send separate SetQuery here unless needed, since it
// interferes with SetPosition control timing.
static void updateElbowCache(ArmDisplayCache& a, unsigned long& last_forced_query,
                             uint8_t& a1_nan_count, uint8_t& a2_nan_count) {
  if (!armReady(a)) return;
  Moteus* m_a1 = motors[a.base + 3];
  Moteus* m_a2 = motors[a.base + 4];
  auto a1_vals = m_a1->last_result().values;
  auto a2_vals = m_a2->last_result().values;

  // When control is idle, SetPosition() traffic stops and abs_position can remain NaN.
  // Refresh encoder data with a low-rate explicit query in that case.
  bool needForcedQuery = (!xbeeControlActive) || !isfinite(a1_vals.abs_position) || !isfinite(a2_vals.abs_position);
  if (needForcedQuery && (millis() - last_forced_query > 250)) {
    Moteus::Query::Format query_fmt = displayQueryFormat();
    m_a1->SetQuery(&query_fmt);
    m_a2->SetQuery(&query_fmt);
    a.bus->poll();
    delay(2);
    a1_vals = m_a1->last_result().values;
    a2_vals = m_a2->last_result().values;
    last_forced_query = millis();
  }

  if (!isfinite(a1_vals.abs_position)) {
    if (++a1_nan_count >= 5) {
      Serial.print(F("[WARN] M")); Serial.print(a.base + 4);
      Serial.println(F(" abs_position NaN - no encoder data!"));
      a1_nan_count = 0;
    }
  } else { a1_nan_count = 0; }

  if (!isfinite(a2_vals.abs_position)) {
    if (++a2_nan_count >= 5) {
      Serial.print(F("[WARN] M")); Serial.print(a.base + 5);
      Serial.println(F(" abs_position NaN - no encoder data!"));
      a2_nan_count = 0;
    }
  } else { a2_nan_count = 0; }

  // A1 = 차축 외부인코더, A2 = 합축 외부인코더
  *a.el_a1 = isfinite(a1_vals.abs_position) ? a1_vals.abs_position - 0.5f : *a.el_a1;
  *a.el_a2 = isfinite(a2_vals.abs_position) ? a2_vals.abs_position - 0.5f : *a.el_a2;
}

// Shoulder differential pair: query both arms, then poll once.
static void queryShoulderBothArms() {
  Moteus::Query::Format query_fmt = displayQueryFormat();
  for (auto& a : kArmCaches) {
    if (!armReady(a)) continue;
    motors[a.base + 1]->SetQuery(&query_fmt);
    motors[a.base + 2]->SetQuery(&query_fmt);
  }
  pollAllBuses();
  delay(5);
  for (auto& a : kArmCaches) {
    if (!armReady(a)) continue;
    auto s1 = motors[a.base + 1]->last_result().values;
    auto s2 = motors[a.base + 2]->last_result().values;
    float p1 = isfinite(s1.abs_position) ? s1.abs_position : s1.position;
    float p2 = isfinite(s2.abs_position) ? s2.abs_position : s2.position;

    // Apply zero offset: 0.5 as fixed zero, then normalize to -0.5 ~ +0.5
    p1 -= 0.5f;
    p2 -= 0.5f;
    if (p1 > 0.5f) p1 -= 1.0f; else if (p1 < -0.5f) p1 += 1.0f;
    if (p2 > 0.5f) p2 -= 1.0f; else if (p2 < -0.5f) p2 += 1.0f;

    // Differential kinematics: AxisX, AxisY
    *a.sh_x = (p1 + p2) / 2.0f;
    *a.sh_y = (p1 - p2) / 2.0f;
  }
}

// Query motors and cache values for display (called from main loop)
void queryMotorsForDisplay() {
  // Shoulder Z (M1 / M7) at 20Hz
  static unsigned long lastZQuery = 0;
  if (millis() - lastZQuery > 50) {
    querySingleAxisBothArms(0, false);
    lastZQuery = millis();
  }

  // Elbow (M4M5 / M10M11) display cache at 10Hz
  static unsigned long lastElbowQuery = 0;
  if (millis() - lastElbowQuery > 100) {
    static unsigned long lastForced[2] = {0, 0};
    static uint8_t nanA1[2] = {0, 0};
    static uint8_t nanA2[2] = {0, 0};
    for (int i = 0; i < 2; i++) {
      updateElbowCache(kArmCaches[i], lastForced[i], nanA1[i], nanA2[i]);
    }
    lastElbowQuery = millis();
  }

  // Shoulder X/Y (M2M3 / M8M9) at 20Hz
  static unsigned long lastShoulderQuery = 0;
  if (millis() - lastShoulderQuery > 50) {
    queryShoulderBothArms();
    lastShoulderQuery = millis();
  }

  // Wrist X (M6 / M12) at 20Hz
  static unsigned long lastWristQuery = 0;
  if (millis() - lastWristQuery > 50) {
    querySingleAxisBothArms(5, true);
    lastWristQuery = millis();
  }
}
