//——————————————————————————————————————————————————————————————————————————————
// GF3 Robot Control System - Both Arms (12 Motors, 2 CAN-FD Buses)
//  * Left Arm : Bus 1, Moteus ID 1-6 -> firmware M1-M6  (index 0-5)
//  * Right Arm: Bus 2, Moteus ID 7-12 -> firmware M7-M12 (index 6-11)
//  * Each arm: Shoulder 3-axis + Elbow 2-axis + Wrist 1-axis
//  * Hardware: Teensy MicroMod, MCP2517FD CAN controller
//  * https://mjbots.com/products/moteus-r4-11
//——————————————————————————————————————————————————————————————————————————————

#include <ACAN2517FD.h>
#include <Moteus.h>
#include "config.h"
#include "motor_control.h"
#include "display.h"
#include "neokey.h"
#include "xbee.h"
#include "serial_commands.h"

//——————————————————————————————————————————————————————————————————————————————
//  CAN Bus Controllers (2 buses)
//——————————————————————————————————————————————————————————————————————————————

ACAN2517FD can_bus1(BUS1_CS, SPI, 255);   // Left Arm  (Moteus ID 1-6)
ACAN2517FD can_bus2(BUS2_CS, SPI, 255);   // Right Arm (Moteus ID 7-12)

// CAN bus initialization status
bool bus1_ok = false;
bool bus2_ok = false;

//——————————————————————————————————————————————————————————————————————————————
//  Moteus Motor Controllers (12 motors)
//——————————————————————————————————————————————————————————————————————————————

// Left Arm - Bus 1
// IMPORTANT: abs_position must be in query_format so every SetPosition() response
// returns the external encoder value. Without this, last_result().abs_position = NaN
// after every control command, breaking position feedback.
auto makeOpts = [](int id) {
  Moteus::Options o;
  o.id = id;
  o.query_format.abs_position = Moteus::kFloat;  // external encoder (필수)
  o.query_format.motor_temperature = Moteus::kInt8;
  o.query_format.temperature = Moteus::kInt8;     // FET/board temperature
  o.query_format.fault = Moteus::kInt8;
  return o;
};
Moteus motor1(can_bus1, makeOpts(LEFT_SHOULDER_Z));
Moteus motor2(can_bus1, makeOpts(LEFT_SHOULDER_DIFF_M1));
Moteus motor3(can_bus1, makeOpts(LEFT_SHOULDER_DIFF_M2));
Moteus motor4(can_bus1, makeOpts(LEFT_ELBOW_DIFF_M1));
Moteus motor5(can_bus1, makeOpts(LEFT_ELBOW_DIFF_M2));
Moteus motor6(can_bus1, makeOpts(LEFT_WRIST_X));

// Right Arm - Bus 2 (Moteus ID 7-12, robot-hospital 기준)
Moteus motor7(can_bus2, makeOpts(RIGHT_SHOULDER_Z));
Moteus motor8(can_bus2, makeOpts(RIGHT_SHOULDER_DIFF_M1));
Moteus motor9(can_bus2, makeOpts(RIGHT_SHOULDER_DIFF_M2));
Moteus motor10(can_bus2, makeOpts(RIGHT_ELBOW_DIFF_M1));
Moteus motor11(can_bus2, makeOpts(RIGHT_ELBOW_DIFF_M2));
Moteus motor12(can_bus2, makeOpts(RIGHT_WRIST_X));

// Array of motor pointers for easy iteration (index 12-13 = neck, not used)
Moteus* motors[14] = {
  &motor1, &motor2, &motor3, &motor4, &motor5, &motor6,
  &motor7, &motor8, &motor9, &motor10, &motor11, &motor12,
  nullptr, nullptr
};

// Bus helpers: firmware index 0-5 -> Bus 1, 6-11 -> Bus 2
ACAN2517FD& busForMotor(int idx) {
  return (idx >= RIGHT_ARM_BASE) ? can_bus2 : can_bus1;
}

bool busOkForMotor(int idx) {
  if (idx < 0 || idx >= 2 * ARM_MOTOR_COUNT || motors[idx] == nullptr) return false;
  return (idx >= RIGHT_ARM_BASE) ? bus2_ok : bus1_ok;
}

void pollAllBuses() {
  if (bus1_ok) can_bus1.poll();
  if (bus2_ok) can_bus2.poll();
}

Moteus::PositionMode::Command position_cmd[14];
Moteus::PositionMode::Format position_fmt;

// Forward declarations - removed, now in motor_control.h

void setup() {
  pinMode (LED_BUILTIN, OUTPUT);

  // Let the world know we have begun!
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("=== GF3 ROBOT SYSTEM STARTUP ==="));
  Serial.println(F("Firmware: 12-Motor Dual Arm Control"));
  Serial.println(F("Left Arm : Bus1, Moteus ID 1-6 -> M1-M6"));
  Serial.println(F("Right Arm: Bus2, Moteus ID 7-12 -> M7-M12"));

  // Initialize OLED display on Wire1
  Serial.println(F("[SETUP] Initializing display..."));
  initDisplay();
  displayStatus("Initializing...");
  Serial.println(F("[SETUP] Display OK"));
  
  // Initialize NeoKey on Wire (I2C bus 0)
  Serial.println(F("[SETUP] Initializing NeoKey..."));
  initNeoKey();
  Serial.println(F("[SETUP] NeoKey OK"));
  
  // XBee wireless control disabled for USB wired control mode.
  // Serial4 is intentionally not initialized here.
  Serial.println(F("[SETUP] XBee disabled (USB control mode)"));

  // Initialize SPI bus
  Serial.println(F("[SETUP] Initializing SPI..."));
  SPI.begin();
  Serial.println(F("[SPI] Initialized SPI"));

  // CAN FD configuration: 1 Mbps arbitration, 1 Mbps data phase (slower for stability)
  ACAN2517FDSettings settings(
      ACAN2517FDSettings::OSC_40MHz, 1000ll * 1000ll, DataBitRateFactor::x1);
  settings.mArbitrationSJW = 2;
  settings.mDriverTransmitFIFOSize = 20;
  settings.mDriverReceiveFIFOSize = 20;

  // Initialize Bus 1 (Left Arm, Moteus ID 1-6)
  if (ENABLE_LEFT_ARM) {
    Serial.print(F("[CAN] Initializing Bus 1 (Left Arm)... "));
    uint32_t errorCode = can_bus1.begin(settings, NULL);
    if (errorCode != 0) {
      Serial.print(F("ERROR 0x")); Serial.println(errorCode, HEX);
      Serial.println(F("WARNING: Bus 1 failed, continuing anyway"));
      displayStatus("Bus1 WARN");
      delay(1000);
    } else {
      Serial.println(F("OK"));
      bus1_ok = true;
    }
  } else {
    Serial.println(F("[CAN] Bus 1 (Left Arm) disabled in config.h"));
  }

  // Initialize Bus 2 (Right Arm, Moteus ID 7-12)
  if (ENABLE_RIGHT_ARM) {
    Serial.print(F("[CAN] Initializing Bus 2 (Right Arm)... "));
    uint32_t errorCode = can_bus2.begin(settings, NULL);
    if (errorCode != 0) {
      Serial.print(F("ERROR 0x")); Serial.println(errorCode, HEX);
      Serial.println(F("WARNING: Bus 2 failed, continuing anyway"));
      displayStatus("Bus2 WARN");
      delay(1000);
    } else {
      Serial.println(F("OK"));
      bus2_ok = true;
    }
  } else {
    Serial.println(F("[CAN] Bus 2 (Right Arm) disabled in config.h"));
  }

  // Set up position format
  position_fmt.position = Moteus::kInt16;
  position_fmt.velocity = Moteus::kInt16;
  position_fmt.maximum_torque = Moteus::kInt16;
  position_fmt.feedforward_torque = Moteus::kInt16;
  position_fmt.kp_scale = Moteus::kInt16;
  position_fmt.kd_scale = Moteus::kInt16;
  position_fmt.stop_position = Moteus::kInt16;
  position_fmt.velocity_limit = Moteus::kInt16;
  position_fmt.accel_limit = Moteus::kInt16;

  // Initialize all motor commands with safe defaults
  for (int i = 0; i < 2 * ARM_MOTOR_COUNT; i++) {
    position_cmd[i].velocity_limit = 0.5;
    position_cmd[i].accel_limit = 0.1;
  }

  // Fault clearing removed - fault 33 is auto-cleared in XBee control loop
  // MakeStop() in setup was causing fault 102 communication errors
  Serial.println(F("[Motors] Skipping fault clearing in setup (auto-clear in main loop)"));

  // Send idle command (not stop) to motors on initialized buses
  // This keeps motors in position mode with zero torque, not stopped mode
  Serial.println(F("[Motors] Sending idle (zero torque) to motors on active buses..."));
  
  // Actually transmit the idle commands
  pollAllBuses();
  delay(50);  // Give motors time to process
  
  Serial.println(F("[Motors] Idle commands sent to active buses"));
  
  displayStatus("System Ready");
  delay(1000);
  
  Serial.println(F("=== SYSTEM READY ==="));
}

void loop() {
  // Prioritize incoming USB control commands to reduce command latency/dropouts.
  processSerialCommands();

  // Query motors and update cached values for display
  queryMotorsForDisplay();
  // Update OLED display
  updateDisplay();
  
  // XBee wireless input parser disabled in USB control mode.
  // updateXBee();
  
  // Update XBee continuous control
  updateXBeeControl();

  // Always poll CAN buses to receive pending responses
  pollAllBuses();
  
  // Handle serial commands again after heavy work to drain pending input quickly.
  processSerialCommands();
}
