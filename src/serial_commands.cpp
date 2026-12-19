#include "serial_commands.h"
#include "config.h"
#include "display.h"
#include "xbee.h"
#include "motor_control.h"
#include <ACAN2517FD.h>
#include <Moteus.h>

// External declarations from main.cpp
extern Moteus* motors[14];
extern bool bus1_ok;
extern bool bus2_ok;
extern ACAN2517FD can_bus1;
extern ACAN2517FD can_bus2;
extern Moteus::PositionMode::Format position_fmt;
extern String pendingCommand;

//——————————————————————————————————————————————————————————————————————————————
//  USB command protocol (dual arm)
//——————————————————————————————————————————————————————————————————————————————
//  Firmware index: 0-5 = Left arm M1-M6 (Bus1), 6-11 = Right arm M7-M12 (Bus2)
//
//  USBCTRL  <10 values>            -> left arm only (old single-arm GUI 호환)
//  USBCTRL  <10 left> <10 right>   -> both arms in one line (20 values)
//  USBCTRLR <10 values>            -> right arm only
//    10 values = z_pos z_vel sh_x sh_y sh_vel el_x el_y el_vel w_pos w_vel
//  USBENGAGE <mask 0..4095>  bit0-5 = M1-M6, bit6-11 = M7-M12
//——————————————————————————————————————————————————————————————————————————————

namespace {

constexpr int kNumArmMotors = 2 * ARM_MOTOR_COUNT;   // 12
constexpr uint16_t kAllEngagedMask = (1u << kNumArmMotors) - 1;  // 0x0FFF

bool usbTelemetryEnabled = true;
unsigned long lastUsbTelemetryMs = 0;
constexpr unsigned long kUsbTelemetryPeriodMs = 200;
unsigned long lastUsbCommandMs = 0;
constexpr unsigned long kUsbCommandTimeoutMs = 400;

struct ArmFrame {
  float z_pos, z_vel;
  float sh_x, sh_y, sh_vel;
  float el_x, el_y, el_vel;
  float w_pos, w_vel;
};

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

void clearSettledFlags() {
  for (int i = 0; i < 14; i++) {
    motorSettled[i] = false;
  }
}

// base = 0 (left, M1-M6) or RIGHT_ARM_BASE (right, M7-M12)
void applyUsbArmFrame(int base, const ArmFrame& f) {
  constexpr float kUsbVelocityScale = 5.0f;

  motorTargets[base + 0] = clampf(f.z_pos, -0.25f, 0.25f);
  motorVelocities[base + 0] = clampf(f.z_vel * kUsbVelocityScale, 0.05f, 20.0f);

  motorTargets[base + 1] = clampf(f.sh_x, -0.2083f, 0.2083f);
  motorTargets[base + 2] = clampf(f.sh_y, -0.2083f, 0.2083f);
  motorVelocities[base + 1] = motorVelocities[base + 2] = clampf(f.sh_vel * kUsbVelocityScale, 0.05f, 20.0f);

  motorTargets[base + 3] = clampf(f.el_x, -0.2083f, 0.2083f);
  motorTargets[base + 4] = clampf(f.el_y, 0.0f, 0.2778f);
  motorVelocities[base + 3] = motorVelocities[base + 4] = clampf(f.el_vel * kUsbVelocityScale, 0.05f, 960.0f);

  motorTargets[base + 5] = clampf(f.w_pos, -0.25f, 0.25f);
  motorVelocities[base + 5] = clampf(f.w_vel * kUsbVelocityScale, 0.05f, 20.0f);
}

void markUsbControlFrame() {
  lastUsbCommandMs = millis();
  clearSettledFlags();
  xbeeControlActive = true;
}

void applyUsbEngageMask(uint16_t mask) {
  for (int i = 0; i < kNumArmMotors; i++) {
    bool engaged = ((mask >> i) & 0x01) != 0;
    motorEngaged[i] = engaged;
    if (!engaged && motors[i]) {
      motors[i]->SetStop();
      motorSettled[i] = false;
    }
  }
  pollAllBuses();
}

uint16_t currentUsbEngageMask() {
  uint16_t mask = 0;
  for (int i = 0; i < kNumArmMotors; i++) {
    if (motorEngaged[i]) mask |= (1u << i);
  }
  return mask;
}

void printMotorTelemetry(int idx, float fallback_pos) {
  auto v = motors[idx]->last_result().values;
  float pos = isfinite(v.abs_position) ? controlDirectionForMotor(idx) * (v.abs_position - 0.5f)
                                       : (isfinite(v.position) ? v.position : fallback_pos);
  float vel = isfinite(v.velocity) ? v.velocity : 0.0f;
  float torque = isfinite(v.torque) ? v.torque : 0.0f;
  float temp = isfinite(v.motor_temperature) ? v.motor_temperature : 0.0f;
  float fet_temp = isfinite(v.temperature) ? v.temperature : 0.0f;
  int fault = static_cast<int>(v.fault);
  int mode = static_cast<int>(v.mode);
  int n = idx + 1;

  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_pos="));      Serial.print(pos, 5);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_vel="));      Serial.print(vel, 5);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_temp="));     Serial.print(temp, 2);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_fet_temp=")); Serial.print(fet_temp, 2);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_torque="));   Serial.print(torque, 5);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_mode="));     Serial.print(mode);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_fault="));    Serial.print(fault);
  Serial.print(F(" m")); Serial.print(n); Serial.print(F("_engaged="));  Serial.print(motorEngaged[idx] ? 1 : 0);
}

void printKV(const __FlashStringHelper* key, float value) {
  Serial.print(' ');
  Serial.print(key);
  Serial.print('=');
  Serial.print(value, 5);
}

void sendUsbTelemetry() {
  if (!usbTelemetryEnabled) return;
  if (millis() - lastUsbTelemetryMs < kUsbTelemetryPeriodMs) return;
  lastUsbTelemetryMs = millis();

  Serial.print(F("USBSTAT"));
  Serial.print(F(" ms="));
  Serial.print(lastUsbTelemetryMs);
  Serial.print(F(" active="));
  Serial.print(xbeeControlActive ? 1 : 0);
  Serial.print(F(" engage_mask="));
  Serial.print(static_cast<int>(currentUsbEngageMask()));
  Serial.print(F(" bus1="));
  Serial.print(bus1_ok ? 1 : 0);
  Serial.print(F(" bus2="));
  Serial.print(bus2_ok ? 1 : 0);

  // Left arm axes (keys unchanged from single-arm firmware)
  printKV(F("sh_x"), cachedM2M3_AxisX);
  printKV(F("sh_y"), cachedM2M3_AxisY);
  printKV(F("sh_x_target"), cachedM2M3_AxisX_Target);
  printKV(F("sh_y_target"), cachedM2M3_AxisY_Target);
  printKV(F("el_x"), cachedM4M5_Axis1);
  printKV(F("el_y"), cachedM4M5_Axis2);
  printKV(F("el_x_target"), cachedM4M5_Axis1_Target);
  printKV(F("el_y_target"), cachedM4M5_Axis2_Target);

  // Right arm axes ("r" prefix)
  printKV(F("rsh_x"), cachedM8M9_AxisX);
  printKV(F("rsh_y"), cachedM8M9_AxisY);
  printKV(F("rsh_x_target"), cachedM8M9_AxisX_Target);
  printKV(F("rsh_y_target"), cachedM8M9_AxisY_Target);
  printKV(F("rel_x"), cachedM10M11_Axis1);
  printKV(F("rel_y"), cachedM10M11_Axis2);
  printKV(F("rel_x_target"), cachedM10M11_Axis1_Target);
  printKV(F("rel_y_target"), cachedM10M11_Axis2_Target);

  // Per-motor: left M1-M6
  printMotorTelemetry(0, cachedM1Current);
  printMotorTelemetry(1, cachedM2M3_AxisX);
  printMotorTelemetry(2, cachedM2M3_AxisY);
  printMotorTelemetry(3, cachedM4M5_Axis1);
  printMotorTelemetry(4, cachedM4M5_Axis2);
  printMotorTelemetry(5, cachedM6Current);
  // Per-motor: right M7-M12
  printMotorTelemetry(6, cachedM7Current);
  printMotorTelemetry(7, cachedM8M9_AxisX);
  printMotorTelemetry(8, cachedM8M9_AxisY);
  printMotorTelemetry(9, cachedM10M11_Axis1);
  printMotorTelemetry(10, cachedM10M11_Axis2);
  printMotorTelemetry(11, cachedM12Current);

  Serial.println();
}

void stopAllMotorsAndDisableControl() {
  xbeeControlActive = false;
  for (int i = 0; i < kNumArmMotors; i++) {
    if (motors[i]) motors[i]->SetStop();
    motorTargets[i] = 0.0f;
    motorVelocities[i] = 1.0f;
    motorSettled[i] = false;
  }
  pollAllBuses();
}

// Print one motor's external encoder position (used by "home")
void printEncoderPosition(int idx) {
  if (!busOkForMotor(idx)) return;
  Moteus::Query::Format query_fmt;
  query_fmt.abs_position = Moteus::kFloat;
  query_fmt.position = Moteus::kFloat;
  motors[idx]->SetQuery(&query_fmt);
  busForMotor(idx).poll();
  delay(10);
  auto r = motors[idx]->last_result();
  Serial.print(F("M"));
  Serial.print(idx + 1);
  Serial.print(idx >= RIGHT_ARM_BASE ? F(" (R, bus2 id ") : F(" (L, bus1 id "));
  Serial.print((idx % ARM_MOTOR_COUNT) + 1);
  Serial.print(F(") abs_position: "));
  Serial.print(r.values.abs_position, 4);
  Serial.print(F(" (relative to 0.5: "));
  Serial.print(r.values.abs_position - 0.5, 4);
  Serial.println(F(" rev)"));
}

void scanBus(ACAN2517FD& bus, const __FlashStringHelper* title) {
  Serial.println(title);
  for (int id = 1; id <= 20; id++) {
    Moteus test_motor(bus, [id]() {
      Moteus::Options o;
      o.id = id;
      return o;
    }());

    Moteus::Query::Format query_fmt;
    query_fmt.mode = Moteus::kInt8;
    query_fmt.position = Moteus::kFloat;

    test_motor.SetQuery(&query_fmt);
    bus.poll();
    delay(5);

    auto result = test_motor.last_result();
    if (!isnan(result.values.position)) {
      Serial.print(F("  ID "));
      Serial.print(id);
      Serial.print(F(": FOUND - mode="));
      Serial.print((int)result.values.mode);
      Serial.print(F(", pos="));
      Serial.println(result.values.position, 4);
    }
  }
}

bool parseArmFrame(const char* s, ArmFrame& f) {
  return sscanf(s, "%f %f %f %f %f %f %f %f %f %f",
                &f.z_pos, &f.z_vel, &f.sh_x, &f.sh_y, &f.sh_vel,
                &f.el_x, &f.el_y, &f.el_vel, &f.w_pos, &f.w_vel) == 10;
}

}  // namespace

void initSerialCommands() {
  lastUsbCommandMs = millis();
}

void processSerialCommands() {
  if (xbeeControlActive && (millis() - lastUsbCommandMs > kUsbCommandTimeoutMs)) {
    stopAllMotorsAndDisableControl();
  }

  String val = "";
  
  // Check for pending command from XBee
  if (pendingCommand.length() > 0) {
    val = pendingCommand;
    pendingCommand = "";
  }
  // Non-blocking serial line parser (avoids 1s readStringUntil timeout stalls).
  else if (Serial.available() > 0) {
    static String lineBuffer = "";
    while (Serial.available() > 0) {
      char c = static_cast<char>(Serial.read());

      if (c == '\r') continue;

      if (c == '\n') {
        val = lineBuffer;
        lineBuffer = "";
        val.trim();
        break;
      }

      // 20-value dual-arm USBCTRL lines are ~250 chars.
      if (lineBuffer.length() < 480) {
        lineBuffer += c;
      } else {
        // Drop overlong lines to protect loop timing and parser behavior.
        lineBuffer = "";
      }
    }
  }
  
  // Process command if we have one
  if (val.length() > 0) {
    int stream_enable = 0;
    int engage_value = 0;

    if (val.startsWith("USBCTRLR ")) {
      // Right arm only
      ArmFrame right;
      if (parseArmFrame(val.c_str() + 9, right)) {
        applyUsbArmFrame(RIGHT_ARM_BASE, right);
        markUsbControlFrame();
      }
    }
    else if (val.startsWith("USBCTRL ")) {
      ArmFrame left, right;
      const char* p = val.c_str() + 8;
      int n = sscanf(p, "%f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f",
                     &left.z_pos, &left.z_vel, &left.sh_x, &left.sh_y, &left.sh_vel,
                     &left.el_x, &left.el_y, &left.el_vel, &left.w_pos, &left.w_vel,
                     &right.z_pos, &right.z_vel, &right.sh_x, &right.sh_y, &right.sh_vel,
                     &right.el_x, &right.el_y, &right.el_vel, &right.w_pos, &right.w_vel);
      if (n == 20) {
        applyUsbArmFrame(0, left);
        applyUsbArmFrame(RIGHT_ARM_BASE, right);
        markUsbControlFrame();
      } else if (n == 10) {
        // Old single-arm GUI: left arm only
        applyUsbArmFrame(0, left);
        markUsbControlFrame();
      }
      // Intentionally no per-frame ACK to keep USB control loop responsive.
    }
    else if (sscanf(val.c_str(), "USBSTREAM %d", &stream_enable) == 1) {
      usbTelemetryEnabled = (stream_enable != 0);
      Serial.print(F("OK USBSTREAM "));
      Serial.println(usbTelemetryEnabled ? 1 : 0);
    }
    else if (sscanf(val.c_str(), "USBENGAGEALL %d", &engage_value) == 1) {
      bool all_on = (engage_value != 0);
      applyUsbEngageMask(all_on ? kAllEngagedMask : 0);
      Serial.print(F("OK USBENGAGEALL "));
      Serial.println(all_on ? 1 : 0);
    }
    else if (sscanf(val.c_str(), "USBENGAGE %d", &engage_value) == 1) {
      if (engage_value < 0) engage_value = 0;
      if (engage_value > kAllEngagedMask) engage_value = kAllEngagedMask;
      applyUsbEngageMask(static_cast<uint16_t>(engage_value));
      Serial.print(F("OK USBENGAGE "));
      Serial.println(engage_value);
    }
    else if (val == "USBENABLE") {
      lastUsbCommandMs = millis();
      xbeeControlActive = true;
      Serial.println(F("OK USBENABLE"));
    }
    else if (val == "USBDISABLE") {
      stopAllMotorsAndDisableControl();
      Serial.println(F("OK USBDISABLE"));
    }
    else if (val == "USBSTOP") {
      stopAllMotorsAndDisableControl();
      Serial.println(F("OK USBSTOP"));
    }
    else if (val == "USBPING") {
      Serial.println(F("OK USBPONG"));
    }
    else if (val == "USBHELP") {
      Serial.println(F("USB CMDS (dual arm: L=M1-M6 bus1, R=M7-M12 bus2):"));
      Serial.println(F(" USBCTRL <10 left>              (left only)"));
      Serial.println(F(" USBCTRL <10 left> <10 right>   (both arms)"));
      Serial.println(F(" USBCTRLR <10 right>            (right only)"));
      Serial.println(F("   10 = z_pos z_vel sh_x sh_y sh_vel el_x el_y el_vel w_pos w_vel"));
      Serial.println(F(" USBSTREAM <0|1>"));
      Serial.println(F(" USBENGAGE <mask 0..4095> (bit0-5=M1-M6, bit6-11=M7-M12) | USBENGAGEALL <0|1>"));
      Serial.println(F(" USBENABLE | USBDISABLE | USBSTOP | USBPING"));
    }
    
    else if (val == "0" || val == "home") {
      // DISABLED: Zero point is now fixed at 0.5 (encoder midpoint)
      Serial.println(F("=== ENCODER ZERO SETTING DISABLED ==="));
      Serial.println(F("Zero point is fixed at encoder position 0.5"));
      Serial.println(F("Current encoder positions:"));
      displayDebug("Zero Fixed");
      for (int i = 0; i < kNumArmMotors; i++) {
        printEncoderPosition(i);
      }
      Serial.println(F("XBee mapping: 0 = +90°, 127 = 0°, 255 = -90°"));
      Serial.println(F("=========================="));
    }
    else if (val == "rezero") {
      Serial.println(F("=== REZERO ALL EXTERNAL ENCODERS ==="));
      Serial.println(F("Setting current encoder positions as zero reference"));
      displayDebug("Rezero All");
      
      for (int i = 0; i < kNumArmMotors; i++) {
        if (!busOkForMotor(i)) continue;
        
        Serial.print(F("  Motor M"));
        Serial.print(i + 1);
        Serial.print(F(": Sending rezero command... "));
        
        // Send "d rezero" command to reset external encoder offset
        String response = motors[i]->DiagnosticCommand("d rezero");
        Serial.print(F("Response: "));
        Serial.println(response);
        delay(50);
      }
      
      delay(100);
      Serial.println(F("All external encoder offsets reset to 0"));
      Serial.println(F("=========================="));
      displayDebug("Rezero Done");
    }
    else if (val == "s" || val == "scan") {
      Serial.println(F("=== SCANNING CAN BUSES FOR MOTORS (ID 1-20) ==="));
      if (bus1_ok) scanBus(can_bus1, F("\n--- Bus 1 (Left Arm, CS=10) ---"));
      if (bus2_ok) scanBus(can_bus2, F("\n--- Bus 2 (Right Arm, CS=9) ---"));
      Serial.println(F("\n=== SCAN COMPLETE ==="));
    }
    else if (val == "pid") {
      Serial.println(F("=== LOWERING PID GAINS ON ALL MOTORS ==="));
      Serial.println(F("Setting gentle PID parameters..."));
      
      for (int i = 0; i < kNumArmMotors; i++) {
        if (!busOkForMotor(i)) continue;
        Serial.print(F("Motor M"));
        Serial.print(i + 1);
        Serial.print(F(": "));
        
        // Lower position PID gains (not too low)
        motors[i]->DiagnosticCommand("conf set servo.pid_position.kp 10.0");
        delay(10);
        motors[i]->DiagnosticCommand("conf set servo.pid_position.ki 0.0");
        delay(10);
        motors[i]->DiagnosticCommand("conf set servo.pid_position.kd 0.2");
        delay(10);
        
        // Write to persistent storage
        motors[i]->DiagnosticCommand("conf write");
        delay(50);
        
        Serial.println(F("OK"));
      }
      
      Serial.println(F("=== PID GAINS UPDATED ==="));
      Serial.println(F("Restarting motors..."));
      
      // Restart motors to apply new settings
      for (int i = 0; i < kNumArmMotors; i++) {
        if (busOkForMotor(i)) motors[i]->SetStop();
      }
      
      pollAllBuses();
      delay(100);
      
      // Re-enable with zero torque idle
      for (int i = 0; i < kNumArmMotors; i++) {
        if (!busOkForMotor(i)) continue;
        Moteus::PositionMode::Command idle_cmd;
        idle_cmd.position = NaN;
        idle_cmd.velocity = 0.0;
        idle_cmd.maximum_torque = 0.0;
        motors[i]->SetPosition(idle_cmd, &position_fmt);
      }
      
      pollAllBuses();
      
      Serial.println(F("Motors restarted"));
    }
    else if (val == "stop") {
      Serial.println(F("STOP: All motors"));
      displayDebug("STOP");
      for (int i = 0; i < kNumArmMotors; i++) {
        if (motors[i]) motors[i]->SetStop();
      }
      pollAllBuses();
    }
  }

  // Always stream telemetry in USB mode so GUI can plot status continuously.
  sendUsbTelemetry();
}
