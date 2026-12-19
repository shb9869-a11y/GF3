#include "motor_control.h"
#include "config.h"
#include "display.h"
#include "xbee.h"

// Global flags
volatile bool interruptCommand = false;
volatile bool commandRunning = false;
String pendingCommand = "";
unsigned long lastXBeeCommand = 0;

// Cached position values (extern - defined in xbee.cpp)
extern float cachedM1Abs, cachedM1Current;
extern float cachedM6Abs, cachedM6Current;
extern float cachedM2M3_AxisX, cachedM2M3_AxisY, cachedM2M3_AxisX_Target, cachedM2M3_AxisY_Target;
extern float cachedM4M5_Axis1, cachedM4M5_Axis2, cachedM4M5_Axis1_Target, cachedM4M5_Axis2_Target;

// Joint label helper for logs/OLED: index 0-5 -> "L", 6-11 -> "R"
static const char* armTag(int idx) { return (idx >= RIGHT_ARM_BASE) ? "R" : "L"; }
static int localIndex(int idx) { return idx % ARM_MOTOR_COUNT; }  // 0-5 within an arm

//——————————————————————————————————————————————————————————————————————————————
//  Motor Configuration Definitions
//——————————————————————————————————————————————————————————————————————————————

// M1 (Left Shoulder Z) - Single Motor Configuration
SingleMotorConfig m1_config = {
    .motor_id = 0,
    .encoder_zero = 0.5f,
    .gear_ratio = 0.047619f,  // 1:21 gear ratio
    .max_velocity = 7.2f,  // motorVelocities[0]
    .limit_min = -0.25f,   // ±90°
    .limit_max = +0.25f,
    .kp_velocity = 16.0f,
    .max_torque = 100.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 0.6f,
    .cache_abs = &cachedM1Abs,
    .cache_current = &cachedM1Current
};

// M6 (Left Wrist X) - Single Motor Configuration
SingleMotorConfig m6_config = {
    .motor_id = 5,
    .encoder_zero = 0.5f,
    .gear_ratio = 0.023284f,  
    .max_velocity = 2.4f,  // motorVelocities[5]
    .limit_min = -0.25f,   // ±90°
    .limit_max = +0.25f,
    .kp_velocity = 16.0f,
    .max_torque = 30.0f,  // Reduced from 100.0f to reduce noise
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 0.6f,
    .cache_abs = &cachedM6Abs,
    .cache_current = &cachedM6Current
};

// M2/M3 (Left Shoulder) - Differential Joint Configuration
// moteus가 외부인코더(출력축)를 primary로 사용 → velocity는 출력축 rev/s 그대로 전송
DifferentialJointConfig shoulder_config = {  // motor_sign은 실측 후 조정
    .motor1_id = 1,           // M2
    .motor2_id = 2,           // M3
    .encoder_zero = 0.5f,
    .gear_ratio = 0.040476f,
    .max_velocity = 5.0f,
    .axis1_limit_min = -0.2083f,  // -75°
    .axis1_limit_max = +0.2083f,  // +75°
    .axis2_limit_min = -0.2083f,  // -75°
    .axis2_limit_max = +0.2083f,  // +75°
    .kp_velocity = 16.0f,
    .min_velocity = 0.12f,
    .max_torque = 100.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 4.8f,
    .motor_uses_external_encoder_primary = true,
    .motor1_sign = 1.0f,   // M2: 실측 후 조정
    .motor2_sign = 1.0f,   // M3: 실측 후 조정
    .cache_axis1_current = &cachedM2M3_AxisX,
    .cache_axis2_current = &cachedM2M3_AxisY,
    .cache_axis1_target = &cachedM2M3_AxisX_Target,
    .cache_axis2_target = &cachedM2M3_AxisY_Target
};

// M4/M5 (Left Elbow) - Differential Joint Configuration
// 외부인코더 기준 속도제어: axis velocity를 그대로 전송 (모터축 스케일링 안 함)
DifferentialJointConfig elbow_config = {
    .motor1_id = 3,           // M4 (차축)
    .motor2_id = 4,           // M5 (합축)
    .encoder_zero = 0.5f,
    .gear_ratio = 0.0176f,    // 1:56.8 감속
    .max_velocity = 2.0f,
    .axis1_limit_min = -0.2083f,  // -75° (Axis1: -60~+60 from XBee)
    .axis1_limit_max = +0.2083f,  // +75°
    .axis2_limit_min = 0.0f,      // 0° (Axis2: 0~+100 from XBee)
    .axis2_limit_max = +0.2778f,  // +100°
    // High-speed response profile for M45.
    .kp_velocity = 300.0f,
    .min_velocity = 0.08f,
    .max_torque = 5.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 600.0f,
    .velocity_limit_scale = 2.0f,
    .motor_uses_external_encoder_primary = true,   // 외부인코더 기준 velocity 그대로 전송
    .motor1_sign = 1.0f,   // Coupled kinematics 기준 실측 부호 보정
    .motor2_sign = 1.0f,   // Coupled kinematics 기준 실측 부호 보정
    .cache_axis1_current = &cachedM4M5_Axis1,
    .cache_axis2_current = &cachedM4M5_Axis2,
    .cache_axis1_target = &cachedM4M5_Axis1_Target,
    .cache_axis2_target = &cachedM4M5_Axis2_Target
};

//——————————————————————————————————————————————————————————————————————————————
//  Right Arm (Bus 2, Moteus ID 7-12 -> firmware M7-M12)
//  왼팔 설정을 그대로 복사함. 방향(sign)/영점/리밋은 오른팔 실측 후 조정할 것.
//——————————————————————————————————————————————————————————————————————————————

// M7 (Right Shoulder Z)
SingleMotorConfig m7_config = {
    .motor_id = 6,
    .encoder_zero = 0.5f,
    .gear_ratio = 0.047619f,
    .max_velocity = 7.2f,
    .limit_min = -0.25f,
    .limit_max = +0.25f,
    .kp_velocity = 16.0f,
    .max_torque = 100.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 0.6f,
    .cache_abs = &cachedM7Abs,
    .cache_current = &cachedM7Current,
    .invert_direction = true   // 2026-12-18: 7번은 모터 sign -1 그대로, 컨트롤 방향만 반대로
};

// M12 (Right Wrist X)
SingleMotorConfig m12_config = {
    .motor_id = 11,
    .encoder_zero = 0.5f,
    .gear_ratio = 0.023284f,
    .max_velocity = 2.4f,
    .limit_min = -0.25f,
    .limit_max = +0.25f,
    .kp_velocity = 16.0f,
    .max_torque = 30.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 0.6f,
    .cache_abs = &cachedM12Abs,
    .cache_current = &cachedM12Current
};

// M8/M9 (Right Shoulder) - Differential
DifferentialJointConfig r_shoulder_config = {
    .motor1_id = 7,           // M8
    .motor2_id = 8,           // M9
    .encoder_zero = 0.5f,
    .gear_ratio = 0.040476f,
    .max_velocity = 5.0f,
    .axis1_limit_min = -0.2083f,
    .axis1_limit_max = +0.2083f,
    .axis2_limit_min = -0.2083f,
    .axis2_limit_max = +0.2083f,
    .kp_velocity = 16.0f,
    .min_velocity = 0.12f,
    .max_torque = 100.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 32.0f,
    .velocity_limit_scale = 4.8f,
    .motor_uses_external_encoder_primary = true,
    .motor1_sign = 1.0f,   // M8: 실측 후 조정
    .motor2_sign = 1.0f,   // M9: 실측 후 조정
    .cache_axis1_current = &cachedM8M9_AxisX,
    .cache_axis2_current = &cachedM8M9_AxisY,
    .cache_axis1_target = &cachedM8M9_AxisX_Target,
    .cache_axis2_target = &cachedM8M9_AxisY_Target
};

// M10/M11 (Right Elbow) - Differential
DifferentialJointConfig r_elbow_config = {
    .motor1_id = 9,           // M10
    .motor2_id = 10,          // M11
    .encoder_zero = 0.5f,
    .gear_ratio = 0.0176f,
    .max_velocity = 2.0f,
    .axis1_limit_min = -0.2083f,
    .axis1_limit_max = +0.2083f,
    .axis2_limit_min = 0.0f,
    .axis2_limit_max = +0.2778f,
    .kp_velocity = 300.0f,
    .min_velocity = 0.08f,
    .max_torque = 5.0f,
    .kp_scale = 0.25f,
    .kd_scale = 0.25f,
    .accel_limit = 600.0f,
    .velocity_limit_scale = 2.0f,
    .motor_uses_external_encoder_primary = true,
    .motor1_sign = 1.0f,   // M10: 실측 후 조정
    .motor2_sign = 1.0f,   // M11: 실측 후 조정
    .cache_axis1_current = &cachedM10M11_Axis1,
    .cache_axis2_current = &cachedM10M11_Axis2,
    .cache_axis1_target = &cachedM10M11_Axis1_Target,
    .cache_axis2_target = &cachedM10M11_Axis2_Target
};

//——————————————————————————————————————————————————————————————————————————————
//  Differential Joint Control Function
//——————————————————————————————————————————————————————————————————————————————

bool controlDifferentialJoint(
    const DifferentialJointConfig& config,
    ACAN2517FD& can_bus,
    bool log_this_cycle
) {
    int m1_id = config.motor1_id;
    int m2_id = config.motor2_id;
    // Joint kind within an arm (same for left M2/M3 and right M8/M9, etc.)
    const int local1 = localIndex(m1_id);
    const bool is_shoulder_pair = (local1 == 1);  // M2/M3 or M8/M9
    const bool is_elbow_pair = (local1 == 3);     // M4/M5 or M10/M11
    char status_buf[24];
    bool m1_engaged = motorEngaged[m1_id];
    bool m2_engaged = motorEngaged[m2_id];

    // If both axes are disengaged, keep both motors torque-off.
    if (!m1_engaged && !m2_engaged) {
        motors[m1_id]->MakeStop();
        motors[m2_id]->MakeStop();
        can_bus.poll();
        motorSettled[m1_id] = false;
        motorSettled[m2_id] = false;
        return false;
    }
    
    // Check if we have valid targets
    if (motorTargets[m1_id] == 0.0 && motorTargets[m2_id] == 0.0) {
        return true; // Settled (no targets)
    }
    
    float joint_velocity = motorVelocities[m1_id];
    // if (joint_velocity < 1.0f) joint_velocity = 1.0f;  // Minimum base speed
    
    // Current output positions (prefer external encoder abs_position)
    auto m1_vals = motors[m1_id]->last_result().values;
    auto m2_vals = motors[m2_id]->last_result().values;
    
    // Log faults for debugging
    int m1_fault = static_cast<int>(m1_vals.fault);
    int m2_fault = static_cast<int>(m2_vals.fault);
    if (m1_fault != 0 || m2_fault != 0) {
        // Safety: any fault in a differential pair must stop that pair immediately.
        motors[m1_id]->MakeStop();
        motors[m2_id]->MakeStop();
        can_bus.poll();
        motorSettled[m1_id] = false;
        motorSettled[m2_id] = false;
        if (log_this_cycle) {
            Serial.print(F("  [DIFF M"));
            Serial.print(m1_id + 1);
            Serial.print(F("/M"));
            Serial.print(m2_id + 1);
            Serial.print(F(" FAULT] M"));
            Serial.print(m1_id + 1);
            Serial.print(F("="));
            Serial.print(m1_fault);
            Serial.print(F(" M"));
            Serial.print(m2_id + 1);
            Serial.print(F("="));
            Serial.println(m2_fault);
        }
        snprintf(status_buf, sizeof(status_buf), "ERR %s M%d%d FAULT",
                 armTag(m1_id), m1_id + 1, m2_id + 1);
        displayStatus(status_buf);
        return false;
    }
    
    float m1_pos_raw = m1_vals.abs_position;
    float m2_pos_raw = m2_vals.abs_position;

    // If last_result() abs_position is nan (overwritten by position cmd response),
    // fall back to cached values updated by queryMotorsForDisplay()
    float m1_pos, m2_pos;
    if (isfinite(m1_pos_raw)) {
        m1_pos = m1_pos_raw - config.encoder_zero;
    } else if (config.cache_axis1_current && isfinite(*config.cache_axis1_current)) {
        m1_pos = *config.cache_axis1_current;
    } else {
        return false;
    }
    if (isfinite(m2_pos_raw)) {
        m2_pos = m2_pos_raw - config.encoder_zero;
    } else if (config.cache_axis2_current && isfinite(*config.cache_axis2_current)) {
        m2_pos = *config.cache_axis2_current;
    } else {
        return false;
    }
    
    float axis1_current;
    float axis2_current;
    // Forward kinematics: direct mapping for both shoulder and M45 elbow.
    axis1_current = m1_pos;
    axis2_current = m2_pos;
    
    // Targets from XBee parsing (in revolutions)
    float axis1_target = motorTargets[m1_id];
    float axis2_target = motorTargets[m2_id];
    
    // Clamp joint targets to configured limits
    axis1_target = constrain(axis1_target, config.axis1_limit_min, config.axis1_limit_max);
    axis2_target = constrain(axis2_target, config.axis2_limit_min, config.axis2_limit_max);

    // No differential workspace projection in direct-axis mode.
    
    // Cache current/target for display
    if (config.cache_axis1_current) *config.cache_axis1_current = axis1_current;
    if (config.cache_axis2_current) *config.cache_axis2_current = axis2_current;
    if (config.cache_axis1_target) *config.cache_axis1_target = axis1_target;
    if (config.cache_axis2_target) *config.cache_axis2_target = axis2_target;
    
    // DEBUG: Moved to after velocity calculation to show computed values
    
    // Errors
    float axis1_error = axis1_target - axis1_current;
    float axis2_error = axis2_target - axis2_current;

    // Stuck encoder detection for differential joints:
    // if encoder positions are unchanged for N cycles while movement is commanded,
    // stop this joint pair and show an error on display.
    static bool enc_init[14] = {false};
    static float prev_m1_pos[14] = {0.0f};
    static float prev_m2_pos[14] = {0.0f};
    static uint8_t same_count[14] = {0};
    static bool stuck_latched[14] = {false};
    static unsigned long last_stuck_log_ms[14] = {0};

    const float same_pos_eps = 0.00005f;      // ~0.018 deg in rev units
    // Avoid false-positive stuck detection when encoder query/update cadence is slower than control loop.
    const uint8_t same_count_threshold = 80;  // ~0.8s at 100Hz loop
    const float min_cmd_speed_for_check = 8.0f;
    const float min_err_deg_for_check = 10.0f;

    if (!enc_init[m1_id]) {
        prev_m1_pos[m1_id] = m1_pos;
        prev_m2_pos[m1_id] = m2_pos;
        enc_init[m1_id] = true;
    }

    bool same_pos = (fabs(m1_pos - prev_m1_pos[m1_id]) < same_pos_eps) &&
                    (fabs(m2_pos - prev_m2_pos[m1_id]) < same_pos_eps);
    if (same_pos) {
        if (same_count[m1_id] < 255) same_count[m1_id]++;
    } else {
        same_count[m1_id] = 0;
        if (stuck_latched[m1_id]) {
            stuck_latched[m1_id] = false;
            snprintf(status_buf, sizeof(status_buf), "%s M%d%d ENC OK",
                     armTag(m1_id), m1_id + 1, m2_id + 1);
            displayStatus(status_buf);
        }
    }

    prev_m1_pos[m1_id] = m1_pos;
    prev_m2_pos[m1_id] = m2_pos;

    float axis1_err_deg_pre = fabs(axis1_error) * 360.0f;
    float axis2_err_deg_pre = fabs(axis2_error) * 360.0f;
    bool movement_commanded = (joint_velocity >= min_cmd_speed_for_check) &&
                              ((axis1_err_deg_pre >= min_err_deg_for_check) ||
                               (axis2_err_deg_pre >= min_err_deg_for_check));

    if (!stuck_latched[m1_id] && movement_commanded && same_count[m1_id] >= same_count_threshold) {
        stuck_latched[m1_id] = true;
        snprintf(status_buf, sizeof(status_buf), "ERR %s M%d%d ENC",
                 armTag(m1_id), m1_id + 1, m2_id + 1);
        displayStatus(status_buf);
    }

    if (stuck_latched[m1_id]) {
        motors[m1_id]->MakeStop();
        motors[m2_id]->MakeStop();
        can_bus.poll();

        unsigned long now_ms = millis();
        if (now_ms - last_stuck_log_ms[m1_id] > 500) {
            last_stuck_log_ms[m1_id] = now_ms;
            Serial.print(F("[DIFF-STUCK] M"));
            Serial.print(m1_id + 1);
            Serial.print(F("/M"));
            Serial.print(m2_id + 1);
            Serial.print(F(" encoder unchanged x"));
            Serial.print(same_count[m1_id]);
            Serial.print(F(" | err="));
            Serial.print(axis1_err_deg_pre, 1);
            Serial.print(F("/"));
            Serial.print(axis2_err_deg_pre, 1);
            Serial.print(F(" deg | speed="));
            Serial.println(joint_velocity, 2);
        }
        return false;
    }
    
    // Use the same differential control profile for M2/M3 and M4/M5.
    // This keeps per-joint torque/velocity limits from each config unchanged.
    bool shoulder_or_elbow_profile = is_shoulder_pair || is_elbow_pair;
    const bool verbose_diff_debug = false;

    // Adaptive deadband
    float err_deg = sqrt(axis1_error*axis1_error + axis2_error*axis2_error) * 360.0;
    float deadband;
    if (shoulder_or_elbow_profile) {
        // Elbow: tighter deadband to avoid early hold and improve response.
        if (err_deg > 30.0f) deadband = 0.008f;      // 2.9°
        else if (err_deg > 10.0f) deadband = 0.005f; // 1.8°
        else deadband = 0.002f;                      // 0.7°
    } else {
        if (err_deg > 30.0f) deadband = 0.020f;      // 7.2°
        else if (err_deg > 10.0f) deadband = 0.015f; // 5.4°
        else deadband = 0.008f;                      // 2.9°
    }
    
    bool settled1 = (!m1_engaged) || (fabs(axis1_error) < deadband);
    bool settled2 = (!m2_engaged) || (fabs(axis2_error) < deadband);
    bool both_settled = settled1 && settled2;
    motorSettled[m1_id] = both_settled;
    motorSettled[m2_id] = both_settled;
    
    // Direct mapping: No inverse kinematics needed
    // M2 → Axis1, M3 → Axis2 (independent axes)
    float m1_target_relative = axis1_target;  // M2 목표 = Axis1 목표
    float m2_target_relative = axis2_target;  // M3 목표 = Axis2 목표
    
    // Clamp motor targets to axis limits
    m1_target_relative = constrain(m1_target_relative, config.axis1_limit_min, config.axis1_limit_max);
    m2_target_relative = constrain(m2_target_relative, config.axis2_limit_min, config.axis2_limit_max);
    
    // Per-joint hold-state tracking (index by first motor of the pair)
    static bool was_settled[14] = {false};
    if (both_settled) {
        // Elbow (M4/M5, M10/M11) hold 모드 진입 로그
        if (is_elbow_pair) {
            if (!was_settled[m1_id]) {
                char buf[120];
                snprintf(buf, sizeof(buf),
                    "[%s-M%d%d-HOLD] SETTLED → hold mode. cur=%.1f/%.1f° tar=%.1f/%.1f°\n",
                    armTag(m1_id), m1_id + 1, m2_id + 1,
                    axis1_current*360.0f, axis2_current*360.0f,
                    axis1_target*360.0f, axis2_target*360.0f);
                Serial.write(buf);
                was_settled[m1_id] = true;
            }
        }
        if (log_this_cycle) {
            Serial.print(F("  [DIFF] M"));
            Serial.print(m1_id + 1);
            Serial.print(F(",M"));
            Serial.print(m2_id + 1);
            Serial.print(F(" SETTLED: Axis1="));
            Serial.print(axis1_current * 360.0, 1);
            Serial.print(F("° Axis2="));
            Serial.print(axis2_current * 360.0, 1);
            Serial.println(F("° -> HOLD"));
        }
        
        // Hold current using motor position
        float m1_motor_pos = motors[m1_id]->last_result().values.position;
        float m2_motor_pos = motors[m2_id]->last_result().values.position;
        
        Moteus::PositionMode::Command hold_cmd;
        hold_cmd.position = m1_motor_pos;
        hold_cmd.velocity = NaN;
        hold_cmd.velocity_limit = 0.1;
        hold_cmd.maximum_torque = 5.0;  // Medium motor: stronger holding torque
        hold_cmd.kp_scale = 1.0;
        hold_cmd.kd_scale = 1.0;
        hold_cmd.feedforward_torque = 0.0;
        hold_cmd.watchdog_timeout = NaN;
        hold_cmd.accel_limit = 1.0;
        hold_cmd.stop_position = NaN;
        if (m1_engaged) {
            motors[m1_id]->SetPosition(hold_cmd, &position_fmt);
        } else {
            motors[m1_id]->MakeStop();
        }
        
        hold_cmd.position = m2_motor_pos;
        if (m2_engaged) {
            motors[m2_id]->SetPosition(hold_cmd, &position_fmt);
        } else {
            motors[m2_id]->MakeStop();
        }
    } else {
        // Elbow settle 상태 추적 리셋
        if (is_elbow_pair && was_settled[m1_id]) {
            Serial.print(F("["));
            Serial.print(armTag(m1_id));
            Serial.println(F("-ELBOW-MOVE] Exiting hold mode → velocity control"));
            was_settled[m1_id] = false;
        }
        // Axis-based velocity control with INDEPENDENT limits per axis
        float axis1_err_deg = fabs(axis1_error) * 360.0;
        float axis2_err_deg = fabs(axis2_error) * 360.0;
        
        // Adaptive velocity limit per axis
        float adaptive_vel1, adaptive_vel2;
        if (shoulder_or_elbow_profile) {
            // Follow XBee speed input directly to avoid immediate high-speed saturation.
            adaptive_vel1 = joint_velocity;
            adaptive_vel2 = joint_velocity;
        } else {
            if (axis1_err_deg > 30.0f) adaptive_vel1 = joint_velocity * 1.25f;
            else if (axis1_err_deg > 10.0f) adaptive_vel1 = joint_velocity * 0.90f;
            else adaptive_vel1 = joint_velocity * 0.65f;

            if (axis2_err_deg > 30.0f) adaptive_vel2 = joint_velocity * 1.25f;
            else if (axis2_err_deg > 10.0f) adaptive_vel2 = joint_velocity * 0.90f;
            else adaptive_vel2 = joint_velocity * 0.65f;
        }
        
        // Velocity control in AXIS space
        float axis1_velocity = axis1_error * config.kp_velocity;
        float axis2_velocity = axis2_error * config.kp_velocity;

        // Disengaged axes remain torque-off regardless of target/error.
        if (!m1_engaged) axis1_velocity = 0.0f;
        if (!m2_engaged) axis2_velocity = 0.0f;

        // Test mode: no cross-axis guard/priority logic for M45.

        axis1_velocity = constrain(axis1_velocity, -adaptive_vel1, adaptive_vel1);
        axis2_velocity = constrain(axis2_velocity, -adaptive_vel2, adaptive_vel2);
        
        // Minimum velocity for each axis
        if (m1_engaged && fabs(axis1_error) > deadband && fabs(axis1_velocity) < config.min_velocity) {
            axis1_velocity = (axis1_error > 0) ? config.min_velocity : -config.min_velocity;
        }
        if (m2_engaged && fabs(axis2_error) > deadband && fabs(axis2_velocity) < config.min_velocity) {
            axis2_velocity = (axis2_error > 0) ? config.min_velocity : -config.min_velocity;
        }
        
        float m1_velocity;
        float m2_velocity;
        // Inverse kinematics: direct mapping for both shoulder and M45 elbow.
        m1_velocity = axis1_velocity;
        m2_velocity = axis2_velocity;
        
        // Per-motor velocity limits (use corresponding axis limits)
        float m1_limit = adaptive_vel1;  // M2 uses Axis1 limit
        float m2_limit = adaptive_vel2;  // M3 uses Axis2 limit
        // Direct-axis mode: keep independent per-axis limits.
        
        // DEBUG: M2/M3 (shoulder) detailed state (every 4 cycles = ~160ms)
        static uint16_t m2m3_debug_counter = 0;
        if (verbose_diff_debug && is_shoulder_pair) {
            m2m3_debug_counter++;
            if (m2m3_debug_counter >= 4) {
                m2m3_debug_counter = 0;
                float dbg_vscale = config.motor_uses_external_encoder_primary ? 1.0f : (1.0f / config.gear_ratio);
                float m2_vel_cmd = m1_velocity * dbg_vscale * config.motor1_sign;
                float m3_vel_cmd = m2_velocity * dbg_vscale * config.motor2_sign;
                float m2_vlim = m1_limit * config.velocity_limit_scale * dbg_vscale;
                float m3_vlim = m2_limit * config.velocity_limit_scale * dbg_vscale;
                auto m2r = motors[m1_id]->last_result().values;
                auto m3r = motors[m2_id]->last_result().values;
                char debug_buf[240];
                snprintf(debug_buf, sizeof(debug_buf),
                    "[M23] tar=%.1f/%.1fdeg cur=%.1f/%.1fdeg err=%.1f/%.1fdeg | "
                    "pos_src=%s/%s | vel_axis=%.2f/%.2f | vel_mix=%.2f/%.2f | vel_tx=%.2f/%.2f | vlim=%.2f/%.2f | "
                    "alim=%.1f | mtq=%.1f | mode=%d/%d fault=%d/%d\n",
                    motorTargets[m1_id]*360.0f, motorTargets[m2_id]*360.0f,
                    axis1_current*360.0f, axis2_current*360.0f,
                    axis1_error*360.0f, axis2_error*360.0f,
                    isfinite(m1_pos_raw)?"raw":"cache",
                    isfinite(m2_pos_raw)?"raw":"cache",
                    axis1_velocity, axis2_velocity,
                    m1_velocity, m2_velocity,
                    m2_vel_cmd, m3_vel_cmd,
                    m2_vlim, m3_vlim,
                    config.accel_limit * dbg_vscale,
                    config.max_torque,
                    (int)m2r.mode, (int)m3r.mode,
                    (int)m2r.fault, (int)m3r.fault);
                Serial.write(debug_buf);
            }
        }
        // DEBUG: M4/M5 (elbow) 상세 (every 4 cycles = ~160ms)
        static uint16_t m4m5_debug_counter = 0;
        if (verbose_diff_debug && is_elbow_pair) {  // elbow 차축/합축
            m4m5_debug_counter++;
            if (m4m5_debug_counter >= 4) {
                m4m5_debug_counter = 0;
                float dbg_vscale = config.motor_uses_external_encoder_primary ? 1.0f : (1.0f / config.gear_ratio);
                // Show the exact velocity sign/magnitude that is sent to each motor.
                float m4_vel_cmd = m1_velocity * dbg_vscale * config.motor1_sign;
                float m5_vel_cmd = m2_velocity * dbg_vscale * config.motor2_sign;
                float m4_vlim = m1_limit * config.velocity_limit_scale * dbg_vscale;
                float m5_vlim = m2_limit * config.velocity_limit_scale * dbg_vscale;
                // 모터 실제 응답값
                auto m4r = motors[m1_id]->last_result().values;
                auto m5r = motors[m2_id]->last_result().values;
                char debug_buf[240];
                snprintf(debug_buf, sizeof(debug_buf),
                    "[M45] tar=%.1f/%.1f° cur=%.1f/%.1f° err=%.1f/%.1f° | "
                    "pos_src=%s/%s | vel_axis=%.2f/%.2f | vel_mix=%.2f/%.2f | vel_tx=%.2f/%.2f | vlim=%.1f/%.1f | "
                    "alim=%.1f | mtq=%.1f | mode=%d/%d fault=%d/%d\n",
                    motorTargets[m1_id]*360.0f, motorTargets[m2_id]*360.0f,
                    axis1_current*360.0f, axis2_current*360.0f,
                    axis1_error*360.0f, axis2_error*360.0f,
                    isfinite(m1_pos_raw)?"raw":"cache",
                    isfinite(m2_pos_raw)?"raw":"cache",
                    axis1_velocity, axis2_velocity,
                    m1_velocity, m2_velocity,
                    m4_vel_cmd, m5_vel_cmd,
                    m4_vlim, m5_vlim,
                    config.accel_limit * dbg_vscale,
                    config.max_torque,
                    (int)m4r.mode, (int)m5r.mode,
                    (int)m4r.fault, (int)m5r.fault);
                Serial.write(debug_buf);
            }
        }
        
        // Motor commands
        // gear ratio 변환: motor_uses_external_encoder_primary = false 이면
        // 출력축 속도를 모터축 속도로 변환 (velocity *= 1/gear_ratio)
        float vel_scale = config.motor_uses_external_encoder_primary ? 1.0f : (1.0f / config.gear_ratio);

        Moteus::PositionMode::Command cmd1;
        cmd1.position = NaN;
        cmd1.stop_position = NaN;
        cmd1.velocity = m1_velocity * vel_scale * config.motor1_sign;
        cmd1.velocity_limit = m1_limit * config.velocity_limit_scale * vel_scale;
        cmd1.accel_limit = config.accel_limit * vel_scale;
        cmd1.maximum_torque = config.max_torque;
        cmd1.kp_scale = config.kp_scale;
        cmd1.kd_scale = config.kd_scale;
        cmd1.feedforward_torque = 0.0;
        cmd1.watchdog_timeout = NaN;
        if (m1_engaged) {
            motors[m1_id]->SetPosition(cmd1, &position_fmt);
        } else {
            motors[m1_id]->MakeStop();
        }
        
        Moteus::PositionMode::Command cmd2;
        cmd2.position = NaN;
        cmd2.stop_position = NaN;
        cmd2.velocity = m2_velocity * vel_scale * config.motor2_sign;
        cmd2.velocity_limit = m2_limit * config.velocity_limit_scale * vel_scale;
        cmd2.accel_limit = config.accel_limit * vel_scale;
        cmd2.maximum_torque = config.max_torque;
        cmd2.kp_scale = config.kp_scale;
        cmd2.kd_scale = config.kd_scale;
        cmd2.feedforward_torque = 0.0;
        cmd2.watchdog_timeout = NaN;
        if (m2_engaged) {
            motors[m2_id]->SetPosition(cmd2, &position_fmt);
        } else {
            motors[m2_id]->MakeStop();
        }
    }
    
    return both_settled;
}

//——————————————————————————————————————————————————————————————————————————————
//  Single Motor Control Function
//——————————————————————————————————————————————————————————————————————————————

float controlDirectionForMotor(int motor_idx) {
    SingleMotorConfig* cfgs[] = {&m1_config, &m6_config, &m7_config, &m12_config};
    for (auto* c : cfgs) {
        if (c->motor_id == motor_idx) return c->invert_direction ? -1.0f : 1.0f;
    }
    return 1.0f;
}

bool controlSingleMotor(SingleMotorConfig& config, ACAN2517FD& can_bus, bool log_this_cycle) {
    int motor_id = config.motor_id;

    if (!motorEngaged[motor_id]) {
        motors[motor_id]->MakeStop();
        can_bus.poll();
        motorSettled[motor_id] = false;
        return false;
    }
    
    // Static state variables (per motor)
    static bool initialized[14] = {false};
    static unsigned long fault_clear_time[14] = {0};
    static bool fault_clearing[14] = {false};
    static float prev_target[14];
    static float vel_prev[14] = {0.0f};
    static float acc_prev[14] = {0.0f};
    static unsigned long last_ms[14] = {0};
    static bool hold_latched[14] = {false};
    static unsigned long settle_time[14] = {0};
    
    // Initialize on first call
    if (!initialized[motor_id]) {
        prev_target[motor_id] = NAN;
        initialized[motor_id] = true;
    }
    
    // Non-blocking fault clearing
    if (fault_clearing[motor_id]) {
        if (millis() - fault_clear_time[motor_id] >= 50) {
            fault_clearing[motor_id] = false;
        } else {
            return false; // Still waiting
        }
    }
    
    auto vals_check = motors[motor_id]->last_result().values;
    int fault = static_cast<int>(vals_check.fault);
    if (fault != 0) {
        Serial.print(F("  [M"));
        Serial.print(motor_id + 1);
        Serial.print(F("] Fault "));
        Serial.print(fault);
        Serial.println(F(" clearing with Stop..."));
        motors[motor_id]->MakeStop();
        can_bus.poll();
        fault_clearing[motor_id] = true;
        fault_clear_time[motor_id] = millis();
        return false;
    }
    
    // Get target from motorTargets array
    // invert_direction: 컨트롤에서 온 각도를 모터 쪽 방향으로 뒤집는다 (리밋이 ±대칭이라 범위는 그대로)
    const float dir = config.invert_direction ? -1.0f : 1.0f;
    float target_rel = dir * motorTargets[motor_id];
    
    // Detect target change
    bool target_changed = false;
    if (!isfinite(prev_target[motor_id])) {
        prev_target[motor_id] = target_rel;
    } else if (fabs(target_rel - prev_target[motor_id]) > 0.002f) { // ~0.72°
        target_changed = true;
        prev_target[motor_id] = target_rel;
    }
    
    // Get current position from external encoder
    auto vals = motors[motor_id]->last_result().values;
    float pos_raw = vals.abs_position;
    
    // Safety: Skip control if encoder invalid (prevent NaN propagation)
    if (!isfinite(pos_raw)) {
        motorSettled[motor_id] = false;
        return false;
    }
    
    // Apply zero offset to get signed domain [-0.5, 0.5)
    float cur_rel = pos_raw - config.encoder_zero;
    
    // Update cache
    if (config.cache_abs) *config.cache_abs = pos_raw;
    if (config.cache_current) *config.cache_current = dir * cur_rel;  // 화면·GUI 에는 컨트롤 방향으로 표시
    
    // Calculate error (direct path - no wrapping due to physical limits)
    float diff = target_rel - cur_rel;
    float err_deg = fabs(diff) * 360.0f;
    
    // Adaptive deadband
    float deadband;
    if (err_deg > 30.0f) deadband = 0.020f;       // 7.2°
    else if (err_deg > 10.0f) deadband = 0.015f;  // 5.4°
    else deadband = 0.008f;                        // 2.9°
    
    // Hysteretic settle/exit bands
    bool settled = fabs(diff) < deadband;
    float deadband_exit = deadband * 10.0f; // ultra-wide band
    if (deadband_exit < deadband + 0.056f) deadband_exit = deadband + 0.056f; // +~20° minimum
    
    // Break hold if target changed
    if (target_changed) {
        hold_latched[motor_id] = false;
        settle_time[motor_id] = 0;
    }
    
    if (!hold_latched[motor_id] && settled) {
        hold_latched[motor_id] = true;
        settle_time[motor_id] = millis();
    }
    
    // Require minimum 500ms settle before allowing exit
    bool settle_timer_ok = (millis() - settle_time[motor_id]) > 500;
    if (hold_latched[motor_id] && fabs(diff) <= deadband_exit && settle_timer_ok) {
        // Position hold mode
        float motor_pos = motors[motor_id]->last_result().values.position;
        Moteus::PositionMode::Command stop_cmd;
        stop_cmd.position = motor_pos;
        stop_cmd.stop_position = NaN;
        stop_cmd.velocity = 0.0f;
        stop_cmd.velocity_limit = 0.1f;
        stop_cmd.accel_limit = 1.0f;
        stop_cmd.maximum_torque = config.max_torque;
        stop_cmd.kp_scale = 2.0f;  // Double stiffness
        stop_cmd.kd_scale = 1.5f;  // Extra damping
        stop_cmd.feedforward_torque = 0.0f;
        stop_cmd.watchdog_timeout = NaN;
        motors[motor_id]->SetPosition(stop_cmd, &position_fmt);
        
        // Reset smoothers
        vel_prev[motor_id] = 0.0f;
        acc_prev[motor_id] = 0.0f;
        last_ms[motor_id] = millis();
        
        motorSettled[motor_id] = true;
        return true;
    }
    
    motorSettled[motor_id] = false;
    
    // Adaptive velocity scaling
    float adaptive_velocity;
    if (err_deg > 4.0f) adaptive_velocity = config.max_velocity * 4.0f;
    else if (err_deg > 1.25f) adaptive_velocity = config.max_velocity * 2.8f;
    else adaptive_velocity = config.max_velocity * 2.0f;
    if (adaptive_velocity > 28.8f) adaptive_velocity = 28.8f;
    
    // Velocity control
    float velocity = diff * config.kp_velocity;
    velocity = constrain(velocity, -adaptive_velocity, adaptive_velocity);
    
    // Smooth acceleration with jerk limiting
    unsigned long now_ms = millis();
    float dt = (last_ms[motor_id] == 0) ? 0.02f : ((now_ms - last_ms[motor_id]) / 1000.0f);
    last_ms[motor_id] = now_ms;
    
    if (target_changed && dt > 0.05f) dt = 0.02f;
    
    float slew_rate = config.accel_limit;
    float a_des = (velocity - vel_prev[motor_id]) / dt;
    
    // Jerk limit (disabled)
    // float jerk_max = (err_deg > 8.0f) ? 80.0f : (err_deg > 2.5f) ? 40.0f : 20.0f;
    // float da_max = jerk_max * dt;
    // float a_delta = a_des - acc_prev[motor_id];
    // if (a_delta > da_max) a_delta = da_max;
    // if (a_delta < -da_max) a_delta = -da_max;
    // float a_cmd = acc_prev[motor_id] + a_delta;
    
    float a_cmd = a_des;  // Direct acceleration without jerk limiting
    if (a_cmd > slew_rate) a_cmd = slew_rate;
    if (a_cmd < -slew_rate) a_cmd = -slew_rate;
    
    float velocity_slewed = vel_prev[motor_id] + a_cmd * dt;
    acc_prev[motor_id] = a_cmd;
    vel_prev[motor_id] = velocity_slewed;
    
    // Send velocity command
    Moteus::PositionMode::Command cmd;
    cmd.position = NaN;
    cmd.stop_position = NaN;
    cmd.velocity = velocity_slewed;
    cmd.velocity_limit = adaptive_velocity * config.velocity_limit_scale;
    cmd.accel_limit = config.accel_limit * 0.5f;  // Reduced for wider decel zone
    cmd.maximum_torque = config.max_torque;
    cmd.kp_scale = config.kp_scale;
    cmd.kd_scale = config.kd_scale;
    cmd.feedforward_torque = 0.0f;
    cmd.watchdog_timeout = NaN;
    motors[motor_id]->SetPosition(cmd, &position_fmt);
    
    if (log_this_cycle) {
        Serial.print(F("  [M"));
        Serial.print(motor_id + 1);
        Serial.print(F("] tar="));
        Serial.print(target_rel * 360.0f, 1);
        Serial.print(F("° cur="));
        Serial.print(cur_rel * 360.0f, 1);
        Serial.print(F("° err="));
        Serial.print(diff * 360.0f, 1);
        Serial.print(F("° vel="));
        Serial.println(velocity_slewed, 2);
    }
    
    return true;
}

//——————————————————————————————————————————————————————————————————————————————
//  Fault Management
//——————————————————————————————————————————————————————————————————————————————

/**
 * Check motor for faults and perform non-blocking fault clearing if needed.
 * 
 * @param motor_id Motor index (0-13)
 * @param can_bus CAN bus instance to use for communication
 * @return true if motor is ready (no fault or fault cleared), false if fault clearing in progress (skip this cycle)
 */
bool checkAndClearMotorFault(int motor_id, ACAN2517FD& can_bus) {
    // Per-motor fault clearing state (static to persist across calls)
    static unsigned long fault_clear_time[14] = {0};
    static bool fault_clearing[14] = {false};
    
    // Helper: read current fault code from latest status
    auto read_fault = [&]() -> int {
        return static_cast<int>(motors[motor_id]->last_result().values.fault);
    };

    // Check if currently in fault clearing wait period
    if (fault_clearing[motor_id]) {
        if (millis() - fault_clear_time[motor_id] < 50) {
            // Still waiting, skip this motor for now
            return false;
        }

        // Wait period complete: verify fault really cleared before allowing control.
        fault_clearing[motor_id] = false;
        int post_wait_fault = read_fault();
        if (post_wait_fault == 0) {
            return true;
        }
    }

    // Check for faults
    auto motor_values = motors[motor_id]->last_result().values;
    int fault_code = static_cast<int>(motor_values.fault);
    
    if (fault_code != 0) {
        // Check temperature - if critical (>70°C), do NOT clear fault
        float temp = motor_values.motor_temperature;
        if (temp > 70.0) {
            Serial.print(F("  [M"));
            Serial.print(motor_id + 1);
            Serial.print(F("] CRITICAL TEMPERATURE "));
            Serial.print(temp, 1);
            Serial.println(F("°C - Motor stopped permanently!"));
            motors[motor_id]->MakeStop();
            can_bus.poll();
            return false;  // Do not clear fault, keep motor stopped
        }
        
        Serial.print(F("  [M"));
        Serial.print(motor_id + 1);
        Serial.print(F("] Fault "));
        Serial.print(fault_code);
        Serial.println(F(" clearing with Stop..."));
        
        // Send Stop command to clear fault
        motors[motor_id]->MakeStop();
        can_bus.poll();
        
        // Start fault clearing wait period
        fault_clearing[motor_id] = true;
        fault_clear_time[motor_id] = millis();
        
        return false;  // Skip this motor for now
    }
    
    // No fault, ready to proceed
    return true;
}

/**
 * Generate fault code based on motor temperatures (M1-M6) and control state.
 * Reads temperatures directly from motor status.
 * 
 * @param control_active Whether XBee control is active
 * @return Fault code byte with following bits:
 *         bit 0-5: M1-M6 Temperature warning (>60°C)
 *         bit 6: Any motor temperature critical (>70°C)
 *         bit 7: XBee control not active
 */
uint8_t getMotorTemperatureFaultCode(bool control_active) {
    uint8_t fault_code = 0;
    
    bool any_critical = false;
    
    // Check temperatures: bit i = left M(i+1) or right M(i+7)
    for (int i = 0; i < 2 * ARM_MOTOR_COUNT; i++) {
        if (!motors[i]) continue;
        float temp = motors[i]->last_result().values.motor_temperature;
        
        // Set warning bit for this motor if >60°C
        if (temp > 60.0) {
            fault_code |= (1 << localIndex(i));
        }
        
        // Check for critical temperature >70°C
        if (temp > 70.0) {
            any_critical = true;
        }
    }
    
    // Set critical bit if any motor is >70°C
    if (any_critical) {
        fault_code |= 0x40;  // bit 6
    }
    
    // Control state
    if (!control_active) {
        fault_code |= 0x80;  // bit 7
    }
    
    return fault_code;
}

//——————————————————————————————————————————————————————————————————————————————
//  Diagnostics and Monitoring
//——————————————————————————————————————————————————————————————————————————————

void checkMotorTemperature() {
  static unsigned long lastTempCheckTime = 0;
  if (millis() - lastTempCheckTime < 1000) return;  // Check every second
  lastTempCheckTime = millis();
  
  for (int i = 0; i < 14; i++) {
    if (!motors[i]) continue;
    float temp = motors[i]->last_result().values.motor_temperature;
    if (temp > 60.0) {
      Serial.print(F("[TEMP WARNING] Motor ")); Serial.print(i + 1);
      Serial.print(F(": ")); Serial.print(temp, 1); Serial.println(F("°C"));
      
      // Stop all motors if temperature is critical
      if (temp > 70.0) {
        Serial.println(F("[EMERGENCY] Temperature critical! Stopping all motors"));
        for (int j = 0; j < 14; j++) {
          if (motors[j]) motors[j]->SetStop();
        }
        displayStatus("TEMP ERROR!");
        while(1) delay(1000);
      }
    }
  }
}
