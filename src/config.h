#ifndef CONFIG_H
#define CONFIG_H

//——————————————————————————————————————————————————————————————————————————————
//  GF3 Robot Configuration - 14 Motors, 4 CAN-FD Buses
//——————————————————————————————————————————————————————————————————————————————
// Left Arm : CAN Bus 1, Moteus ID 1-6 -> firmware index 0-5  (M1-M6)
// Right Arm: CAN Bus 2, Moteus ID 7-12 -> firmware index 6-11 (M7-M12)
//   * robot-hospital 지도(robots.yaml) 기준: 모터 번호 = CAN ID (왼팔 1-6, 오른팔 7-12).
//   * 펌웨어/GUI 안에서는 index 0-11(M1-M12)로 구분함.
// Neck (13-14): 2-axis differential joint
//——————————————————————————————————————————————————————————————————————————————

//——————————————————————————————————————————————————————————————————————————————
//  CAN-FD Bus Pin Configuration
//——————————————————————————————————————————————————————————————————————————————
// SPI (Bus 1 & 2) - Motors 1-12
static const byte SPI_SCK = 13;
static const byte SPI_SDI = 11;
static const byte SPI_SDO = 12;
static const byte BUS1_CS = 10;  // Left arm  (Moteus ID 1-6)
static const byte BUS2_CS = 9;   // Right arm (Moteus ID 7-12)

// SPI1 (Bus 3 & 4) - Motors 13-14
static const byte SPI1_SCK = 27;
static const byte SPI1_SDI = 26;
static const byte SPI1_SDO = 1;
static const byte BUS3_CS = 0;   // Motors 13-14
static const byte BUS4_CS = 2;   // Reserved (not used)

//——————————————————————————————————————————————————————————————————————————————
//  Motor ID Configuration (Moteus Controller IDs)
//——————————————————————————————————————————————————————————————————————————————
// Left Arm (Bus 1)
static const int LEFT_SHOULDER_Z = 1;      // Single axis
static const int LEFT_SHOULDER_DIFF_M1 = 2; // Differential joint motor 1
static const int LEFT_SHOULDER_DIFF_M2 = 3; // Differential joint motor 2
static const int LEFT_ELBOW_DIFF_M1 = 4;    // Differential joint motor 1
static const int LEFT_ELBOW_DIFF_M2 = 5;    // Differential joint motor 2
static const int LEFT_WRIST_X = 6;          // Single axis

// Right Arm (Bus 2) - robot-hospital 기준 Moteus ID 7-12
static const int RIGHT_SHOULDER_Z = 7;       // Single axis           (firmware M7)
static const int RIGHT_SHOULDER_DIFF_M1 = 8; // Differential motor 1  (firmware M8)
static const int RIGHT_SHOULDER_DIFF_M2 = 9; // Differential motor 2  (firmware M9)
static const int RIGHT_ELBOW_DIFF_M1 = 10;   // Differential motor 1  (firmware M10)
static const int RIGHT_ELBOW_DIFF_M2 = 11;   // Differential motor 2  (firmware M11)
static const int RIGHT_WRIST_X = 12;         // Single axis           (firmware M12)

//——————————————————————————————————————————————————————————————————————————————
//  Arm Enable (한쪽 팔만 테스트할 때 false로)
//——————————————————————————————————————————————————————————————————————————————
static const bool ENABLE_LEFT_ARM = true;    // Bus 1
static const bool ENABLE_RIGHT_ARM = true;   // Bus 2
static const int ARM_MOTOR_COUNT = 6;        // motors per arm
static const int RIGHT_ARM_BASE = 6;         // firmware index of right arm M7

// Neck (Bus 3)
static const int NECK_DIFF_M1 = 13;         // Differential joint motor 1
static const int NECK_DIFF_M2 = 14;         // Differential joint motor 2

//——————————————————————————————————————————————————————————————————————————————
//  Motor Direction Configuration
//——————————————————————————————————————————————————————————————————————————————
static const double MOTOR_DIRECTION[14] = {
  1.0,  // Motor 1 - Left Shoulder Z
  1.0,  // Motor 2 - Left Shoulder Diff M1
  1.0,  // Motor 3 - Left Shoulder Diff M2
  1.0,  // Motor 4 - Left Elbow Diff M1
  1.0,  // Motor 5 - Left Elbow Diff M2
  1.0,  // Motor 6 - Left Wrist X
  1.0,  // Motor 7 - Right Shoulder Z
  1.0,  // Motor 8 - Right Shoulder Diff M1
  1.0,  // Motor 9 - Right Shoulder Diff M2
  1.0,  // Motor 10 - Right Elbow Diff M1
  1.0,  // Motor 11 - Right Elbow Diff M2
  1.0,  // Motor 12 - Right Wrist X
  1.0,  // Motor 13 - Neck Diff M1
  1.0   // Motor 14 - Neck Diff M2
};

//——————————————————————————————————————————————————————————————————————————————
//  OLED Display Configuration - Using Wire1 I2C bus
//——————————————————————————————————————————————————————————————————————————————
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C

//——————————————————————————————————————————————————————————————————————————————
//  Robot Configuration
//——————————————————————————————————————————————————————————————————————————————
static const uint8_t ROBOT_ID = 1;

//——————————————————————————————————————————————————————————————————————————————
//  Differential Joint System Configuration
//——————————————————————————————————————————————————————————————————————————————
// Differential joints:
// - Left Shoulder: Motors 2,3 (M2 encoder→X, M3 encoder→Y)
// - Left Elbow: Motors 4,5 (M4 encoder→X, M5 encoder→Y)
// - Right Shoulder: Motors 8,9 (M8 encoder→X, M9 encoder→Y)
// - Right Elbow: Motors 10,11 (M10 encoder→X, M11 encoder→Y)
// - Neck: Motors 13,14 (M13 encoder→X, M14 encoder→Y)
//
// Kinematics:
//   Inverse: M1 = Axis1 + Axis2,  M2 = Axis1 - Axis2
//   Forward: Axis1 = (M1 + M2)/2,  Axis2 = (M1 - M2)/2

//——————————————————————————————————————————————————————————————————————————————
//  Control Parameters
//——————————————————————————————————————————————————————————————————————————————
static const double TOLERANCE = 0.02;
static const double MAX_VELOCITY = 1.5;
static const double SLOW_ZONE = 0.10;
static const double BRAKE_ZONE = 0.06;
static const unsigned long LOOP_PERIOD_MS = 10;
static const unsigned long TIMEOUT_MS = 30000;

//——————————————————————————————————————————————————————————————————————————————
//  Debug Output Control
//——————————————————————————————————————————————————————————————————————————————
static const bool DEBUG_SERIAL = false;

#endif
