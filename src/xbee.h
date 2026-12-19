#ifndef XBEE_H
#define XBEE_H

#include <Arduino.h>

// XBee configuration
#define XBEE_BAUD 115200

// XBee state for continuous control
// Uses differential joint control:
// - axis1_byte (0-255) -> Axis1 position (-90° to +90°)
// - axis2_byte (0-255) -> Axis2 position (-90° to +90°)
// - Motors controlled via differential kinematics: M1 = A1+A2, M2 = A1-A2
extern bool xbeeControlActive;
extern float xbeeTargetM1;  // Motor 1 target (calculated from Axis1+Axis2)
extern float xbeeTargetM2;  // Motor 2 target (calculated from Axis1-Axis2)

// M1 encoder calibration and cached values
extern float cachedM1Abs;         // M1 absolute position (raw)
extern float cachedM1Current;     // M1 current position (-0.25~0.25 coordinate)
extern float cachedM1Temp;        // M1 temperature

// M6 encoder calibration and cached values
extern float cachedM6Abs;         // M6 absolute position (raw)
extern float cachedM6Current;     // M6 current position (0~0.5 coordinate)
extern float cachedM6Temp;        // M6 temperature

// M4, M5 Differential Joint - Left Elbow (Axis1, Axis2)
extern float cachedM4M5_Axis1;    // Calculated Axis1 from M4, M5
extern float cachedM4M5_Axis2;    // Calculated Axis2 from M4, M5
extern float cachedM4M5_Axis1_Target;  // Target Axis1
extern float cachedM4M5_Axis2_Target;  // Target Axis2

// M2, M3 Differential Joint - Left Shoulder (AxisX, AxisY)
extern float cachedM2M3_AxisX;         // Calculated AxisX from M2, M3
extern float cachedM2M3_AxisY;         // Calculated AxisY from M2, M3
extern float cachedM2M3_AxisX_Target;  // Target AxisX
extern float cachedM2M3_AxisY_Target;  // Target AxisY

// Right Arm cached values (M7-M12)
extern float cachedM7Abs, cachedM7Current, cachedM7Temp;
extern float cachedM12Abs, cachedM12Current, cachedM12Temp;
extern float cachedM8M9_AxisX, cachedM8M9_AxisY, cachedM8M9_AxisX_Target, cachedM8M9_AxisY_Target;
extern float cachedM10M11_Axis1, cachedM10M11_Axis2, cachedM10M11_Axis1_Target, cachedM10M11_Axis2_Target;

// XBee raw data values for display
extern uint8_t xbeeRawM1;
extern uint8_t xbeeRawShoulderX;
extern uint8_t xbeeRawShoulderY;
extern uint8_t xbeeRawElbowVel;
extern uint8_t xbeeRawM6;

// XBee communication functions
void initXBee();
void updateXBee();  // Parse incoming XBee packets
void updateXBeeControl();  // Call from main loop to send continuous motor commands
void sendMotorStatusToPD();  // Send motor status to Pure Data
bool parseXBeeCommand(String command);

#endif
