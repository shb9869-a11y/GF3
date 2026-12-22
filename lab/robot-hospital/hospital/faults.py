"""moteus fault codes (register 0x00f) with plain-language explanations + studio notes.

Source: https://mjbots.github.io/moteus/protocol/registers/#0x00f-fault-code
"""

FAULTS = {
    32: ("calibration failed", "The encoder could not read the magnet during calibration. Check whether the magnet mount has lifted (2025-10 Media City Aha id2 case)."),
    33: ("motor driver fault", "Usually a voltage drop — the supply cannot keep up with the current demand. Check battery level, power cable and DC-DC. "
         "Note: the 2026-01 Slack note '33 = slip exceeded' disagrees with the official docs."),
    34: ("over voltage", "Bus voltage above servo.max_voltage. May be regenerative voltage during hard braking."),
    35: ("encoder fault", "Encoder readings do not match a magnet being present. Check encoder wiring and magnet."),
    36: ("motor not configured", "The motor has not been calibrated. Calibrate with hospital setup."),
    37: ("PWM cycle overrun", "Internal firmware error. Check the firmware version."),
    38: ("over temperature", "Driver (FET) temperature above servo.fault_temperature. Check load, PID and ventilation. "
         "Note: before firmware v1.2.0 motor over-temperature was also reported as 38, so on old firmware such as 268 also check the motor thermistor."),
    39: ("start outside limit", "Position control started outside servopos.position_min/max."),
    40: ("under voltage", "Voltage too low. Check the battery charge."),
    41: ("config changed while running", "A setting that requires stopping was changed while running. Stop and command again."),
    42: ("theta invalid", "The commutation encoder is not valid. On C1 boards check that aux2 UART is off (aux2.uart.mode 0)."),
    43: ("position invalid", "The output encoder is not valid. Check the external encoder (aux2) connection."),
    44: ("driver enable failed", "Cannot enable the MOSFET gate driver. Check the hardware."),
    45: ("stop position deprecated", "Old-style stop position used together with velocity/accel limits."),
    46: ("timing violation", "Internal timing constraint violated."),
    47: ("BEMF feedforward without accel limit", "Check servo.bemf_feedforward_override."),
    48: ("invalid limits", "position_min/max outside the valid range."),
    49: ("position error exceeded", "servo.fault_position_error exceeded. Check for mechanical binding or the PID."),
    50: ("velocity error exceeded", "servo.fault_velocity_error exceeded."),
    51: ("FET junction over temperature", "The junction temperature estimator added in v1.2.0 exceeded its limit "
         "(servo.fet_junction_fault_temperature). While limiting it shows limit code 106. "
         "For about 1 minute after power-on the estimate is not settled and peak current is limited — "
         "if the motor must move immediately, servo.fet_junction_hot_start can be set to false (a team decision)."),
    52: ("motor over temperature", "servo.motor_fault_temperature exceeded. If the thermistor reading looks wrong, check servo.motor_thermistor_ohm=47000. "
         "Used from v1.2.0 (reported as 38 before that)."),
}

MODES = {
    0: "stopped", 1: "fault", 2: "enabling", 3: "calibrating", 4: "calib. complete", 5: "PWM", 6: "voltage", 7: "voltage FOC",
    8: "voltage DQ", 9: "current", 10: "position", 11: "timeout", 12: "zero velocity", 13: "stay within",
    14: "measure inductance", 15: "brake",
}


def describe(code: int) -> str:
    if not code:
        return "none"
    name, hint = FAULTS.get(code, ("unknown fault", "check the docs for this firmware version"))
    return f"{code} {name} — {hint}"
