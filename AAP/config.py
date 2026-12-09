"""
-- AAP by Barth with SO-100 arm by LEROBOT --

GitHub repestory : https://github.com/Barth1777/AAP-control

update : 09/05/2025, 07/12/2026

Calibration, home position, motor protections, PID, gripper settings and digital twin offsets.
Protection temperatures are in C and voltages in V. Current, residual torque,
overload and delay protection values are raw register values; the mask enables protection bits.

"""
MOTOR_LIMITS = {
    1: {'min': 818,  'max': 3521, 'center': 2134, 'modulo': 4096},
    2: {'min': 1030, 'max': 3365, 'center': 2198, 'modulo': 4096},
    3: {'min': 800,  'max': 3050, 'center': 1998, 'modulo': 4096},
    4: {'min': 970,  'max': 3385, 'center': 2240, 'modulo': 4096},
    5: {'min': 4095, 'max': 0,   'center': 2128, 'modulo': 4096},
    6: {'min': 3045, 'max': 1630, 'center': 1737, 'modulo': 4096},
}

HOME_POSITION = {
    1: 2184,
    2: 1090,
    3: 3025,
    4: 2989,
    5: 1066,
    6: 1667,
}

MOTOR_PROTECTIONS = {
    "max_temperature": 70,
    "max_voltage": 8.0,
    "min_voltage": 5.0,
    "max_current": 308,
    "residual_torque": 20,
    "overload_delay": 200,
    "overload_threshold": 80,
    "overcurrent_delay": 200,
    "protection_mask": 0x2D
}

MOTOR_PID = {1: {'p': 8, 'd': 32, 'i': 0, 'deadband_positive': 1, 'deadband_negative': 1},
 2: {'p': 8, 'd': 32, 'i': 0, 'deadband_positive': 1, 'deadband_negative': 1},
 3: {'p': 8, 'd': 32, 'i': 0, 'deadband_positive': 1, 'deadband_negative': 1},
 4: {'p': 8, 'd': 32, 'i': 0, 'deadband_positive': 1, 'deadband_negative': 1},
 5: {'p': 8, 'd': 32, 'i': 0, 'deadband_positive': 1, 'deadband_negative': 1},
 6: {'p': 8, 'd': 32, 'i': 0, 'deadband_positive': 1, 'deadband_negative': 1}}

GRIPPER_CONFIG = {
    "motor_id": 6,
    "closing_direction": -1,
    "target_load": 20.0,
    "torque_limit": 100,
    "max_load": 40,
    "max_current": 0.6,
    "max_temperature": 60,
    "closing_step": 5,
    "frequency": 10,
    "timeout": 15.0,
    "contact_samples": 3,
}

TWIN_OFFSETS = [2164, 3245, 977, 2190, 1080, 1743]

TWIN_DIRECTIONS = [-1, 1, 1, 1, 1, 1]
