"""
WINDCON controller register map (firmware VerApp 0x4102) - names, types, scaling.

Source: the REG_* table of the RS-485 unit test (git history, branch rs485-unit-test) plus the bit
decoding of 0x1015 IoInputStatus recovered from WINDCON Servo Assistant (ui_4100000000000000.dll).
Only ~47 registers are documented here; the logger stores EVERY readable address in 0x1000..0x11FF raw,
so undocumented ones still appear in datalog_raw.csv and can be added to REGISTERS later.

type: u16 | s16 | q13 (signed per-unit, /8192) | s32 (2 words, high word first) | bool
scale: multiplier applied to the integer value
"""

REGISTERS = [
    # addr,   name,               type,  scale, unit,   access
    (0x1000, "VerApp",            "u16", 1,     "",      "r"),
    (0x1001, "VerMotor",          "u16", 1,     "",      "r"),
    (0x1002, "VerHardware",       "u16", 1,     "",      "r"),
    (0x1003, "VerSoftware",       "u16", 1,     "",      "r"),
    (0x1004, "SaveParams",        "u16", 1,     "",      "wo (never written)"),
    (0x1005, "BaseCurrent",       "u16", 0.1,   "A",     "rw"),
    (0x1006, "BaseSpeed",         "u16", 1,     "rpm",   "rw"),
    (0x1007, "WorkMode",          "u16", 1,     "",      "rw"),
    (0x1008, "RunMode",           "u16", 1,     "",      "rw"),
    (0x1009, "SpeedRef_PU",       "q13", 1,     "pu",    "rw"),
    (0x100A, "SpeedFdb_PU",       "q13", 1,     "pu",    "r"),
    (0x100B, "CurrentRef_PU",     "q13", 1,     "pu",    "rw"),
    (0x100C, "CurrentFdb_PU",     "q13", 1,     "pu",    "r"),
    (0x100D, "BusVoltage",        "u16", 0.1,   "V",     "r"),
    (0x100E, "BatterySOC",        "u16", 1,     "%",     "r"),
    (0x1010, "ControllerTemp",    "s16", 1,     "C",     "r"),
    (0x1011, "MotorTemp",         "s16", 1,     "C",     "r"),
    (0x1012, "ThrottleVolt",      "s16", 1,     "mV",    "r"),
    (0x1013, "FaultCode",         "u16", 1,     "",      "r"),
    (0x1014, "WorkStatus",        "u16", 1,     "",      "r"),
    (0x1015, "IoInputStatus",     "u16", 1,     "",      "r"),
    (0x1016, "IoOutputStatus",    "u16", 1,     "",      "r"),
    (0x1017, "BrakeVolt",         "s16", 1,     "mV",    "r"),
    (0x1018, "PositionFdb",       "s32", 1,     "pulses", "r"),
    (0x101C, "RoadSpeed",         "u16", 0.01,  "km/h",  "r"),
    (0x101D, "Odometer",          "u16", 0.1,   "km",    "r"),
    (0x1025, "MotorRatedSpeed",   "u16", 1,     "rpm",   "rw"),
    (0x1029, "ReverseDir",        "bool", 1,    "",      "r"),
    (0x1033, "CANProtocol",       "u16", 1,     "",      "rw"),
    (0x1036, "UseAccSwitchSig",   "bool", 1,    "",      "rw"),
    (0x1037, "AccAlarmVolt",      "s16", 1,     "mV",    "rw"),
    (0x1038, "AccMaxVolt",        "s16", 1,     "mV",    "rw"),
    (0x1039, "AccMinVolt",        "s16", 1,     "mV",    "rw"),
    (0x1048, "PhaseIU",           "s16", 0.1,   "A",     "r"),
    (0x104B, "PhaseIV",           "s16", 0.1,   "A",     "r"),
    (0x104E, "PhaseIW",           "s16", 0.1,   "A",     "r"),
    (0x1051, "BusCurrent",        "s16", 0.1,   "A",     "r"),
    (0x106A, "CurrentRefMode",    "u16", 1,     "",      "rw"),
    (0x1074, "ResetHoldSpeed",    "bool", 1,    "",      "rw"),
    (0x1076, "SpeedRefMode",      "u16", 1,     "",      "rw"),
    (0x1089, "FirstGearSpeed",    "u16", 1,     "rpm",   "rw"),
    (0x108A, "SecondGearSpeed",   "u16", 1,     "rpm",   "rw"),
    (0x1092, "ThirdGearSpeed72V", "u16", 1,     "rpm",   "rw"),
    (0x10BC, "SpeedFeedback",     "s16", 1,     "rpm",   "r"),
    (0x10BD, "SpeedRef",          "s16", 1,     "rpm",   "rw"),
    (0x10BE, "CurrentFeedback",   "s16", 0.1,   "A",     "r"),
    (0x10BF, "CurrentRef",        "s16", 0.1,   "A",     "rw"),
]

WORK_STATUS = {0x0005: "DISABLED", 0x0007: "READY", 0x0003: "DRIVING"}


def decode_value(rtype, scale, words):
    """words: list of raw u16 (1 or 2). Returns a number."""
    w = words[0]
    if rtype == "u16":
        return w * scale
    if rtype == "bool":
        return int(w != 0)
    if rtype == "s16":
        return (w - 0x10000 if w & 0x8000 else w) * scale
    if rtype == "q13":
        return (w - 0x10000 if w & 0x8000 else w) / 8192.0
    if rtype == "s32":
        v = (words[0] << 16) | words[1]
        return v - (1 << 32) if v & 0x80000000 else v
    raise ValueError(rtype)


def decode_io_input(io):
    """0x1015 IoInputStatus, as shown by WINDCON Servo Assistant (bits per setIOStatus/setInStatus)."""
    park = bool(io & 0x0300)
    fwd = bool(io & 0x0010)
    rev = bool(io & 0x0008)
    return {
        "Locked": int(bool(io & 0x0800)),
        "ParkBtn": int(park),
        "Neutral": int((not park) and fwd == rev),
        "Forward": int(fwd),
        "Reverse": int(rev),
        "BrakeSwitch": int(bool(io & 0x0004)),
        "GearBits": (io >> 5) & 0x3,
        "Cruise": int(bool(io & 0x0400)),
    }
