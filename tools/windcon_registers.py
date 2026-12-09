"""
WINDCON motor controller register map (firmware VerApp 0x4102) — full 0x1000..0x10CA table.

Sources:
  - Physical controller dump (datalog_raw.csv, VerApp=0x4102, VerHardware=0x0203)
  - RS-485 unit test REG_* table & 0x1015 IoInputStatus bitfield decoding
  - WINDCON Servo Assistant 0x4102 parameter definitions

type:
  u16  = unsigned 16-bit integer
  s16  = signed 16-bit integer
  u32  = unsigned 32-bit integer (2 words, big-endian word order)
  s32  = signed 32-bit integer (2 words, big-endian word order)
  q13  = signed Q13 fixed-point (/ 8192.0)
  bool = boolean (0 or 1)

access:
  r            = read-only
  rw           = read/write (safe tunable parameter)
  rw_protected = read/write in hardware, DO NOT EDIT (factory calibration / scaling constant)
  wo           = write-only command trigger (0x1004 SaveParams)
"""

REGISTERS = [
    # addr,   name,                  type,   scale,  unit,    access
    (0x1000, "VerApp",               "u16",  1,      "",      "r"),
    (0x1001, "VerMotor",             "u16",  1,      "",      "r"),
    (0x1002, "VerHardware",          "u16",  1,      "",      "r"),
    (0x1003, "VerSoftware",          "u16",  1,      "",      "r"),
    (0x1004, "SaveParams",           "u16",  1,      "",      "wo"),
    (0x1005, "BaseCurrent",          "u16",  0.1,    "A",     "rw_protected"),
    (0x1006, "BaseSpeed",            "u16",  1,      "rpm",   "rw_protected"),
    (0x1007, "WorkMode",             "u16",  1,      "",      "rw_protected"),
    (0x1008, "RunMode",              "u16",  1,      "",      "rw_protected"),
    (0x1009, "SpeedRef_PU",          "q13",  1,      "pu",    "rw"),
    (0x100A, "SpeedFdb_PU",          "q13",  1,      "pu",    "r"),
    (0x100B, "CurrentRef_PU",        "q13",  1,      "pu",    "rw"),
    (0x100C, "CurrentFdb_PU",        "q13",  1,      "pu",    "r"),
    (0x100D, "BusVoltage",           "u16",  0.1,    "V",     "r"),
    (0x100E, "BatterySOC",           "u16",  1,      "%",     "r"),
    (0x1010, "ControllerTemp",       "s16",  1,      "C",     "r"),
    (0x1011, "MotorTemp",            "s16",  1,      "C",     "r"),
    (0x1012, "ThrottleVolt",         "s16",  1,      "mV",    "r"),
    (0x1013, "FaultCode",            "u16",  1,      "",      "r"),
    (0x1014, "WorkStatus",           "u16",  1,      "",      "r"),
    (0x1015, "IoInputStatus",        "u16",  1,      "",      "r"),
    (0x1016, "IoOutputStatus",       "u16",  1,      "",      "r"),
    (0x1017, "BrakeVolt",            "s16",  1,      "mV",    "r"),
    (0x1018, "PositionFdb",          "s32",  1,      "pulses","r"),
    (0x101A, "PositionRef",          "s32",  1,      "pulses","r"),
    (0x101C, "RoadSpeed",            "u16",  0.01,   "km/h",  "r"),
    (0x101D, "Odometer",             "u16",  0.1,    "km",    "r"),
    (0x101E, "ResolverPhase",        "u16",  1,      "",      "r"),
    (0x101F, "ResolverPolepairs",    "u16",  1,      "",      "rw_protected"),
    (0x1020, "AngleOffset",          "s16",  0.1,    "deg",   "rw_protected"),
    (0x1021, "MotorPolepairs",       "u16",  1,      "",      "rw_protected"),
    (0x1022, "MotorRatePower",       "u16",  0.1,    "kW",    "rw"),
    (0x1023, "MotorRateVolt",        "u16",  0.1,    "V",     "rw_protected"),
    (0x1024, "MotorRatedCurrent",    "u16",  0.1,    "A",     "rw"),
    (0x1025, "MotorRatedSpeed",      "u16",  1,      "rpm",   "rw"),
    (0x1026, "ResolverKp",           "u16",  1,      "",      "rw_protected"),
    (0x1027, "ResolverKi",           "u16",  1,      "",      "rw_protected"),
    (0x1028, "EncoderFilterDepth",   "u16",  1,      "",      "rw"),
    (0x1029, "ReverseDir",           "bool", 1,      "",      "r"),
    (0x102A, "ExchangePhaseLine",    "bool", 1,      "",      "rw_protected"),
    (0x102B, "StatorInductance",     "u16",  1,      "uH",    "rw"),
    (0x102C, "ExcitingVoltRatio",    "u16",  1,      "%",     "rw_protected"),
    (0x102D, "ResolverErrFilt",      "u16",  1,      "",      "rw"),
    (0x102E, "GearRatio",            "q13",  1,      "",      "rw"),
    (0x102F, "TireDiameter",         "u16",  1,      "cm",    "rw"),
    (0x1030, "SpeedPulseGain",       "q13",  1,      "",      "rw"),
    (0x1031, "CANSpeedGain",         "q13",  1,      "",      "rw"),
    (0x1033, "CANProtocol",          "u16",  1,      "",      "rw"),
    (0x1034, "CompensateTemp",       "s16",  0.01,   "pm/C",  "rw"),
    (0x1035, "En12VAccPowerSupply",  "bool", 1,      "",      "rw_protected"),
    (0x1036, "UseAccSwitchSig",      "bool", 1,      "",      "rw"),
    (0x1037, "AccAlarmVolt",         "s16",  1,      "mV",    "rw"),
    (0x1038, "AccMaxVolt",           "s16",  1,      "mV",    "rw"),
    (0x1039, "AccMinVolt",           "s16",  1,      "mV",    "rw"),
    (0x103D, "BatteryRatedVolt",     "u16",  0.1,    "V",     "rw"),
    (0x103E, "BatteryRatedCap",      "u16",  1,      "Ah",    "rw"),
    (0x103F, "BattLowProtectVolt",   "u16",  0.1,    "V",     "rw"),
    (0x1040, "EnableSoftBattLow",    "bool", 1,      "",      "rw"),
    (0x1041, "SoftBattLowVolt",      "u16",  0.1,    "V",     "rw"),
    (0x1043, "BattHighProtectVolt",  "u16",  0.1,    "V",     "rw"),
    (0x1044, "BusVoltageGain",       "q13",  1,      "",      "rw"),
    (0x1048, "PhaseIU",              "s16",  0.1,    "A",     "r"),
    (0x1049, "IUGain",               "q13",  1,      "",      "rw_protected"),
    (0x104A, "IUOffset",             "s16",  1,      "mA",    "rw_protected"),
    (0x104B, "PhaseIV",              "s16",  0.1,    "A",     "r"),
    (0x104C, "IVGain",               "q13",  1,      "",      "rw_protected"),
    (0x104D, "IVOffset",             "s16",  1,      "mA",    "rw_protected"),
    (0x104E, "PhaseIW",              "s16",  0.1,    "A",     "r"),
    (0x104F, "IWGain",               "q13",  1,      "",      "rw_protected"),
    (0x1050, "IWOffset",             "s16",  1,      "mA",    "rw_protected"),
    (0x1051, "BusCurrent",           "s16",  0.1,    "A",     "r"),
    (0x1052, "BusCurrentGain",       "q13",  1,      "",      "rw_protected"),
    (0x1053, "BusCurrentZeroBias",   "s16",  1,      "mA",    "rw_protected"),
    (0x1056, "OverheatMinCurrent",   "u16",  0.1,    "A",     "rw"),
    (0x1057, "DriverOverheatTemp",   "s16",  1,      "C",     "rw"),
    (0x1058, "DriverShutdownTemp",   "s16",  1,      "C",     "rw"),
    (0x1059, "DriverOverheatHyst",   "s16",  1,      "C",     "rw"),
    (0x105A, "MotorOverheatTemp",    "s16",  1,      "C",     "rw"),
    (0x105B, "MotorShutdownTemp",    "s16",  1,      "C",     "rw"),
    (0x105C, "MotorOverheatHyst",    "s16",  1,      "C",     "rw"),
    (0x105D, "EnableOverheatLimit",  "bool", 1,      "",      "rw"),
    (0x105E, "OverheatSpdLimit",     "u16",  0.1,    "%",     "rw"),
    (0x105F, "DriverPWMFreq",        "u16",  1,      "kHz",   "rw_protected"),
    (0x1060, "DriverMaxOutputCurr",  "u16",  0.1,    "A",     "rw_protected"),
    (0x1061, "CurrentKp",            "u16",  1,      "",      "rw_protected"),
    (0x1062, "CurrentKi",            "u16",  1,      "",      "rw_protected"),
    (0x1063, "TestCurrentFreq",      "u16",  0.1,    "Hz",    "rw_protected"),
    (0x1064, "AccCurrentFilterCoef", "u16",  1,      "",      "rw"),
    (0x1065, "MotorCompCurrent",     "u16",  0.1,    "A",     "rw"),
    (0x1066, "MaxWeakMagCurr72V",    "u16",  0.1,    "A",     "rw"),
    (0x1067, "WeakMagKp",            "u16",  1,      "",      "rw_protected"),
    (0x1068, "WeakMagKi",            "u16",  1,      "",      "rw_protected"),
    (0x1069, "OverloadTime",         "u16",  1,      "s",     "rw"),
    (0x106A, "CurrentRefMode",       "u16",  1,      "",      "rw"),
    (0x106B, "CurrentRefFiltCoef",   "u16",  1,      "",      "rw"),
    (0x106C, "SlopeKp",              "u16",  1,      "",      "rw"),
    (0x106D, "SlopeKi",              "u16",  1,      "",      "rw"),
    (0x106E, "SpeedKp",              "u16",  1,      "",      "rw"),
    (0x106F, "SpeedKi",              "u16",  1,      "",      "rw"),
    (0x1070, "SpeedKp0",             "u16",  1,      "",      "rw"),
    (0x1071, "SpeedRefFilterDepth",  "u16",  1,      "",      "rw"),
    (0x1072, "SpeedFdbFilterDepth",  "u16",  1,      "",      "rw"),
    (0x1073, "CompensationSpeed",    "u16",  1,      "rpm",   "rw"),
    (0x1074, "ResetHoldSpeed",       "bool", 1,      "",      "rw"),
    (0x1076, "SpeedRefMode",         "u16",  1,      "",      "rw_protected"),
    (0x1077, "EnSlopeSpeedLmt",      "bool", 1,      "",      "rw"),
    (0x1078, "SlopeLimitSpeed",      "u16",  1,      "rpm",   "rw"),
    (0x1079, "AccTime",              "u16",  0.1,    "ms",    "rw"),
    (0x107A, "EcoModeMaxAcc",        "u16",  1,      "rpm/s", "rw"),
    (0x107B, "EcoModeMinAcc",        "u16",  1,      "rpm/s", "rw"),
    (0x107C, "EcoModeDEC",           "u16",  1,      "rpm/s", "rw"),
    (0x107D, "EcoModeAccTime",       "u16",  1,      "ms",    "rw"),
    (0x107E, "SportModeMaxAcc",      "u16",  1,      "rpm/s", "rw"),
    (0x107F, "SportModeMinAcc",      "u16",  1,      "rpm/s", "rw"),
    (0x1080, "SportModeDEC",         "u16",  1,      "rpm/s", "rw"),
    (0x1081, "BrakeDEC",             "u16",  1,      "rpm/s", "rw"),
    (0x1082, "EcoAccTime2",          "u16",  1,      "ms",    "rw"),
    (0x1083, "IsDefaultEcoMode",     "bool", 1,      "",      "rw"),
    (0x1084, "ModeShiftMaxSpd",      "u16",  1,      "rpm",   "rw"),
    (0x1085, "ReverseMaxSpeed",      "u16",  1,      "rpm",   "rw"),
    (0x1086, "EnableRampAlarm",      "bool", 1,      "",      "rw"),
    (0x1087, "RampHoldTime",         "u16",  1,      "s",     "rw"),
    (0x1088, "RampAlarmSpeed",       "u16",  1,      "rpm",   "rw"),
    (0x1089, "FirstGearSpeed",       "u16",  1,      "rpm",   "rw"),
    (0x108A, "SecondGearSpeed",      "u16",  1,      "rpm",   "rw"),
    (0x1090, "MaxWeakMagCurr60V",    "u16",  0.1,    "A",     "rw"),
    (0x1091, "ThirdGearSpeed60V",    "u16",  1,      "rpm",   "rw"),
    (0x1092, "ThirdGearSpeed72V",    "u16",  1,      "rpm",   "rw"),
    (0x1093, "MotorMaxCurrent",      "u16",  0.1,    "A",     "rw"),
    (0x1094, "MotorRatedCurrEnv",    "u16",  0.1,    "A",     "rw"),
    (0x1095, "MotorMinCurrEnv",      "u16",  0.1,    "A",     "rw"),
    (0x1096, "EcoModeBusCurrent",    "u16",  0.1,    "A",     "rw"),
    (0x1097, "SportModeBusCurrent",  "u16",  0.1,    "A",     "rw"),
    (0x109A, "EnableReleaseBrake",   "bool", 1,      "",      "rw"),
    (0x109B, "BrakeCurrent",         "u16",  0.1,    "A",     "rw"),
    (0x109C, "RelCurrDownTime",      "u16",  0.1,    "ms",    "rw"),
    (0x109D, "MaxRecycleCurr",       "u16",  0.1,    "A",     "rw"),
    (0x109E, "RecycleRatedCurr",     "u16",  0.1,    "A",     "rw"),
    (0x109F, "RecycleMinCurr",       "u16",  0.1,    "A",     "rw"),
    (0x10A0, "MaxRecycleVolt",       "u16",  0.1,    "V",     "rw"),
    (0x10A1, "RelCurrentMin",        "u16",  0.1,    "A",     "rw"),
    (0x10A2, "RecycleEnterSpeed",    "u16",  1,      "rpm",   "rw"),
    (0x10A3, "RecycleExitSpeed",     "u16",  1,      "rpm",   "rw"),
    (0x10A6, "RotorType",            "u16",  1,      "",      "rw_protected"),
    (0x10A7, "EnableVibSup",         "bool", 1,      "",      "rw"),
    (0x10A8, "VibSupQ",              "u16",  0.1,    "",      "rw"),
    (0x10A9, "VibSupFreq",           "u16",  1,      "Hz",    "rw"),
    (0x10BA, "NodeAddr",             "u16",  1,      "",      "rw_protected"),
    (0x10BB, "COMBaudrate",          "u16",  1,      "",      "rw_protected"),
    (0x10BC, "SpeedFeedback",        "s16",  1,      "rpm",   "r"),
    (0x10BD, "SpeedRef",             "s16",  1,      "rpm",   "rw"),
    (0x10BE, "CurrentFeedback",      "s16",  0.1,    "A",     "r"),
    (0x10BF, "CurrentRef",           "s16",  0.1,    "A",     "rw"),
    (0x10C2, "FirmwareDate",         "u32",  1,      "",      "r"),
    (0x10CA, "CheckSum",             "u16",  1,      "",      "r"),
]

KNOWN_ADDRS = set()
for _a, _n, _t, _s, _u, _x in REGISTERS:
    KNOWN_ADDRS.add(_a)
    if _t in ("s32", "u32"):
        KNOWN_ADDRS.add(_a + 1)

WORK_STATUS = {0x0005: "DISABLED", 0x0007: "READY", 0x0003: "DRIVING"}


def decode_value(rtype, scale, words):
    """words: list of raw u16 (1 or 2). Returns a decoded int or float."""
    w = words[0]
    if rtype == "u16":
        return w * scale
    if rtype == "bool":
        return int(w != 0)
    if rtype == "s16":
        return (w - 0x10000 if w & 0x8000 else w) * scale
    if rtype == "q13":
        return (w - 0x10000 if w & 0x8000 else w) / 8192.0
    if rtype == "u32":
        return ((words[0] << 16) | words[1]) * scale
    if rtype == "s32":
        v = (words[0] << 16) | words[1]
        return (v - (1 << 32) if v & 0x80000000 else v) * scale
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
