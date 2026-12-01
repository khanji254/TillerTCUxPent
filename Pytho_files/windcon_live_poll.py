#!/usr/bin/env python3
"""
WINDCON motor controller - live telemetry poller over Modbus ASCII / RS-485.

Protocol recovered by disassembling CustomModbus::readWords/writeOneWord
inside tool_gjsj.dll:

    Read  (func 0x03): : 01 03 <reg,4hex> <qty,4hex> <LRC,2hex> \r\n
    Write (func 0x06): : 01 06 <reg,4hex> <val,4hex> <LRC,2hex> \r\n

  - Modbus ASCII (not RTU): frames are plain uppercase hex text,
    start delimiter ':', end delimiter CRLF.
  - Default slave/station address is 1 (0x01).
  - LRC = (0x100 - (sum of the ASCII-decoded data bytes & 0xFF)) & 0xFF,
    i.e. the standard Modbus ASCII LRC over [station, function, data...].

Install dependency first:
    pip install pyserial

Usage:
    python3 windcon_live_poll.py /dev/ttyUSB0
    (on Windows, use the COM port name, e.g. COM5)
"""

import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = 115200
STATION = 0x01

# Registers recovered from the decrypted .Paramx table.
# (address, name, unit, scale -> value = raw * scale)
REGISTERS = [
    (0x1010, "Driver temp",      "C",    1.0),
    (0x1011, "Motor temp",       "C",    1.0),
    (0x10BC, "Speed feedback",   "rpm",  1.0),
    (0x10BE, "Current feedback", "A",    1.0),
    (0x100D, "Bus voltage",      "V",    1.0),
    (0x100E, "Battery SOC",      "%",    1.0),
    (0x1051, "Bus current",      "A",    1.0),
    (0x101C, "Road speed",       "km/h", 0.01),
]


def lrc(data_bytes: bytes) -> int:
    """Standard Modbus ASCII LRC: two's complement of the sum, low byte."""
    total = sum(data_bytes) & 0xFF
    return (0x100 - total) & 0xFF


def build_read_frame(station: int, reg_addr: int, qty: int = 1) -> bytes:
    body = bytes([station, 0x03]) + reg_addr.to_bytes(2, "big") + qty.to_bytes(2, "big")
    check = lrc(body)
    ascii_body = body.hex().upper()
    frame = ":" + ascii_body + f"{check:02X}" + "\r\n"
    return frame.encode("ascii")


def parse_read_response(resp: bytes):
    """Parse a Modbus ASCII response frame, return (register_value,) or None."""
    s = resp.decode("ascii", errors="ignore").strip()
    if not s.startswith(":"):
        return None
    hexpart = s[1:]
    try:
        raw = bytes.fromhex(hexpart)
    except ValueError:
        return None
    if len(raw) < 5:
        return None
    station, func, bytecount = raw[0], raw[1], raw[2]
    data = raw[3:3 + bytecount]
    recv_lrc = raw[3 + bytecount]
    calc = lrc(raw[:3 + bytecount])
    if calc != recv_lrc:
        print(f"  ! LRC mismatch (got {recv_lrc:02X}, expected {calc:02X}) - ignoring")
        return None
    if bytecount >= 2:
        value = int.from_bytes(data[:2], "big", signed=True)
        return value
    return None


def read_register(ser: serial.Serial, reg_addr: int, qty: int = 1):
    frame = build_read_frame(STATION, reg_addr, qty)
    ser.reset_input_buffer()
    ser.write(frame)
    time.sleep(0.05)
    resp = ser.read(64)
    if not resp:
        return None
    return parse_read_response(resp)


def main():
    ser = serial.Serial(
        port=PORT,
        baudrate=BAUD,
        bytesize=serial.SEVENBITS,   # Modbus ASCII standard is 7 data bits
        parity=serial.PARITY_EVEN,   # most common default; try PARITY_NONE if this fails
        stopbits=serial.STOPBITS_ONE,
        timeout=0.3,
    )
    print(f"Opened {PORT} @ {BAUD} baud (Modbus ASCII, station {STATION})")
    print("Press Ctrl+C to stop.\n")

    try:
        while True:
            for addr, name, unit, scale in REGISTERS:
                raw = read_register(ser, addr)
                if raw is None:
                    print(f"  {name:18s} (0x{addr:04X}): no response")
                else:
                    print(f"  {name:18s} (0x{addr:04X}): {raw * scale:.2f} {unit}")
            print("-" * 40)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
