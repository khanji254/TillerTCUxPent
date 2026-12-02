#!/usr/bin/env python3
"""
Extract the WINDCON raw data log from the TCU flash and convert it to CSV.

  python tools/extract_datalog.py --port COM5                 # read flash + write datalog.csv
  python tools/extract_datalog.py --port COM5 --erase         # ... then wipe the log partition
  python tools/extract_datalog.py --from-bin datalog.bin      # convert an existing dump
  python tools/extract_datalog.py --selftest                  # parser self test (no hardware)

Needs: pip install esptool   (or point --esptool at PlatformIO's esptool.py)

CSV: one row per 200 ms sample, values are the RAW unsigned 16-bit register words (decimal).
Cells are empty when that block of registers could not be read in that cycle.
Time: utc_time is reconstructed from {epoch, uptime} anchors logged by the firmware
(GPS preferred, else network time) as  epoch = anchor.epoch + (sample.uptime - anchor.uptime),
using the anchor nearest in time within the same boot. No anchor in a boot -> utc_time is empty
and only uptime_s (seconds since that boot) is valid.
"""
import argparse
import csv
import datetime as dt
import glob
import os
import struct
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# Set to True (or pass --erase on CLI) to wipe the TCU datalog partition after extraction.
# When False, stored flash data is preserved on the TCU.
ERASE_AFTER_EXTRACT = False

SECTOR = 4096
SEC_MAGIC = 0x474C4457
SEC_XOR = 0xC3A55A3C
REC_MAGIC = 0xA55A
BITMAP_BYTES = 16

REC_BOOT, REC_TIME, REC_LAYOUT, REC_SAMPLE, REC_NOTE = 1, 2, 3, 4, 5
SRC_NAME = {0: "NONE", 1: "GPS", 2: "NET", 3: "NET"}
RESET_NAME = {0: "unknown", 1: "poweron", 2: "ext", 3: "sw", 4: "panic", 5: "int_wdt", 6: "task_wdt",
              7: "wdt", 8: "deepsleep", 9: "brownout", 10: "sdio", 11: "usb", 12: "jtag"}


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def default_partition(partitions_csv):
    off, size = 0x110000, 0xEF0000
    if partitions_csv and os.path.exists(partitions_csv):
        for line in open(partitions_csv):
            line = line.split("#")[0].strip()
            parts = [p.strip() for p in line.split(",")]
            if len(parts) >= 5 and parts[0] == "datalog":
                off, size = int(parts[3], 0), int(parts[4], 0)
    return off, size


def find_esptool(user_path):
    if user_path:
        return [sys.executable, user_path] if user_path.endswith(".py") else [user_path]
    try:
        import esptool  # noqa: F401
        return [sys.executable, "-m", "esptool"]
    except ImportError:
        pass
    for root in (os.environ.get("PLATFORMIO_CORE_DIR"), r"C:\pio", os.path.expanduser("~/.platformio")):
        if not root:
            continue
        esptool_py = os.path.join(root, "packages", "tool-esptoolpy", "esptool.py")
        if os.path.exists(esptool_py):
            pio_py = os.path.join(root, "penv", "Scripts", "python.exe")
            if not os.path.exists(pio_py):
                pio_py = os.path.join(root, "penv", "bin", "python")
            return [pio_py if os.path.exists(pio_py) else sys.executable, esptool_py]
    sys.exit("esptool not found: pip install esptool, or pass --esptool <path to esptool.py>")


# ----------------------------------------------------------------- parsing

def iter_sectors(blob):
    secs = []
    for i in range(len(blob) // SECTOR):
        base = i * SECTOR
        magic, seq, boot, check = struct.unpack_from("<IIII", blob, base)
        if magic == SEC_MAGIC and check == (magic ^ seq ^ boot ^ SEC_XOR) & 0xFFFFFFFF:
            secs.append((seq, boot, i))
    secs.sort()
    return secs


def iter_records(blob, sector_index):
    base = sector_index * SECTOR
    off = 16
    while off + 8 <= SECTOR:
        magic, rtype, _flags, length, crc = struct.unpack_from("<HBBHH", blob, base + off)
        if magic == 0xFFFF:
            return  # erased: end of sector
        if magic != REC_MAGIC or off + 8 + length > SECTOR:
            return  # torn / corrupt tail
        payload = bytes(blob[base + off + 8: base + off + 8 + length])
        if crc16(payload, crc16(bytes([rtype, _flags]) + struct.pack("<H", length))) != crc:
            return
        yield rtype, payload
        off += 8 + length


def parse(blob):
    boots = {}     # boot_id -> info
    layouts = {}   # boot_id -> current layout (list of (addr, count))
    anchors = {}   # boot_id -> list of (uptime_us, epoch_ms, src)
    samples = []   # (boot_id, uptime_us, dur_us, bitmap, words, layout)
    events = []    # (boot_id, uptime_hint_us, text)
    stats = {"sectors": 0, "records": 0}

    for seq, boot, sidx in iter_sectors(blob):
        stats["sectors"] += 1
        for rtype, p in iter_records(blob, sidx):
            stats["records"] += 1
            if rtype == REC_BOOT and len(p) >= 24:
                bid, rr, fl, ps, per, ver, _ = struct.unpack_from("<IIIIIHH", p)
                boots[boot] = dict(reset=RESET_NAME.get(rr, str(rr)), flash_mb=fl >> 20, period_ms=per, ver=ver)
                events.append((boot, 0, f"BOOT reset={RESET_NAME.get(rr, rr)} flash={fl >> 20}MB period={per}ms"))
            elif rtype == REC_TIME and len(p) >= 28:
                epoch_ms, up_us, src, nsat, _r, lat, lon = struct.unpack_from("<QQBBHii", p)
                anchors.setdefault(boot, []).append((up_us, epoch_ms, src))
            elif rtype == REC_LAYOUT and len(p) >= 4:
                _mux, _r, n = struct.unpack_from("<BBH", p)
                blocks = [struct.unpack_from("<HH", p, 4 + 4 * i) for i in range(n)]
                layouts[boot] = blocks
                events.append((boot, 0, f"LAYOUT mux={_mux} blocks={n} words={sum(c for _, c in blocks)}"))
            elif rtype == REC_NOTE:
                events.append((boot, 0, "NOTE " + p.decode("ascii", "replace")))
            elif rtype == REC_SAMPLE and boot in layouts:
                layout = layouts[boot]
                total = sum(c for _, c in layout)
                need = 8 + 4 + BITMAP_BYTES + 2 * total
                if len(p) < need:
                    continue
                up_us, dur_us = struct.unpack_from("<QI", p)
                bitmap = p[12:12 + BITMAP_BYTES]
                words = struct.unpack_from("<%dH" % total, p, 12 + BITMAP_BYTES)
                samples.append((boot, up_us, dur_us, bitmap, words, layout))
    return boots, anchors, samples, events, stats


def best_anchor_table(anchors):
    """GPS anchors if the boot has any, else network anchors. Sorted by uptime."""
    table = {}
    for boot, lst in anchors.items():
        gps = [a for a in lst if a[2] == 1]
        use = gps if gps else lst
        table[boot] = (sorted(use), 1 if gps else (2 if use else 0))
    return table


def epoch_for(boot, up_us, table):
    if boot not in table or not table[boot][0]:
        return None, "NONE"
    lst, src = table[boot]
    a = min(lst, key=lambda x: abs(x[0] - up_us))
    return (a[1] * 1000 + (up_us - a[0])) / 1e6, SRC_NAME[src]


def write_decoded_csv(path, samples, anchors):
    """Interpreted CSV: named + scaled known registers and decoded switch bits."""
    from windcon_registers import REGISTERS, WORK_STATUS, decode_io_input, decode_value
    table = best_anchor_table(anchors)
    io_keys = ["Locked", "ParkBtn", "Neutral", "Forward", "Reverse", "BrakeSwitch", "GearBits", "Cruise"]
    cols = ["boot_id", "utc_time", "epoch_s", "time_source", "uptime_s", "cycle_ms", "failed_blocks"]
    cols += ["%s[%s]" % (n, u) if u else n for _a, n, _t, _s, u, _x in REGISTERS]
    cols += ["WorkStatusText"] + io_keys
    n_rows = 0
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for boot, up_us, dur_us, bitmap, words, layout in sorted(samples, key=lambda s: (s[0], s[1])):
            epoch, src = epoch_for(boot, up_us, table)
            utc = (dt.datetime.fromtimestamp(epoch, dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
                   if epoch is not None else "")
            mem, idx, failed = {}, 0, 0
            for bi, (addr, cnt) in enumerate(layout):
                bad = bool(bitmap[bi // 8] >> (bi % 8) & 1)
                failed += bad
                if not bad:
                    for k in range(cnt):
                        mem[addr + k] = words[idx + k]
                idx += cnt
            row = [boot, utc, "%.3f" % epoch if epoch is not None else "", src,
                   "%.3f" % (up_us / 1e6), "%.1f" % (dur_us / 1000), failed]
            for addr, _n, rtype, scale, _u, _x in REGISTERS:
                need = [addr, addr + 1] if rtype == "s32" else [addr]
                if all(a in mem for a in need):
                    v = decode_value(rtype, scale, [mem[a] for a in need])
                    row.append(("%.4f" % v).rstrip("0").rstrip(".") if isinstance(v, float) else v)
                else:
                    row.append("")
            if 0x1014 in mem:
                row.append(WORK_STATUS.get(mem[0x1014], "0x%04X" % mem[0x1014]))
            else:
                row.append("")
            if 0x1015 in mem:
                d = decode_io_input(mem[0x1015])
                row += [d[k] for k in io_keys]
            else:
                row += [""] * len(io_keys)
            w.writerow(row)
            n_rows += 1
    return n_rows


def write_csv(path, samples, anchors):
    table = best_anchor_table(anchors)
    all_addrs = sorted({addr + k for s in samples for addr, cnt in s[5] for k in range(cnt)})
    cols = ["boot_id", "utc_time", "epoch_s", "time_source", "uptime_s", "cycle_ms", "failed_blocks"]
    cols += ["0x%04X" % a for a in all_addrs]
    ordered = sorted(samples, key=lambda s: (s[0], s[1]))
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for boot, up_us, dur_us, bitmap, words, layout in ordered:
            epoch, src = epoch_for(boot, up_us, table)
            utc = (dt.datetime.fromtimestamp(epoch, dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
                   if epoch is not None else "")
            row = {}
            idx = 0
            failed = 0
            for bi, (addr, cnt) in enumerate(layout):
                bad = bool(bitmap[bi // 8] >> (bi % 8) & 1)
                failed += bad
                for k in range(cnt):
                    row[addr + k] = None if bad else words[idx + k]
                idx += cnt
            w.writerow([boot, utc, "%.3f" % epoch if epoch is not None else "", src,
                        "%.3f" % (up_us / 1e6), "%.1f" % (dur_us / 1000), failed] +
                       ["" if row.get(a) is None else row[a] for a in all_addrs])
    return len(ordered), len(all_addrs)


# ------------------------------------------------------------------- flash

def run_esptool(args, esptool_args):
    if not args.esptool:
        try:
            import esptool
            print("esptool " + " ".join(esptool_args))
            esptool.main(esptool_args)
            return
        except ImportError:
            if getattr(sys, "frozen", False):
                sys.exit("Bundled esptool module missing.")
    cmd = find_esptool(args.esptool) + esptool_args
    print(" ".join(cmd))
    subprocess.check_call(cmd)


def auto_detect_port():
    try:
        from serial.tools import list_ports
        ports = list(list_ports.comports())
        esp_ports = [p.device for p in ports if p.vid == 0x303A]
        if len(esp_ports) == 1:
            print(f"Auto-detected ESP32-S3 on {esp_ports[0]}")
            return esp_ports[0]
        if getattr(sys, "frozen", False) and sys.stdin and sys.stdin.isatty():
            if ports:
                print("Available COM ports:")
                for p in ports:
                    print(f"  {p.device} - {p.description}")
            chosen = input("Enter TCU COM port (default COM19): ").strip()
            return chosen or "COM19"
    except Exception:
        pass
    return "COM19"


def _sec_hdr_valid(hdr):
    if len(hdr) < 16:
        return False
    magic, seq, boot, check = struct.unpack_from("<IIII", hdr, 0)
    return magic == SEC_MAGIC and check == (magic ^ seq ^ boot ^ SEC_XOR) & 0xFFFFFFFF


def _find_used_sectors(esp, off, total_sectors):
    """Binary-search the count of written sectors (12 x 16-byte reads, <0.5s)."""
    if total_sectors <= 0:
        return 0
    if _sec_hdr_valid(esp.read_flash(off + (total_sectors - 1) * SECTOR, 16)):
        return total_sectors  # ring buffer wrapped
    if not _sec_hdr_valid(esp.read_flash(off, 16)):
        return 0  # partition empty
    lo, hi = 0, total_sectors - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if _sec_hdr_valid(esp.read_flash(off + mid * SECTOR, 16)):
            lo = mid
        else:
            hi = mid
    return lo + 1


def _progress_cb(progress, length):
    pct = int(progress * 100 // length) if length else 100
    print(f"\r  {progress} / {length} bytes ({pct}%)", end="", flush=True)


def smart_flash_op(args, off, size, do_read, do_erase, out_bin):
    """Fast single-session read and/or erase using esptool's Python API."""
    if not args.esptool:
        try:
            import esptool
            import esptool.cmds as cmds
            esp = cmds.detect_chip(port=args.port, baud=115200, connect_mode="default_reset")
            try:
                esp = esp.run_stub()
                esp.change_baud(args.baud)
                total_sectors = size // SECTOR
                if args.full:
                    used = total_sectors
                    print(f"Full mode: {used} sectors ({size} bytes)")
                else:
                    print("Scanning for last written sector...", end=" ", flush=True)
                    used = _find_used_sectors(esp, off, total_sectors)
                    print(f"found {used}/{total_sectors} used sectors ({used * SECTOR} bytes)")

                read_bytes = used * SECTOR
                if do_read:
                    if used == 0:
                        open(out_bin, "wb").write(b"")
                        print("Log partition is empty (0 written sectors).")
                    else:
                        print(f"Reading {read_bytes} bytes at {hex(off)}...")
                        data = esp.read_flash(off, read_bytes, _progress_cb)
                        print()
                        open(out_bin, "wb").write(data)
                if do_erase:
                    if used == 0:
                        print("Log partition is already empty - nothing to erase.")
                    else:
                        print(f"Erasing {used} sectors ({read_bytes} bytes) at {hex(off)}...")
                        esp.erase_region(off, read_bytes)
                        print("Erase complete.")
                esp.hard_reset()
            finally:
                esp._port.close()
            return
        except ImportError:
            if getattr(sys, "frozen", False):
                sys.exit("Bundled esptool module missing.")

    # Fallback when esptool is only available as an external script
    if do_read:
        run_esptool(args, ["--chip", "esp32s3", "--port", args.port, "--baud", str(args.baud),
                           "read_flash", hex(off), hex(size), out_bin])
    if do_erase:
        run_esptool(args, ["--chip", "esp32s3", "--port", args.port, "--baud", str(args.baud),
                           "erase_region", hex(off), hex(size)])


def read_flash(args, off, size, out_bin):
    smart_flash_op(args, off, size, do_read=True, do_erase=False, out_bin=out_bin)


def erase_flash(args, off, size):
    smart_flash_op(args, off, size, do_read=False, do_erase=True, out_bin=None)


# --------------------------------------------------------------- self test

def selftest():
    import tempfile
    blob = bytearray(b"\xff" * SECTOR * 4)

    def sec(i, seq, boot):
        struct.pack_into("<IIII", blob, i * SECTOR, SEC_MAGIC, seq, boot, (SEC_MAGIC ^ seq ^ boot ^ SEC_XOR) & 0xFFFFFFFF)
        return [i * SECTOR + 16]

    def rec(cur, rtype, payload):
        hdr = struct.pack("<BBH", rtype, 0, len(payload))
        crc = crc16(payload, crc16(hdr))
        struct.pack_into("<HBBHH", blob, cur[0], REC_MAGIC, rtype, 0, len(payload), crc)
        blob[cur[0] + 8: cur[0] + 8 + len(payload)] = payload
        cur[0] += 8 + len(payload)

    cur = sec(2, 1, 1)  # deliberately out of order in flash
    rec(cur, REC_BOOT, struct.pack("<IIIIIHH", 1, 1, 16 << 20, 0xEF0000, 200, 1, 0))
    rec(cur, REC_LAYOUT, struct.pack("<BBH", 2, 0, 2) + struct.pack("<HHHH", 0x1000, 3, 0x1010, 2))
    rec(cur, REC_TIME, struct.pack("<QQBBHii", 1_800_000_000_000, 5_000_000, 1, 7, 0, 100, 200))
    for n in range(3):
        bitmap = bytes([0b10 if n == 1 else 0]) + bytes(15)
        words = (n, n + 1, n + 2, 100 + n, 200 + n)
        rec(cur, REC_SAMPLE, struct.pack("<QI", 5_000_000 + 200_000 * n, 40_000) + bitmap + struct.pack("<5H", *words))
    cur = sec(0, 2, 2)
    rec(cur, REC_NOTE, b"hello")

    boots, anchors, samples, events, stats = parse(blob)
    assert stats["records"] == 7 and len(samples) == 3, stats
    out = os.path.join(tempfile.gettempdir(), "datalog_selftest.csv")
    n, ncols = write_csv(out, samples, anchors)
    rows = list(csv.reader(open(out)))
    assert rows[0][:7] == ["boot_id", "utc_time", "epoch_s", "time_source", "uptime_s", "cycle_ms", "failed_blocks"]
    assert rows[1][1] == "2027-01-15T08:00:00.000Z", rows[1][1]   # anchor itself (uptime 5.000 s)
    assert rows[2][1] == "2027-01-15T08:00:00.200Z", rows[2][1]
    assert rows[2][-1] == "" and rows[2][-2] == "", rows[2]       # failed block 1 -> empty cells
    assert rows[1][7:] == ["0", "1", "2", "100", "200"], rows[1]
    dec = os.path.join(tempfile.gettempdir(), "datalog_selftest_decoded.csv")
    write_decoded_csv(dec, samples, anchors)
    drows = list(csv.reader(open(dec)))
    assert drows[0][7] == "VerApp" and drows[1][7] == "0", drows[0][:9]
    print("selftest OK ->", out, dec)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="serial port of the TCU (auto-detects ESP32-S3, fallback COM19)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--esptool", help="path to esptool.py / esptool executable")
    ap.add_argument("--partitions", default=os.path.join(os.path.dirname(__file__), "..", "partitions.csv"))
    ap.add_argument("--bin", default="datalog.bin", help="where to store the raw flash dump")
    ap.add_argument("--out", default="datalog.csv", help="interpreted CSV (named, scaled signals)")
    ap.add_argument("--raw-out", default="datalog_raw.csv", help="raw CSV (all addresses, unsigned words)")
    ap.add_argument("--from-bin", help="skip reading flash, convert this dump")
    ap.add_argument("--erase", action="store_true", help="erase written log sectors after a successful extract")
    ap.add_argument("--erase-only", action="store_true", help="erase written log sectors WITHOUT reading flash")
    ap.add_argument("--full", action="store_true", help="force reading/erasing the entire 14.94 MiB partition")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    off, size = default_partition(args.partitions)

    if args.erase_only:
        if not args.port:
            args.port = auto_detect_port()
        smart_flash_op(args, off, size, do_read=False, do_erase=True, out_bin=None)
        return

    should_erase = (ERASE_AFTER_EXTRACT or args.erase) and not args.from_bin

    if args.from_bin:
        bin_path = args.from_bin
    else:
        if not args.port:
            args.port = auto_detect_port()
        bin_path = args.bin
        smart_flash_op(args, off, size, do_read=True, do_erase=should_erase, out_bin=bin_path)

    blob = open(bin_path, "rb").read()
    boots, anchors, samples, events, stats = parse(blob)
    print(f"sectors={stats['sectors']} records={stats['records']} boots={len(boots)} samples={len(samples)}")
    for b, _, text in events:
        print(f"  [boot {b}] {text}")
    if samples:
        rows, ncols = write_csv(args.raw_out, samples, anchors)
        print(f"wrote {args.raw_out}: {rows} rows x {ncols} raw register columns (every logged address)")
        n = write_decoded_csv(args.out, samples, anchors)
        print(f"wrote {args.out}: {n} rows, named/scaled signals + decoded lock/park/neutral/fwd/rev")
    else:
        print("no samples found")

    if not should_erase and not args.from_bin:
        print("ERASE disabled (ERASE_AFTER_EXTRACT=False): stored data kept on TCU flash.")


if __name__ == "__main__":
    try:
        main()
    except BaseException as exc:
        if isinstance(exc, SystemExit) and exc.code in (0, None):
            pass
        else:
            print(f"\nERROR: {exc}")
            if getattr(sys, "frozen", False) and len(sys.argv) == 1:
                input("\nPress Enter to exit...")
            raise
    if getattr(sys, "frozen", False) and len(sys.argv) == 1:
        input("\nDone! Press Enter to exit...")
