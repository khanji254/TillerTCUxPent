#!/usr/bin/env python3
"""
Extract the WINDCON raw data log from the TCU flash and convert it to CSV.

Modes:
  python tools/extract_datalog.py --port COM25 --mode read         # Read-only (keeps flash data)
  python tools/extract_datalog.py --port COM25 --mode erase        # Erase-only (erases ONLY used sectors)
  python tools/extract_datalog.py --port COM25 --mode read-erase   # Read + erase used sectors
  python tools/extract_datalog.py --from-bin datalog.bin           # Convert an existing dump
  python tools/extract_datalog.py --selftest                       # Parser self test (no hardware)

Smart Zero-Wear Flash Scanning:
  Instead of storing a single-cell write pointer (which wastes erase/write cycles) or reading
  the entire 14.94 MiB partition, this tool binary-searches the 16-byte WDLG sector headers
  (~12 tiny 16-byte reads, <0.4s) to find the exact written sector count and reads/erases
  ONLY those written sectors.

Per-Boot CSV Output:
  Writes a dedicated decoded CSV + raw CSV per boot under logs/ (e.g. logs/boot_0001_decoded.csv,
  logs/boot_0001_raw.csv) so subsequent boots/extractions never overwrite prior test runs, plus
  combined datalog.csv / datalog_raw.csv files.
"""
import argparse
import csv
import datetime as dt
import os
import struct
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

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


def _try_import_esptool():
    """Import esptool from current Python or PlatformIO's bundled tool-esptoolpy."""
    try:
        import esptool
        return esptool
    except ImportError:
        pass
    for root in (os.environ.get("PLATFORMIO_CORE_DIR"), r"C:\pio", os.path.expanduser("~/.platformio")):
        if not root:
            continue
        pkg = os.path.join(root, "packages", "tool-esptoolpy")
        if os.path.isdir(pkg) and pkg not in sys.path:
            sys.path.insert(0, pkg)
            try:
                import esptool
                return esptool
            except ImportError:
                pass
    return None


def find_esptool(user_path):
    if user_path:
        return [sys.executable, user_path] if user_path.endswith(".py") else [user_path]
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
            return
        if magic != REC_MAGIC or off + 8 + length > SECTOR:
            return
        payload = bytes(blob[base + off + 8: base + off + 8 + length])
        if crc16(payload, crc16(bytes([rtype, _flags]) + struct.pack("<H", length))) != crc:
            return
        yield rtype, payload
        off += 8 + length


def parse(blob):
    boots = {}
    layouts = {}
    anchors = {}
    samples = []
    events = []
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
    """Interpreted CSV: all named + scaled 0x4102 registers and decoded switch bits."""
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
                need = [addr, addr + 1] if rtype in ("s32", "u32") else [addr]
                if all(a in mem for a in need):
                    v = decode_value(rtype, scale, [mem[a] for a in need])
                    row.append(("%.4f" % v).rstrip("0").rstrip(".") if isinstance(v, float) else v)
                else:
                    row.append("")
            row.append(WORK_STATUS.get(mem[0x1014], "0x%04X" % mem[0x1014]) if 0x1014 in mem else "")
            if 0x1015 in mem:
                d = decode_io_input(mem[0x1015])
                row += [d[k] for k in io_keys]
            else:
                row += [""] * len(io_keys)
            w.writerow(row)
            n_rows += 1
    return n_rows


def write_csv(path, samples, anchors):
    """Raw CSV: every logged hex address (including undocumented/new addresses)."""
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
    return len(ordered), all_addrs


def write_per_boot_csvs(logs_dir, samples, anchors):
    """Write a dedicated decoded + raw CSV per boot_id so prior runs are never overwritten."""
    os.makedirs(logs_dir, exist_ok=True)
    by_boot = {}
    for s in samples:
        by_boot.setdefault(s[0], []).append(s)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    written = []
    for bid in sorted(by_boot):
        sub = by_boot[bid]
        dec_path = os.path.join(logs_dir, f"boot_{bid:04d}_{stamp}_decoded.csv")
        raw_path = os.path.join(logs_dir, f"boot_{bid:04d}_{stamp}_raw.csv")
        n_dec = write_decoded_csv(dec_path, sub, anchors)
        n_raw, addrs = write_csv(raw_path, sub, anchors)
        written.append((bid, dec_path, raw_path, n_dec, len(addrs)))
    return written


# ------------------------------------------------------------------- flash

def run_esptool(args, esptool_args):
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
        if sys.stdin and sys.stdin.isatty():
            if ports:
                print("Available COM ports:")
                for p in ports:
                    print(f"  {p.device} - {p.description}")
            chosen = input("Enter TCU COM port (default COM25): ").strip()
            return chosen or "COM25"
    except Exception:
        pass
    return "COM25"


def _sec_hdr_valid(hdr):
    if len(hdr) < 16:
        return False
    magic, seq, boot, check = struct.unpack_from("<IIII", hdr, 0)
    return magic == SEC_MAGIC and check == (magic ^ seq ^ boot ^ SEC_XOR) & 0xFFFFFFFF


def _find_used_sectors(esp, off, total_sectors):
    """Zero-wear binary search over 16-byte sector headers (~12 reads, <0.4s)."""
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
    """Single-session zero-wear read and/or erase of ONLY written sectors."""
    esptool = None if args.esptool else _try_import_esptool()
    if esptool is not None:
        cmds = getattr(esptool, "cmds", esptool)
        esp = cmds.detect_chip(port=args.port, baud=115200, connect_mode="default_reset")
        try:
            esp = esp.run_stub()
            esp.change_baud(args.baud)
            total_sectors = size // SECTOR
            if args.full:
                used = total_sectors
                print(f"Full mode: {used} sectors ({size} bytes)")
            else:
                print("Binary-searching written sectors (zero flash wear)...", end=" ", flush=True)
                used = _find_used_sectors(esp, off, total_sectors)
                print(f"found {used}/{total_sectors} used sectors ({used * SECTOR} bytes)")

            op_bytes = used * SECTOR
            if do_read:
                if used == 0:
                    open(out_bin, "wb").write(b"")
                    print("Log partition is empty (0 written sectors).")
                else:
                    print(f"Reading {op_bytes} bytes at {hex(off)}...")
                    data = esp.read_flash(off, op_bytes, _progress_cb)
                    print()
                    open(out_bin, "wb").write(data)
            if do_erase:
                if used == 0:
                    print("Log partition is already empty - nothing to erase.")
                else:
                    print(f"Erasing ONLY the {used} written sectors ({op_bytes} bytes) at {hex(off)}...")
                    esp.erase_region(off, op_bytes)
                    print("Erase complete.")
            esp.hard_reset()
        finally:
            esp._port.close()
        return

    print("WARNING: Python esptool module not importable; falling back to external esptool CLI (full partition).")
    if do_read:
        run_esptool(args, ["--chip", "esp32s3", "--port", args.port, "--baud", str(args.baud),
                           "read_flash", hex(off), hex(size), out_bin])
    if do_erase:
        run_esptool(args, ["--chip", "esp32s3", "--port", args.port, "--baud", str(args.baud),
                           "erase_region", hex(off), hex(size)])


# --------------------------------------------------------------- self test

def selftest():
    import tempfile
    from windcon_registers import KNOWN_ADDRS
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

    cur = sec(2, 1, 1)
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
    n, addrs = write_csv(out, samples, anchors)
    rows = list(csv.reader(open(out)))
    assert rows[0][:7] == ["boot_id", "utc_time", "epoch_s", "time_source", "uptime_s", "cycle_ms", "failed_blocks"]
    assert rows[1][1] == "2027-01-15T08:00:00.000Z", rows[1][1]
    assert rows[2][-1] == "" and rows[2][-2] == "", rows[2]
    dec = os.path.join(tempfile.gettempdir(), "datalog_selftest_decoded.csv")
    write_decoded_csv(dec, samples, anchors)
    drows = list(csv.reader(open(dec)))
    assert drows[0][7] == "VerApp" and drows[1][7] == "0", drows[0][:9]
    assert len(KNOWN_ADDRS) >= 140, len(KNOWN_ADDRS)
    print(f"selftest OK ({len(KNOWN_ADDRS)} known 0x4102 registers) -> {out}, {dec}")


def _prompt_mode():
    print("\nSelect TCU Flash Operation Mode:")
    print("  [1] Read Only       (extract CSVs from TCU over USB, keep flash data)")
    print("  [2] Erase Only      (wipe ONLY written flash sectors on TCU)")
    print("  [3] Read + Erase    (extract CSVs from TCU, then wipe ONLY written sectors)")
    print("  [4] Decode .bin     (convert an existing datalog.bin offline to CSVs)")
    choice = input("Choose 1, 2, 3, or 4 (default 1): ").strip()
    return {"2": "erase", "3": "read-erase", "4": "from-bin"}.get(choice, "read")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["read", "erase", "read-erase"], default=None,
                    help="explicit flash mode: read (read-only), erase (erase-only), read-erase")
    ap.add_argument("--port", default=None, help="serial port of the TCU (auto-detects ESP32-S3)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--esptool", help="path to esptool.py / esptool executable")
    ap.add_argument("--partitions", default=os.path.join(os.path.dirname(__file__), "..", "partitions.csv"))
    ap.add_argument("--bin", default="datalog.bin", help="where to store the raw flash dump")
    ap.add_argument("--out", default="datalog.csv", help="combined interpreted CSV")
    ap.add_argument("--raw-out", default="datalog_raw.csv", help="combined raw CSV (all addresses)")
    ap.add_argument("--logs-dir", default="logs", help="folder for per-boot non-overwriting CSVs")
    ap.add_argument("--from-bin", help="skip reading flash, convert this dump")
    ap.add_argument("--erase", action="store_true", help="alias for --mode read-erase")
    ap.add_argument("--erase-only", action="store_true", help="alias for --mode erase")
    ap.add_argument("--full", action="store_true", help="force reading/erasing the entire partition")
    ap.add_argument("--interactive", action="store_true", help="prompt for Read / Erase / Read+Erase")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    mode = args.mode
    if mode is None:
        if args.erase_only:
            mode = "erase"
        elif args.erase:
            mode = "read-erase"
        elif not args.from_bin and (args.interactive or (getattr(sys, "frozen", False) and len(sys.argv) == 1)):
            mode = _prompt_mode()
        else:
            mode = "read"

    off, size = default_partition(args.partitions)

    if mode == "from-bin":
        path = input("Path to .bin file (default datalog.bin): ").strip().strip('"') or "datalog.bin"
        args.from_bin = path
        mode = "read"

    if mode == "erase" and not args.from_bin:
        if not args.port:
            args.port = auto_detect_port()
        smart_flash_op(args, off, size, do_read=False, do_erase=True, out_bin=None)
        return

    do_erase = (mode == "read-erase") and not args.from_bin
    if args.from_bin:
        bin_path = args.from_bin
    else:
        if not args.port:
            args.port = auto_detect_port()
        bin_path = args.bin
        smart_flash_op(args, off, size, do_read=True, do_erase=do_erase, out_bin=bin_path)

    blob = open(bin_path, "rb").read()
    boots, anchors, samples, events, stats = parse(blob)
    print(f"sectors={stats['sectors']} records={stats['records']} boots={len(boots)} samples={len(samples)}")
    for b, _, text in events:
        print(f"  [boot {b}] {text}")
    if samples:
        from windcon_registers import KNOWN_ADDRS
        rows, all_addrs = write_csv(args.raw_out, samples, anchors)
        print(f"wrote {args.raw_out}: {rows} rows x {len(all_addrs)} raw register columns")
        n = write_decoded_csv(args.out, samples, anchors)
        print(f"wrote {args.out}: {n} rows (full 0x4102 named/scaled registers + IO bits)")
        per_boot = write_per_boot_csvs(args.logs_dir, samples, anchors)
        for bid, dp, rp, nr, nc in per_boot:
            print(f"  [boot {bid}] saved {dp} ({nr} rows) & {rp} ({nc} raw cols)")
        unknown = [a for a in all_addrs if a not in KNOWN_ADDRS]
        if unknown:
            print("  NEW/UNDOCUMENTED addresses in raw CSV:", ", ".join(f"0x{a:04X}" for a in unknown))
    else:
        print("no samples found")

    if not do_erase and not args.from_bin:
        print("Mode=read (read-only): stored data kept intact on TCU flash.")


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
