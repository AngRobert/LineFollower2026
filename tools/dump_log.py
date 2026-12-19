#!/usr/bin/env python3
"""
Dump SRAM line-follower telemetry from FRDM-MCXN947 (LPUART4 MCU-Link USB VCOM) to CSV.

Usage:
    python tools/dump_log.py                  # Auto-detect COM port, dump CSV to logs/
    python tools/dump_log.py --port COM5      # Explicit COM port
    python tools/dump_log.py --maze           # Dump junction event log + raw/simplified path
    python tools/dump_log.py --live           # Poll live sensor readings (RAW/NORM/POS) in IDLE
    python tools/dump_log.py --status         # Print logger status & sample count
    python tools/dump_log.py --clear          # Clear SRAM telemetry buffer (keeps solved path)
    python tools/dump_log.py --reset-path     # Clear solved maze path and return to Run 1 Explore
"""

import argparse
import datetime
import os
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("ERROR: pyserial is required. Install with: pip install pyserial")
    sys.exit(1)


def find_mculink_port() -> str | None:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    for p in ports:
        desc = f"{p.description or ''} {p.manufacturer or ''}".lower()
        if any(k in desc for k in ("mcu-link", "nxp", "vcom", "cmsis-dap", "lpc")):
            return p.device
    if len(ports) == 1:
        return ports[0].device
    print("Multiple COM ports found; pass --port COMx:")
    for p in ports:
        print(f"  {p.device}: {p.description}")
    return None


def open_serial(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.5
    ser.dtr = False
    ser.rts = False
    ser.open()
    time.sleep(0.1)
    ser.reset_input_buffer()
    return ser


def dump_csv(ser: serial.Serial, out_dir: str) -> int:
    ser.write(b"d")
    ser.flush()

    lines: list[str] = []
    started = False
    deadline = time.monotonic() + 20.0
    last_rx = time.monotonic()

    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            if started and (time.monotonic() - last_rx > 1.5):
                break
            if not started and (time.monotonic() - last_rx > 2.5):
                print("No response from board. Make sure the robot is in STATE_IDLE (braked) and USB-C is plugged into MCU-Link.")
                return 1
            continue

        last_rx = time.monotonic()
        line = raw.decode("ascii", errors="replace").strip()
        if line == "---LOG_BEGIN---":
            started = True
            lines.clear()
            continue
        if line == "---LOG_END---":
            break
        if started:
            lines.append(line)

    if not started or not lines:
        print("Did not receive a complete log dump.")
        return 1

    os.makedirs(out_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(out_dir, f"run_{ts}.csv")
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        for line in lines:
            f.write(line + "\n")

    print(f"Saved {out_path}")
    data_rows = []
    for line in lines:
        if line.startswith("#"):
            print(" ", line)
        elif line.startswith("t_ms,"):
            continue
        else:
            data_rows.append(line.split(","))

    print(f"Rows captured: {len(data_rows)}")
    if data_rows:
        lost_cnt = sum(1 for r in data_rows if len(r) >= 4 and r[3] == "LOST")
        pos_vals = [float(r[3]) for r in data_rows if len(r) >= 4 and r[3] != "LOST"]
        dur_ms = int(data_rows[-1][0]) - int(data_rows[0][0])
        print(f"Duration: {dur_ms} ms | Lost frames: {lost_cnt}/{len(data_rows)}")
        if pos_vals:
            avg_pos = sum(pos_vals) / len(pos_vals)
            print(f"Position range: min={min(pos_vals):+.2f}, max={max(pos_vals):+.2f}, avg={avg_pos:+.2f}")
        print("\nFirst 10 samples (t_ms, raw_bin, norm_bin, pos, turn_cmd, vL, vR, flags, state):")
        for r in data_rows[:10]:
            print("  " + ", ".join(r))
    return 0


def dump_maze(ser: serial.Serial) -> int:
    ser.write(b"j")
    ser.flush()

    started = False
    deadline = time.monotonic() + 5.0
    last_rx = time.monotonic()

    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            if started and (time.monotonic() - last_rx > 1.0):
                break
            if not started and (time.monotonic() - last_rx > 2.0):
                print("No response from board. Make sure robot is in STATE_IDLE and MCU-Link USB is connected.")
                return 1
            continue

        last_rx = time.monotonic()
        line = raw.decode("ascii", errors="replace").strip()
        if line == "---MAZE_BEGIN---":
            started = True
            continue
        if line == "---MAZE_END---":
            break
        if started:
            print(line)

    return 0 if started else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="FRDM-MCXN947 SRAM Line-Follower Log Dumper")
    parser.add_argument("--port", help="Serial port (e.g. COM5). Auto-detected if omitted.")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--out-dir", default="logs", help="Output directory for CSV dumps (default: logs)")
    parser.add_argument("--maze", action="store_true", help="Dump SRAM junction event table and simplified path")
    parser.add_argument("--live", action="store_true", help="Stream live IDLE sensor readings at 5 Hz")
    parser.add_argument("--status", action="store_true", help="Query logger status")
    parser.add_argument("--clear", action="store_true", help="Clear SRAM log buffer (keeps solved path)")
    parser.add_argument("--reset-path", action="store_true", help="Clear solved maze path -> Run 1 Explore")
    args = parser.parse_args()

    port = args.port or find_mculink_port()
    if not port:
        print("No COM port detected. Plug the FRDM-MCXN947 MCU-Link USB-C cable into your PC.")
        return 1

    print(f"Connecting to {port} @ {args.baud} baud...")
    with open_serial(port, args.baud) as ser:
        if args.live:
            print("Polling live sensors in IDLE (Ctrl+C to stop)...")
            try:
                while True:
                    ser.write(b"s")
                    ser.flush()
                    line = ser.readline().decode("ascii", errors="replace").strip()
                    if line:
                        print(line)
                    time.sleep(0.2)
            except KeyboardInterrupt:
                return 0
        elif args.status:
            ser.write(b"?")
            ser.flush()
            print(ser.readline().decode("ascii", errors="replace").strip())
            return 0
        elif args.maze:
            return dump_maze(ser)
        elif args.clear:
            ser.write(b"c")
            ser.flush()
            print(ser.readline().decode("ascii", errors="replace").strip())
            return 0
        elif args.reset_path:
            ser.write(b"x")
            ser.flush()
            print(ser.readline().decode("ascii", errors="replace").strip())
            return 0
        else:
            return dump_csv(ser, args.out_dir)


if __name__ == "__main__":
    sys.exit(main())
