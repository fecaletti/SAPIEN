#!/usr/bin/env python3
"""
Interactive Serial Logger for SAPIEN Tube-Sphere Calibration.

Connects to the ESP32 calibration firmware over UART, lets you send commands
interactively, and automatically saves any `step` or `sweep` CSV blocks to
timestamped files in the `data/` directory for Transfer Function identification.

Usage:
    pip install pyserial
    python tools/calibrate_logger.py COM3
"""

import argparse
import datetime
import pathlib
import sys
import threading

import serial


def reader_loop(ser: serial.Serial, data_dir: pathlib.Path, stop_event: threading.Event) -> None:
    active_file = None
    active_path = None

    while not stop_event.is_set():
        try:
            raw_line = ser.readline()
        except serial.SerialException as exc:
            print(f"\n[Serial error: {exc}]", file=sys.stderr)
            stop_event.set()
            break

        if not raw_line:
            continue

        line = raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
        print(line)

        if line.startswith("# BEGIN_STEP") or line.startswith("# BEGIN_SWEEP"):
            kind = "step" if line.startswith("# BEGIN_STEP") else "sweep"
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            data_dir.mkdir(parents=True, exist_ok=True)
            active_path = data_dir / f"{kind}_{ts}.csv"
            active_file = active_path.open("w", encoding="utf-8", newline="\n")
            active_file.write(line + "\n")
            active_file.flush()
        elif line.startswith("# END_STEP") or line.startswith("# END_SWEEP"):
            if active_file is not None:
                active_file.write(line + "\n")
                active_file.close()
                print(f"[Saved CSV -> {active_path}]")
                active_file = None
                active_path = None
        elif active_file is not None:
            active_file.write(line + "\n")
            active_file.flush()

    if active_file is not None:
        active_file.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="SAPIEN ESP32 calibration serial logger")
    parser.add_argument("port", help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--out",
        type=pathlib.Path,
        default=pathlib.Path("data"),
        help="Output folder for captured CSV files (default: data/)",
    )
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except serial.SerialException as exc:
        print(f"Failed to open {args.port}: {exc}", file=sys.stderr)
        return 1

    print(f"Connected to {args.port} @ {args.baud} baud. Type 'help' for commands, 'quit' to exit.")
    stop_event = threading.Event()
    t = threading.Thread(target=reader_loop, args=(ser, args.out, stop_event), daemon=True)
    t.start()

    try:
        while not stop_event.is_set():
            try:
                user_in = input()
            except EOFError:
                break

            if user_in.strip().lower() in ("quit", "exit"):
                ser.write(b"stop\n")
                break

            ser.write((user_in + "\n").encode("utf-8"))
    except KeyboardInterrupt:
        ser.write(b"stop\n")
    finally:
        stop_event.set()
        t.join(timeout=1.0)
        ser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
