#!/usr/bin/env python3
"""Record the firmware's LOG_CSV stream to host/data/<timestamp>.csv.

Build the firmware with LOG_CSV 1, close picocom/screen (the port can only be
opened once), then:

    python logger.py                 # /dev/ttyACM0 @ 921600
    python logger.py --label squat   # -> data/20261212-013000_squat.csv

Ctrl+C stops recording. Lines that don't parse as 10 numeric fields (boot
messages, a line cut in half at start-up) are skipped and counted.
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

HEADER = "t,ax,ay,az,gx,gy,gz,roll,pitch,va"
N_FIELDS = 10
TICK_S = 25e-6          # IMU timestamp LSB (TIMER_HR)
TS_MASK = 0xFFFFFF      # 24-bit timestamp
ODR_HZ = 416
EXPECTED_TICKS = 1.0 / ODR_HZ / TICK_S   # ~96 ticks per sample
GAP_FACTOR = 1.5        # a dt above 1.5 samples counts as a dropped-sample gap


def parse(line: str):
    parts = line.split(",")
    if len(parts) != N_FIELDS:
        return None
    try:
        t = int(parts[0])
        for p in parts[1:]:
            float(p)
    except ValueError:
        return None
    return t


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--label", default="", help="suffix for the file name, e.g. squat_60kg")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "data")
    args = ap.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    name = datetime.now().strftime("%Y%m%d-%H%M%S") + (f"_{args.label}" if args.label else "") + ".csv"
    path = args.out / name

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.5)
    except serial.SerialException as e:
        sys.exit(f"Could not open {args.port}: {e}\n(Is picocom/screen still holding the port?)")

    # The ST-Link VCP bridge holds bytes from before the port was opened and delivers them
    # after reset_input_buffer(), so keep discarding input briefly before recording.
    ser.reset_input_buffer()
    t_drain = time.monotonic() + 0.3
    while time.monotonic() < t_drain:
        ser.read(ser.in_waiting or 1)
    ser.readline()          # resync to a line boundary
    n_ok = n_bad = n_gaps = 0
    prev_t = None
    t_start = last_status = time.monotonic()

    print(f"Recording {args.port} @ {args.baud} -> {path}  (Ctrl+C to stop)")
    with open(path, "w") as f:
        f.write(HEADER + "\n")
        try:
            while True:
                raw = ser.readline()
                if raw:
                    line = raw.decode("ascii", errors="replace").strip()
                    if line and line != HEADER:
                        t = parse(line)
                        if t is None:
                            n_bad += 1
                        else:
                            f.write(line + "\n")
                            n_ok += 1
                            if prev_t is not None and ((t - prev_t) & TS_MASK) > GAP_FACTOR * EXPECTED_TICKS:
                                n_gaps += 1
                            prev_t = t

                now = time.monotonic()
                if now - last_status >= 1.0:
                    el = now - t_start
                    rate = n_ok / el if el > 0 else 0
                    print(f"\r{el:6.1f} s  {n_ok:7d} samples  {rate:5.0f} Hz  "
                          f"{n_gaps} gaps  {n_bad} bad lines", end="", flush=True)
                    if n_ok == 0 and el > 3:
                        print("\n  no CSV lines yet: is the firmware built with LOG_CSV 1?", end="")
                    last_status = now
        except KeyboardInterrupt:
            pass
        finally:
            ser.close()

    print(f"\nSaved {n_ok} samples to {path}")
    if n_gaps:
        print(f"Warning: {n_gaps} timestamp gaps (dropped samples / FIFO overrun).")


if __name__ == "__main__":
    main()
