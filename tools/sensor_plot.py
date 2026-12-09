#!/usr/bin/env python3
"""Live plot of the text lines printed by tools/sensor_monitor.cpp.

Line format (10 Hz, first USB serial port):
  roll=-2.0 pitch=-1.7 yaw=0.0 | alt=-0.05 temp=19.6 p=865.56 | vbat=0.83 cur=-1 | gps=no fix sats=0

Usage:  python3 tools/sensor_plot.py [/dev/ttyACM0] [--window 30]
Close the serial monitor first: only one program can hold the port.
"""
import argparse
import re
import time
from collections import deque

import matplotlib.pyplot as plt
import serial

FIELDS = ["roll", "pitch", "yaw", "alt", "temp", "p", "vbat", "cur", "sats"]
PANELS = [
    ("Attitude (deg)", ["roll", "pitch", "yaw"]),
    ("Baro altitude (m)", ["alt"]),
    ("Pressure (hPa)", ["p"]),
    ("Temperature (C)", ["temp"]),
    ("Battery (V)", ["vbat"]),
    ("Current (mA) / GPS sats", ["cur", "sats"]),
]
PAIR = re.compile(r"(\w+)=(-?\d+(?:\.\d+)?)")


def parse(line):
    vals = {k: float(v) for k, v in PAIR.findall(line) if k in FIELDS}
    return vals if len(vals) >= 5 else None  # drop partial/garbled lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="/dev/ttyACM0")
    ap.add_argument("--window", type=float, default=30.0, help="seconds shown")
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    t0 = time.time()
    ts = deque()
    data = {k: deque() for k in FIELDS}

    fig, axes = plt.subplots(len(PANELS), 1, sharex=True, figsize=(9, 10))
    lines = {}
    for ax, (title, keys) in zip(axes, PANELS):
        ax.set_ylabel(title, fontsize=8)
        ax.grid(True, alpha=0.3)
        for k in keys:
            (lines[k],) = ax.plot([], [], label=k)
        ax.legend(loc="upper left", fontsize=7)
    axes[-1].set_xlabel("seconds")

    while plt.fignum_exists(fig.number):
        raw = ser.read_until(b"\n").decode(errors="ignore").strip()
        vals = parse(raw) if raw else None
        if vals:
            t = time.time() - t0
            ts.append(t)
            for k in FIELDS:
                data[k].append(vals.get(k, float("nan")))
            while ts and ts[0] < t - args.window:
                ts.popleft()
                for k in FIELDS:
                    data[k].popleft()
            for k, ln in lines.items():
                ln.set_data(ts, data[k])
            for ax in axes:
                ax.relim()
                ax.autoscale_view(scaley=True)
            axes[0].set_xlim(max(0, t - args.window), t + 1)
        plt.pause(0.01)


if __name__ == "__main__":
    main()
