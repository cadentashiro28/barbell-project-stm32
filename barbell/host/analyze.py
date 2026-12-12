#!/usr/bin/env python3
"""Plot a recorded log and replay it through the firmware pipeline.

    python analyze.py                       # newest file in data/
    python analyze.py data/xxx.csv
    python analyze.py --r 2 --gate 0.3      # replay with different tuning
    python analyze.py --no-gate --save      # save PNGs next to the CSV instead of showing

Figures:
  1. Raw sensor: accel (m/s^2) with | |a| - g |, gyro (deg/s), sample dt
  2. Tilt: firmware theta vs replay vs accelerometer-only angle; gate on/off
  3. Vertical: va (firmware vs replay), bias, v_v, v_x, state machine + reps
"""
import argparse
from dataclasses import fields
from pathlib import Path

import numpy as np

import firmware as fw
from firmware import G, XL_SF, GYRO_SF, TICK_S, TS_MASK, Params

DATA_DIR = Path(__file__).parent / "data"


def load(path):
    """Load a logger CSV into a dict of float arrays in SI-ish units."""
    raw = np.genfromtxt(path, delimiter=",", names=True, dtype=float)
    if raw.size < 2:
        raise SystemExit(f"{path}: fewer than 2 samples")
    t_ticks = raw["t"].astype(np.int64)
    nominal = np.median(np.diff(t_ticks) & TS_MASK)

    # Torn timestamp: the IMU occasionally latches the low byte after it rolls over but the
    # middle byte before (0x5981FF -> 0x598100). That reads as a small step backwards, which
    # the wrap mask turns into a ~419 s jump. Replace the sample with its neighbours' midpoint.
    # A tear loses at most one low-byte wrap, so the backwards step is under 256 ticks.
    back = (TS_MASK + 1) - (np.diff(t_ticks) & TS_MASK)
    for i in np.where(back < 256)[0] + 1:
        prev = t_ticks[i - 1]
        nxt = t_ticks[i + 1] if i + 1 < len(t_ticks) else prev + 2 * nominal
        print(f"  repaired torn timestamp at row {i}: {t_ticks[i]} -> ", end="")
        t_ticks[i] = (prev + ((nxt - prev) & TS_MASK) // 2) & TS_MASK
        print(t_ticks[i])

    # Stale lines: the serial bridge buffers lines from before the logger opened the port,
    # so a log can begin with a few samples followed by a jump of minutes. Drop them.
    dticks = np.diff(t_ticks) & TS_MASK
    big = np.where(dticks * TICK_S > 1.0)[0]
    if big.size and big[0] < 1.0 / (nominal * TICK_S):      # gap within the first second
        k = big[0] + 1
        print(f"  dropped {k} stale samples before a {dticks[big[0]] * TICK_S:.1f} s jump at start")
        raw, t_ticks = raw[k:], t_ticks[k:]
        dticks = np.diff(t_ticks) & TS_MASK
    for i in np.where(dticks * TICK_S > 1.0)[0]:
        print(f"  warning: {dticks[i] * TICK_S:.1f} s timestamp gap at row {i + 1}")
    dt = np.concatenate([[0.0], dticks * TICK_S])
    d = {
        "path": Path(path),
        "t": np.cumsum(dt),          # seconds from first sample, wrap-safe
        "dt": dt,
        "ax": raw["ax"] * XL_SF, "ay": raw["ay"] * XL_SF, "az": raw["az"] * XL_SF,
        "gx": raw["gx"] * GYRO_SF, "gy": raw["gy"] * GYRO_SF, "gz": raw["gz"] * GYRO_SF,
        "fw_roll": raw["roll"], "fw_pitch": raw["pitch"], "fw_va": raw["va"],
    }
    d["a_norm"] = np.sqrt(d["ax"] ** 2 + d["ay"] ** 2 + d["az"] ** 2)
    return d


def summarize(d, r):
    t, dt = d["t"], d["dt"][1:]
    nominal = np.median(dt)
    gaps = np.count_nonzero(dt > 1.5 * nominal)
    print(f"{d['path'].name}: {len(t)} samples, {t[-1]:.1f} s, "
          f"{1 / nominal:.1f} Hz median, {gaps} gaps")

    still = r["still"]
    if still.any():
        print(f"  still: |a|-g mean {np.mean(d['a_norm'][still] - G):+.3f} m/s^2, "
              f"gyro mean x/y/z {d['gx'][still].mean():+.2f} {d['gy'][still].mean():+.2f} "
              f"{d['gz'][still].mean():+.2f} deg/s")
    print(f"  accel update trusted on {100 * r['trusted'][1:].mean():.0f}% of samples")
    print(f"  final va bias {r['v_bias'][-1]:+.3f} m/s^2, "
          f"gyro bias x/y {r['gbias_x'][-1]:+.2f} {r['gbias_y'][-1]:+.2f} deg/s")
    for k, name in (("roll", "fw_roll"), ("pitch", "fw_pitch"), ("va", "fw_va")):
        err = np.max(np.abs(r[k] - d[name]))
        print(f"  replay vs firmware max |diff| {k:5s}: {err:.4f}")
    print(f"  reps: {r['reps'][-1]}" +
          "".join(f"\n    rep {j + 1} at {d['t'][i]:6.2f} s  ROM {100 * rom:5.1f} cm"
                  for j, (i, rom) in enumerate(r["rep_events"])))


def plot(d, r, save=False):
    import matplotlib.pyplot as plt

    t = d["t"]
    figs = []

    # 1. raw sensor
    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    fig.suptitle(f"Raw sensor — {d['path'].name}")
    for k in ("ax", "ay", "az"):
        axs[0].plot(t, d[k], lw=0.8, label=k)
    axs[0].plot(t, d["a_norm"] - G, "k", lw=0.8, label="|a| − g")
    axs[0].set_ylabel("m/s²"); axs[0].legend(loc="upper right", ncol=4)
    for k in ("gx", "gy", "gz"):
        axs[1].plot(t, d[k], lw=0.8, label=k)
    axs[1].set_ylabel("deg/s"); axs[1].legend(loc="upper right", ncol=3)
    axs[2].plot(t[1:], 1e3 * d["dt"][1:], ".", ms=2)
    axs[2].set_ylabel("dt (ms)"); axs[2].set_xlabel("t (s)")
    figs.append(("raw", fig))

    # 2. tilt
    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    fig.suptitle("Tilt: Kalman vs accelerometer angle")
    for ax_i, (axis, k) in enumerate(((0, "roll"), (1, "pitch"))):
        acc = fw.xl_angle(d["ax"], d["ay"], d["az"], axis)
        axs[ax_i].plot(t, acc, color="0.7", lw=0.8, label="accel only")
        axs[ax_i].plot(t, d[f"fw_{k}"], lw=1.2, label="firmware")
        axs[ax_i].plot(t, r[k], "--", lw=1.0, label="replay")
        axs[ax_i].set_ylabel(f"{k} (deg)"); axs[ax_i].legend(loc="upper right", ncol=3)
    axs[2].fill_between(t, 0, 1, where=~r["trusted"], step="mid", color="tab:red", alpha=0.4,
                        label="accel update skipped")
    axs[2].plot(t, d["a_norm"] - G, "k", lw=0.8, label="|a| − g")
    axs[2].set_ylabel("m/s²"); axs[2].set_xlabel("t (s)"); axs[2].legend(loc="upper right")
    figs.append(("tilt", fig))

    # 3. vertical
    fig, axs = plt.subplots(4, 1, sharex=True, figsize=(12, 10))
    fig.suptitle("Vertical (world frame)")
    axs[0].plot(t, d["fw_va"], lw=1.0, label="va firmware")
    axs[0].plot(t, r["va"], "--", lw=1.0, label="va replay")
    axs[0].plot(t, r["v_bias"], lw=1.0, label="bias")
    axs[0].set_ylabel("m/s²"); axs[0].legend(loc="upper right", ncol=3)
    axs[1].plot(t, r["v_v"], lw=1.0)
    axs[1].fill_between(t, *axs[1].get_ylim(), where=r["still"], step="mid", color="tab:green",
                        alpha=0.15, label="still")
    axs[1].set_ylabel("v_v (m/s)"); axs[1].legend(loc="upper right")
    axs[2].plot(t, 100 * r["v_x"], lw=1.0)
    axs[2].set_ylabel("v_x (cm)")
    axs[3].step(t, r["state"], where="post")
    axs[3].set_yticks(range(4), fw.STATE_NAMES)
    for i, rom in r["rep_events"]:
        for a in axs:
            a.axvline(t[i], color="tab:red", lw=0.8, alpha=0.6)
        axs[3].annotate(f"{100 * rom:.0f} cm", (t[i], 3), xytext=(3, 0),
                        textcoords="offset points", fontsize=8, color="tab:red")
    axs[3].set_xlabel("t (s)")
    figs.append(("vertical", fig))

    for _, f in figs:
        f.tight_layout()
    if not save and plt.get_backend().lower() in ("agg", "pdf", "svg", "ps", "cairo", "template"):
        print(f"  matplotlib backend '{plt.get_backend()}' cannot open windows "
              "(install python3-tk); saving PNGs instead")
        save = True
    if save:
        for name, f in figs:
            out = d["path"].with_name(f"{d['path'].stem}_{name}.png")
            f.savefig(out, dpi=120)
            print(f"  saved {out}")
    else:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", type=Path, help="log file (default: newest in data/)")
    ap.add_argument("--save", action="store_true", help="write PNGs instead of opening windows")
    ap.add_argument("--no-plot", action="store_true", help="print the summary only")
    ap.add_argument("--no-gate", action="store_true", help="always run kalman_update")
    # one flag per Params field, e.g. --r 2 --q-theta 0.0005 --zvr-samples 20
    for f in fields(Params):
        if f.name == "gate":
            ap.add_argument("--gate", type=float, default=f.default)
        elif f.type in (bool, "bool"):
            ap.add_argument(f"--{f.name.replace('_', '-')}", type=lambda s: s.lower() in ("1", "true", "yes"),
                            default=f.default, metavar="BOOL")
        else:
            ap.add_argument(f"--{f.name.replace('_', '-')}", type=type(f.default), default=f.default)
    args = ap.parse_args()

    path = args.csv
    if path is None:
        logs = sorted(DATA_DIR.glob("*.csv"))
        if not logs:
            raise SystemExit(f"No logs in {DATA_DIR}; record one with logger.py")
        path = logs[-1]

    p = Params(**{f.name: getattr(args, f.name) for f in fields(Params)})
    if args.no_gate:
        p.gate = None

    d = load(path)
    r = fw.replay(d, p)
    summarize(d, r)
    if not args.no_plot:
        plot(d, r, save=args.save)


if __name__ == "__main__":
    main()
