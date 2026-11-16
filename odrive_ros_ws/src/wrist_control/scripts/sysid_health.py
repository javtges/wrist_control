#!/usr/bin/env python3
"""
Per-axis health report of a sysid samples CSV: which axis stopped following its command, when, whether its readout
is real or frozen, and what the other axes were doing. Plots command vs measured and |Iq| for the suspect axis next
to a healthy one.

    python3 scripts/sysid_health.py ~/hsa-ws/HSA-UMI/data/wrist/sysid/sysid_static_grid_20261109-131808_samples.csv
    python3 scripts/sysid_health.py FILE --axis 1 --out ~/axis1.png
    python3 scripts/sysid_health.py FILE --all-legs --from-min 0 --to-min 14     # six rows, one per leg, same window

How to read it:
  - tracking %: fraction of time |command − measured| < 10 deg. Healthy axes sit near 99%.
  - max measured: the furthest the axis ever got. A healthy HSA reaches the top of the grid (360); one that tops out
    lower is hitting a mechanical limit.
  - |Iq| mean / 95th pct: ~1 A / ~2 A is normal holding current for these HSAs. Sustained > 3 A is a stall.
  - distinct Iq values / FROZEN: a live current reading jitters (thousands of values). A value that does not change
    for minutes is a frozen readout: the ODrive axis is disarmed / faulted and the CAN node is republishing its last
    message. The 11-09 CSV has no error bits; later ones carry ctrl_err / odrv_err / disarm per axis, which say so.
  - fet_c / motor_c columns, when present, are the ODrive board (FET) and motor thermistor temperatures in °C.
    motor_c is NaN without a thermistor. The angles (cmd / meas) are degrees of HSA twist, not temperatures.
"""

import argparse
import csv
import os

import numpy as np

N = 6


def load(path, every=5):
    cols = ["t", "phase", "point_id"] + [f"{k}{i}" for k in ("cmd", "meas", "vel", "iq") for i in range(N)]
    extra = []
    data = {}
    with open(path) as f:
        r = csv.DictReader(f)
        extra = [c for c in (f"fet_c{i}" for i in range(N)) if c in r.fieldnames]
        extra += [c for c in (f"ctrl_err{i}" for i in range(N)) if c in r.fieldnames]
        extra += [c for c in (f"disarm{i}" for i in range(N)) if c in r.fieldnames]
        data = {c: [] for c in cols + extra}
        for i, row in enumerate(r):
            if i % every:
                continue
            for c in cols + extra:
                v = row.get(c, "")
                data[c].append(v if c in ("phase", "point_id") else float(v or "nan"))
    t = np.array(data["t"])
    t -= t[0]
    arr = lambda k: np.array([data[f"{k}{i}"] for i in range(N)])  # noqa: E731
    return t, arr("cmd"), arr("meas"), arr("vel"), arr("iq"), data, extra


def onset(t, err, axis, deg=20.0, hold_s=30.0):
    bad = np.abs(err[axis]) > deg
    for k in range(len(t)):
        if bad[k] and t[k] + hold_s < t[-1] and bad[(t >= t[k]) & (t < t[k] + hold_s)].all():
            return k
    return None


def all_legs_figure(args):
    """Six rows: each leg's command vs measured angle (left) and |Iq| (right) over one window, so one leg's trouble
    sits next to the five that were fine at the same moment."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t, cmd, meas, vel, iq, data, extra = load(args.csv)
    tm = t / 60
    hi = args.to_min if args.to_min is not None else tm[-1]
    w = (tm >= args.from_min) & (tm <= hi)
    fig, axes = plt.subplots(N, 2, figsize=(16, 2.1 * N), constrained_layout=True, sharex=True, gridspec_kw={"width_ratios": [3, 2]})
    for i in range(N):
        err = np.abs(cmd[i][w] - meas[i][w])
        ok = 100.0 * np.nanmean(err < 10)
        ax = axes[i, 0]
        ax.plot(tm[w], cmd[i][w], color="#898781", lw=0.7, label="commanded")
        ax.plot(tm[w], meas[i][w], color="#d03b3b" if ok < 90 else "#2a78d6", lw=0.7, label="measured")
        ax.set_ylabel(f"leg {i} (deg)")
        ax.set_title(f"leg {i}: within 10 deg {ok:.0f}% of the time, max reached {np.nanmax(meas[i][w]):.0f} deg", fontsize=9)
        ax.set_ylim(-20, 380)
        ax = axes[i, 1]
        ax.plot(tm[w], np.abs(iq[i][w]), color="#eb6834", lw=0.6)
        ax.set_ylabel("|Iq| (A)")
        ax.set_ylim(0, 6)
        ax.set_title(f"peak {np.nanmax(np.abs(iq[i][w])):.1f} A, mean {np.nanmean(np.abs(iq[i][w])):.2f} A", fontsize=9)
    axes[0, 0].legend(loc="upper right", fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel("time since start (min)")
    fig.suptitle(f"{os.path.basename(args.csv)}: all six legs, {args.from_min:.0f} to {hi:.0f} min", fontweight="bold", x=0, ha="left")
    out = args.out or os.path.splitext(args.csv)[0] + "_all_legs.png"
    fig.savefig(out, dpi=120)
    print("figure:", out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("csv")
    p.add_argument("--axis", type=int, default=None, help="suspect axis (default: the worst tracker)")
    p.add_argument("--out", default=None, help="figure path (default: next to the csv)")
    p.add_argument("--all-legs", action="store_true", help="instead: one row per leg (angle and current), same time window")
    p.add_argument("--from-min", type=float, default=0.0, help="--all-legs window start (min)")
    p.add_argument("--to-min", type=float, default=None, help="--all-legs window end (min)")
    args = p.parse_args()
    if args.all_legs:
        return all_legs_figure(args)

    t, cmd, meas, vel, iq, data, extra = load(args.csv)
    err = cmd - meas
    track = [100.0 * np.nanmean(np.abs(err[i]) < 10) for i in range(N)]
    axis = args.axis if args.axis is not None else int(np.argmin(track))
    k = onset(t, err, axis)
    on = t > (t[k] if k is not None else -1)
    print(f"{os.path.basename(args.csv)}: {t[-1] / 60:.1f} min, {len(t)} samples (1 in 5); suspect axis {axis}")
    if k is not None:
        print(f"axis {axis} stops following at {t[k] / 60:.2f} min (point {data['point_id'][k]}, {data['phase'][k]}): command {cmd[axis][k]:.0f}, measured {meas[axis][k]:.0f} deg")
    print(f"\n{'axis':4s} {'tracking %':>10s} {'max meas':>9s} {'|Iq| mean':>9s} {'|Iq| p95':>8s} {'|Iq| max':>8s} {'distinct Iq after onset':>24s}" + ("  FET max C" if extra else ""))
    for i in range(N):
        a = np.abs(iq[i])
        distinct = len(np.unique(np.round(iq[i][on], 3))) if on.any() else len(np.unique(np.round(iq[i], 3)))
        line = f"{i:4d} {track[i]:10.1f} {np.nanmax(meas[i]):9.1f} {np.nanmean(a):9.2f} {np.nanpercentile(a, 95):8.2f} {np.nanmax(a):8.1f} {distinct:24d}"
        if f"fet_c{i}" in data:
            line += f"  {np.nanmax(data[f'fet_c{i}']):8.0f}"
        if f"ctrl_err{i}" in data:
            e = np.array(data[f"ctrl_err{i}"])
            line += f"  errors seen: {sorted(set(int(x) for x in e[np.isfinite(e)] if x))}"
        print(line)
    # A frozen readout: the longest stretch over which Iq never changes (a live reading jitters every sample)
    q = np.round(iq[axis], 3)
    change = np.flatnonzero(np.diff(q) != 0)
    bounds = np.concatenate([[-1], change, [len(q) - 1]])
    lengths = np.diff(bounds)
    j = int(np.argmax(lengths))
    k0, k1 = bounds[j] + 1, bounds[j + 1]
    held_min = (t[k1] - t[k0]) / 60
    if held_min > 1.0:
        print(f"\naxis {axis}: Iq FROZEN at {q[k0]:.3f} A from {t[k0] / 60:.2f} to {t[k1] / 60:.2f} min ({held_min:.0f} min without a change)"
              f" -> a stale readout (axis disarmed or faulted), not a motor holding that current")
        frozen = (t >= t[k0]) & (t <= t[k1])
        print(f"   measured angle while frozen: {np.nanmin(meas[axis][frozen]):.1f} .. {np.nanmax(meas[axis][frozen]):.1f} deg, velocity ±{np.nanmax(np.abs(vel[axis][frozen])):.2f}")
        live = on & (t < t[k0])
        if live.any():
            print(f"   before the freeze (from the onset): the motor really pulled mean {np.nanmean(np.abs(iq[axis][live])):.2f} A, peaks {np.nanmax(np.abs(iq[axis][live])):.1f} A, reaching at most {np.nanmax(meas[axis][live]):.0f} deg")
    elif on.any():
        print(f"\naxis {axis}: Iq live after the onset (longest unchanged stretch {held_min * 60:.1f} s): the motor was really pulling {np.nanmean(np.abs(iq[axis][on])):.2f} A")
    if on.any():
        print(f"axis {axis} measured angle after the onset: {np.nanmin(meas[axis][on]):.1f} .. {np.nanmax(meas[axis][on]):.1f} deg; healthy axes reach {np.nanmax(meas[[i for i in range(N) if i != axis]]):.0f}")

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    healthy = int(np.argmax(track))
    fig, axes = plt.subplots(3, 2, figsize=(16, 10), constrained_layout=True, gridspec_kw={"width_ratios": [3, 2]})
    tm = t / 60
    t_on = tm[k] if k is not None else tm[0]
    for col, (lo, hi, title) in enumerate([(0, tm[-1], f"whole run ({tm[-1]:.0f} min)"), (max(0, t_on - 2), min(tm[-1], t_on + 2), "around the onset")]):
        w = (tm >= lo) & (tm <= hi)
        ax = axes[0, col]; ax.plot(tm[w], cmd[axis][w], color="#898781", lw=0.8, label="commanded"); ax.plot(tm[w], meas[axis][w], color="#d03b3b", lw=0.8, label="measured"); ax.set_ylabel(f"HSA {axis} angle (deg)"); ax.set_title(f"axis {axis}: command vs measured, {title}"); ax.legend(loc="upper right")
        ax = axes[1, col]; ax.plot(tm[w], cmd[healthy][w], color="#898781", lw=0.8); ax.plot(tm[w], meas[healthy][w], color="#2a78d6", lw=0.8); ax.set_ylabel(f"HSA {healthy} angle (deg)"); ax.set_title(f"axis {healthy} (healthiest) for comparison")
        ax = axes[2, col]
        ax.plot(tm[w], np.abs(iq[axis][w]), color="#d03b3b", lw=0.7, label=f"axis {axis}")
        ax.plot(tm[w], np.abs(iq[healthy][w]), color="#2a78d6", lw=0.7, label=f"axis {healthy}", alpha=0.8)
        ax.set_ylabel("|Iq| (A)"); ax.set_xlabel("time since start (min)"); ax.set_title("motor current"); ax.legend(loc="upper right")
        if col == 0 and k is not None:
            for a in axes[:, 0]:
                a.axvline(t_on, color="#e6a100", lw=1, ls=":")
    fig.suptitle(os.path.basename(args.csv), fontweight="bold", x=0, ha="left")
    out = args.out or os.path.splitext(args.csv)[0] + f"_axis{axis}.png"
    fig.savefig(out, dpi=130)
    print("figure:", out)


if __name__ == "__main__":
    main()
