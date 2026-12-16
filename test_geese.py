#!/usr/bin/env python3
"""Automated SITL test of the Geese failsafe flight mode. Each scenario starts a fresh SITL.

  python3 test_geese.py                       # all scenarios, 10x speed
  python3 test_geese.py smoke battery --speedup 5
Scenarios: patrol, smoke, battery, fixed20, gps, operator
Results (map + battery plots, summary.md) go to results/; raw logs to runs/<scenario>/.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import factory
import sim
from sim import MODES, MODE_NAMES

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
CAP = 4000.0   # mAh, = BATT_CAPACITY in geese.parm


def check(results, name, ok, detail):
    results.append((name, ok, detail))
    print(f"    {'PASS' if ok else 'FAIL'}  {name}: {detail}")


def wait_lap(v, timeout_wall):
    """Wait until the patrol has visited all 4 corners once (mission item 5 reached, then back to 2)."""
    v.wait(lambda: v.seq == 5, timeout_wall, "last corner")
    v.wait(lambda: v.seq == 2, timeout_wall, "back to the first corner")


def tank_clearance(v):
    """Lowest height above a tank roof while the drone was over (or within 3 m of) a tank."""
    low = 999.0
    for _t, n, e, alt, _m, _u in v.track:
        for tn, te, r, h in factory.TANKS.values():
            if math.hypot(n - tn, e - te) <= r + 3:
                low = min(low, alt - h)
    return low


def landed_at_port(v, timeout_wall):
    v.wait(lambda: not v.armed, timeout_wall, "landing + disarm")
    return math.hypot(v.n, v.e)


# ---------------------------------------------------------------------------- scenarios
def sc_patrol(v, res, speedup):
    v.start_patrol()
    wait_lap(v, 600 / speedup + 60)
    modes = {row[4] for row in v.track if row[3] > 5}
    check(res, "one full lap in AUTO", modes == {MODES["AUTO"]},
          f"modes in the air: {[MODE_NAMES.get(m, m) for m in modes]}")


def sc_smoke(v, res, speedup):
    v.start_patrol()
    v.wait(lambda: v.seq == 3, 300 / speedup + 60, "second corner")
    n, e = factory.TANKS["B"][:2]
    t0 = v.t
    v.set_param("GEESE_SPOT_N", n)
    v.set_param("GEESE_SPOT_E", e)
    v.set_param("GEESE_SMOKE", 2)
    print(f"    smoke alarm at Tank B (N{n:.0f} E{e:.0f})")
    v.wait(lambda: v.mode == MODES["GEESE"], 30, "GEESE mode")
    check(res, "alarm -> GEESE mode", True, f"after {v.t - t0:.1f} s")
    v.wait(lambda: v.text_seen("circling", t0), 120 / speedup + 60, "start of circling")
    t_orbit = v.t
    v.wait(lambda: v.text_seen("inspection done", t0), 300 / speedup + 60, "end of inspection")
    t_done = v.t
    v.wait(lambda: v.mode == MODES["AUTO"], 30, "back to AUTO")
    orbit = [r for r in v.track if t_orbit + 1 <= r[0] <= t_done]
    radii = [math.hypot(r[1] - n, r[2] - e) for r in orbit]
    alts = [r[3] for r in orbit]
    check(res, "circle radius 15 m", radii and max(abs(r - 15) for r in radii) < 3,
          f"{min(radii):.1f}-{max(radii):.1f} m over {t_done - t_orbit:.0f} s")
    check(res, "inspection altitude 25 m", alts and max(abs(a - 25) for a in alts) < 2,
          f"{min(alts):.1f}-{max(alts):.1f} m")
    check(res, "photos (2 laps x 8)", v.photos == 16, f"{v.photos} camera triggers")
    clear = tank_clearance(v)
    check(res, "height above the tanks >= 10 m", clear >= 10, f"lowest {clear:.1f} m above a tank roof")
    seq0 = v.seq
    v.wait(lambda: v.seq != seq0, 300 / speedup + 60, "patrol continues")
    check(res, "patrol resumed", True, f"mission item {seq0} -> {v.seq}")


def battery_run(v, res, speedup, label, smoke_during_return=False):
    v.start_patrol()
    if smoke_during_return:
        v.wait(lambda: v.text_seen("BATTERY return"), 3600 / speedup + 120, "battery return")
        v.set_param("GEESE_SMOKE", 1)
        v.wait(lambda: v.text_seen("smoke alarm ignored"), 30, "alarm ignored message")
        check(res, "smoke alarm during the return is ignored", True, "message seen, kept flying home")
    landed_at = landed_at_port(v, 3600 / speedup + 120)
    left = 100.0 * (CAP - v.used_mah) / CAP
    return landed_at, left


def sc_battery(v, res, speedup):
    d, left = battery_run(v, res, speedup, "predictive", smoke_during_return=True)
    trig = [t for t, txt in v.texts if "BATTERY return" in txt]
    check(res, "battery forecast triggered GEESE return", bool(trig), trig and f"at {trig[0]:.0f} s" or "never")
    check(res, "landed at the port", d < 3, f"{d:.1f} m from the port")
    check(res, "landed with >= 20 % reserve", left >= 20, f"{left:.1f} % left ({CAP - v.used_mah:.0f} mAh)")
    return left


def sc_fixed20(v, res, speedup):
    # GEESE_* parameters only exist after geese.lua has created them, so switch it off here, not in the .parm
    v.wait(lambda: v.text_seen("GEESE: loaded"), 90, "geese.lua to load")
    v.set_param("GEESE_ENABLE", 0)
    d, left = battery_run(v, res, speedup, "fixed 20 %")
    check(res, "(comparison) GEESE stayed off", not any("GEESE: BATTERY" in t for _, t in v.texts),
          "no GEESE battery return in this run")
    check(res, "(comparison) stock RTL at 20 % left", True,
          f"landed {d:.1f} m from the port with {left:.1f} % left")
    return left


def sc_gps(v, res, speedup):
    v.start_patrol()
    v.wait(lambda: v.seq == 3, 300 / speedup + 60, "second corner")
    t0 = v.t
    print("    GPS off (SIM_GPS1_TYPE 0)")
    v.set_param("SIM_GPS1_TYPE", 0)
    v.wait(lambda: v.mode == MODES["LAND"], 120 / speedup + 60, "EKF failsafe -> LAND")
    check(res, "GPS lost -> stock EKF failsafe LAND", True, f"after {v.t - t0:.1f} s")
    v.wait(lambda: not v.armed, 300 / speedup + 60, "landed")
    check(res, "landed safely", True, f"at N{v.n:.0f} E{v.e:.0f} (position estimate)")


def sc_operator(v, res, speedup):
    v.start_patrol()
    v.wait(lambda: v.seq == 3, 300 / speedup + 60, "second corner")
    v.set_param("GEESE_SMOKE", 1)
    v.wait(lambda: v.text_seen("circling"), 120 / speedup + 60, "start of circling")
    print("    operator selects LOITER during the inspection")
    t0 = v.t
    v.rc = {1: 1500, 2: 1500, 3: 1500, 4: 1500}   # the operator holds the sticks centred
    v.set_mode("LOITER")
    v.wait_sim(30)
    check(res, "operator took control message", v.text_seen("operator took control", t0), "")
    modes = {r[4] for r in v.track if r[0] > t0 + 1}
    check(res, "script does not take the drone back", modes == {MODES["LOITER"]},
          f"modes in the 30 s after: {[MODE_NAMES.get(m, m) for m in modes]}")
    moved = max(math.hypot(r[1] - v.track[-1][1], r[2] - v.track[-1][2]) for r in v.track if r[0] > t0 + 10)
    alts = [r[3] for r in v.track if r[0] > t0 + 10]
    check(res, "drone holds position in LOITER", moved < 2 and max(alts) - min(alts) < 2,
          f"moved {moved:.1f} m, altitude {min(alts):.1f}-{max(alts):.1f} m in the last 20 s")


SCENARIOS = {
    "patrol": (sc_patrol, {}, "Normal patrol"),
    "smoke": (sc_smoke, {}, "Smoke at Tank B"),
    "battery": (sc_battery, {}, "Battery forecast (GEESE)"),
    "fixed20": (sc_fixed20, {"BATT_LOW_MAH": 800}, "Stock rule: RTL at 20 % left"),
    "gps": (sc_gps, {}, "GPS lost near the tanks"),
    "operator": (sc_operator, {}, "Operator takes over during an inspection"),
}


# ---------------------------------------------------------------------------- plots
COLORS = {MODES["AUTO"]: "#2a7de1", MODES["GEESE"]: "#e8590c", MODES["RTL"]: "#7048e8",
          MODES["LAND"]: "#2b8a3e", MODES["LOITER"]: "#f08c00"}


def plot_map(v, title, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.4, 7.2))
    fx = factory.FACTORY + factory.FACTORY[:1]
    ax.plot([p[1] for p in fx], [p[0] for p in fx], color="#868e96", lw=1.5, ls="--", label="factory fence")
    for k, (n, e, r, h) in factory.TANKS.items():
        ax.add_patch(plt.Circle((e, n), r, color="#adb5bd"))
        ax.text(e, n, k, ha="center", va="center", fontsize=10, weight="bold")
    ax.plot(0, 0, marker="s", ms=10, color="#2b8a3e")
    ax.text(4, -6, "port", fontsize=9)
    seg = []
    last = None
    for t, n, e, alt, mode, _ in v.track:
        if alt < 0.5 and mode not in (MODES["LAND"],):
            continue
        if mode != last and seg:
            ax.plot([p[1] for p in seg], [p[0] for p in seg], color=COLORS.get(last, "#495057"), lw=1.6)
            seg = seg[-1:]
        seg.append((n, e))
        last = mode
    if seg:
        ax.plot([p[1] for p in seg], [p[0] for p in seg], color=COLORS.get(last, "#495057"), lw=1.6)
    if v.photo_ne:
        ax.plot([p[1] for p in v.photo_ne], [p[0] for p in v.photo_ne], "o", ms=4, color="#e8590c",
                mfc="white", label=f"photos ({len(v.photo_ne)})")
    for mode, c in COLORS.items():
        if any(r[4] == mode for r in v.track):
            ax.plot([], [], color=c, lw=2, label=MODE_NAMES[mode])
    ax.set_aspect("equal")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title(title)
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_battery(runs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for label, v, color in runs:
        t = [r[0] for r in v.track]
        left = [100 * (CAP - r[5]) / CAP for r in v.track]
        a1.plot(t, left, color=color, label=label)
        a2.plot(t, [math.hypot(r[1], r[2]) for r in v.track], color=color, label=label)
        # where the return started, and how much was left after landing
        start = next((r for r in v.track if r[4] in (MODES["GEESE"], MODES["RTL"])), None)
        if start:
            for a in (a1, a2):
                a.axvline(start[0], color=color, ls=":", lw=1)
            a1.annotate(f"return\n{start[0]:.0f} s", (start[0], 100 * (CAP - start[5]) / CAP),
                        xytext=(-55, 25), textcoords="offset points", color=color, fontsize=8,
                        arrowprops=dict(arrowstyle="->", color=color))
        a1.annotate(f"landed: {left[-1]:.1f} % left", (t[-1], left[-1]),
                    xytext=(-110, -18 if left[-1] > 10 else 10),
                    textcoords="offset points", color=color, fontsize=9, weight="bold")
    a1.axhline(20, color="#c92a2a", ls="--", lw=1)
    a1.text(2, 21.5, "reserve 20 %", color="#c92a2a", fontsize=8)
    a1.set_ylabel("battery left (%)")
    a1.set_ylim(-5, 105)
    a2.set_ylabel("distance from port (m)")
    a2.set_xlabel("time (s)")
    a1.set_title("Battery return: GEESE forecast vs fixed 20 % rule")
    a1.legend(fontsize=8, loc="upper right")
    for a in (a1, a2):
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ---------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenarios", nargs="*", default=list(SCENARIOS))
    ap.add_argument("--speedup", type=int, default=10)
    args = ap.parse_args()
    RESULTS.mkdir(exist_ok=True)
    all_res, vehicles = [], {}
    for name in args.scenarios:
        fn, overrides, title = SCENARIOS[name]
        print(f"\n=== {name}: {title}")
        proc = sim.start_sitl(HERE / "runs" / name, args.speedup, overrides)
        res = []
        v = None
        t_wall = time.time()
        try:
            v = sim.Vehicle()
            fn(v, res, args.speedup)
        except Exception as exc:  # noqa: BLE001 - report every failure as a test result
            check(res, "scenario ran to the end", False, f"{type(exc).__name__}: {exc}")
        finally:
            proc.terminate()
            proc.wait(timeout=10)
        print(f"    ({time.time() - t_wall:.0f} s wall)")
        if v is not None:
            vehicles[name] = v
            plot_map(v, title, RESULTS / f"map_{name}.png")
        all_res.append((name, title, res))

    if "battery" in vehicles and "fixed20" in vehicles:
        plot_battery([("GEESE battery forecast", vehicles["battery"], "#e8590c"),
                      ("stock: RTL at 20 % left", vehicles["fixed20"], "#7048e8")],
                     RESULTS / "battery_compare.png")

    lines = ["# Geese SITL test results", "", f"speedup {args.speedup}x, ArduCopter SITL + scripts/geese.lua", ""]
    failed = 0
    for name, title, res in all_res:
        lines.append(f"## {name}: {title}")
        lines.append("")
        lines.append("| check | result | detail |")
        lines.append("|---|---|---|")
        for check_name, ok, detail in res:
            failed += 0 if ok else 1
            lines.append(f"| {check_name} | {'PASS' if ok else '**FAIL**'} | {detail} |")
        lines.append(f"\n![{name}](map_{name}.png)\n")
    if "battery" in vehicles and "fixed20" in vehicles:
        lines.append("## Battery: forecast vs fixed 20 % rule\n\n![battery](battery_compare.png)\n")
    (RESULTS / "summary.md").write_text("\n".join(lines))
    print(f"\n{'ALL PASS' if failed == 0 else f'{failed} check(s) FAILED'} -> {RESULTS / 'summary.md'}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
