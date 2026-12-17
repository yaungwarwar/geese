#!/usr/bin/env python3
"""Demo flight in the Gazebo factory world: the project's "smoke at tank B" scenario, then home.

Start the world first (bash gazebo/run.sh), then:
    python3 gazebo/fly.py [--tank A|B]
  1. upload the patrol, arm, AUTO: one full lap of the fence at 30 m
  2. smoke on the tank in Gazebo (particle emitter) + the alarm (GEESE_SMOKE = 2): GEESE climbs, flies over,
     circles 2 laps at 25 m taking 16 photos, then the patrol resumes in AUTO
  3. RTL: back to the port and land
Uses sim.Vehicle and the checks from test_geese.py. Writes runs/gazebo/flight.json. Exit 0 = every check passed.
The battery scenarios are not flown here: SITL reports no current draw on the Gazebo (JSON) backend,
so they stay in test_geese.py.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
import factory  # noqa: E402
import sim  # noqa: E402
import test_geese  # noqa: E402
from sim import MODES, MODE_NAMES  # noqa: E402


def gz_smoke(tank, on):
    cmd = ["gz", "topic", "-t", f"/geese/smoke/{tank}", "-m", "gz.msgs.ParticleEmitter",
           "-p", f"emitting: {{data: {'true' if on else 'false'}}}"]
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=30).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def geese_loaded(v, timeout_wall=90):
    """geese.lua registers its GEESE_ parameters when it loads (its 'loaded' message may come before we connect)"""
    end = time.time() + timeout_wall
    while time.time() < end:
        v.m.mav.param_request_read_send(v.m.target_system, 1, b"GEESE_ENABLE", -1)
        t = time.time() + 1.0
        while time.time() < t:
            msg = v.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
            v.pump(0.01)
            if msg and msg.param_id == "GEESE_ENABLE":
                return msg.param_value
    raise TimeoutError("geese.lua not loaded (no GEESE_ENABLE parameter): is SCR_ENABLE 1?")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--tank", default="B", choices=sorted(factory.TANKS))
    a = ap.parse_args()
    out_dir = os.path.join(REPO, "runs", "gazebo")
    os.makedirs(out_dir, exist_ok=True)
    res = []
    v = sim.Vehicle(conn=a.url)
    out = {"tank": a.tank}
    try:
        print(f"GEESE_ENABLE = {geese_loaded(v):g} (geese.lua loaded)", flush=True)
        v.upload_mission()
        v.arm()
        v.set_mode("AUTO")
        v.command(sim.mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0)
        print("patrol started", flush=True)
        test_geese.wait_lap(v, 600)
        modes = {r[4] for r in v.track if r[3] > 5}
        test_geese.check(res, "one full lap in AUTO", modes == {MODES["AUTO"]},
                         f"modes in the air: {[MODE_NAMES.get(m, m) for m in modes]}")

        v.wait(lambda: v.seq == 3, 300, "second corner")
        n, e = factory.TANKS[a.tank][:2]
        test_geese.check(res, f"smoke on in Gazebo (tank {a.tank})", gz_smoke(a.tank, True), f"/geese/smoke/{a.tank}")
        t0 = v.t
        v.set_param("GEESE_SPOT_N", n)
        v.set_param("GEESE_SPOT_E", e)
        v.set_param("GEESE_SMOKE", 2)
        print(f"smoke alarm at tank {a.tank} (N{n:.0f} E{e:.0f})", flush=True)
        v.wait(lambda: v.mode == MODES["GEESE"], 30, "GEESE mode")
        test_geese.check(res, "alarm -> GEESE mode", True, f"after {v.t - t0:.1f} s")
        v.wait(lambda: v.text_seen("circling", t0), 180, "start of circling")
        t_orbit = v.t
        v.wait(lambda: v.text_seen("inspection done", t0), 400, "end of inspection")
        t_done = v.t
        v.wait(lambda: v.mode == MODES["AUTO"], 30, "back to AUTO")
        orbit = [r for r in v.track if t_orbit + 1 <= r[0] <= t_done]
        radii = [math.hypot(r[1] - n, r[2] - e) for r in orbit]
        alts = [r[3] for r in orbit]
        test_geese.check(res, "circle radius 15 m", bool(radii) and max(abs(r - 15) for r in radii) < 3,
                         f"{min(radii):.1f}-{max(radii):.1f} m over {t_done - t_orbit:.0f} s")
        test_geese.check(res, "inspection altitude 25 m", bool(alts) and max(abs(x - 25) for x in alts) < 2,
                         f"{min(alts):.1f}-{max(alts):.1f} m")
        test_geese.check(res, "photos (2 laps x 8)", v.photos == 16, f"{v.photos} camera triggers")
        clear = test_geese.tank_clearance(v)
        test_geese.check(res, "height above the tanks >= 10 m", clear >= 10, f"lowest {clear:.1f} m above a tank roof")
        seq0 = v.seq
        v.wait(lambda: v.seq != seq0, 300, "patrol continues")
        test_geese.check(res, "patrol resumed", True, f"mission item {seq0} -> {v.seq}")
        gz_smoke(a.tank, False)

        v.set_mode("RTL")
        d = test_geese.landed_at_port(v, 400)
        test_geese.check(res, "RTL lands at the port (<= 2 m)", d <= 2.0, f"{d:.2f} m from the port")
    except Exception as exc:  # noqa: BLE001 - report every failure as a check
        test_geese.check(res, "flight ran to the end", False, f"{type(exc).__name__}: {exc}")
    top = max((r[3] for r in v.track), default=0)
    test_geese.check(res, "stayed below the fence ceiling (FENCE_ALT_MAX 60 m)", top < 60, f"max {top:.1f} m")
    out.update(track=v.track, photos=v.photo_ne, texts=v.texts,
               checks=[{"name": nm, "ok": ok, "detail": dt} for nm, ok, dt in res])
    with open(os.path.join(out_dir, "flight.json"), "w") as f:
        json.dump(out, f)
    ok = all(c[1] for c in res)
    print("PASS" if ok else "FAIL", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
