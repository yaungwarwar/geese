#!/usr/bin/env python3
"""Live demo console for the Geese failsafe flight mode (SITL, real time).

  python3 geese_ctl.py                  # starts ArduCopter SITL + geese.lua, uploads the patrol
  python3 geese_ctl.py --speedup 3      # faster (the battery scenario takes ~6 min at 1x)
Then connect Mission Planner: TCP, 127.0.0.1, port 5762 (optional: load factory.kml as a map overlay).

Type commands and press Enter:
  start          arm and start the patrol (AUTO)
  smoke A|B      smoke alarm at Tank A / Tank B
  smoke here     smoke alarm at the drone's position
  gps off|on     simulate GPS loss near the steel tanks (stock EKF failsafe -> LAND)
  status         mode, position, battery
  quit
"""
import argparse
import select
import sys
from pathlib import Path

import factory
import sim
from sim import MODE_NAMES

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speedup", type=int, default=1)
    ap.add_argument("--connect", help="use a SITL that is already running (e.g. tcp:127.0.0.1:5760)")
    args = ap.parse_args()

    proc = None
    if not args.connect:
        print("Starting ArduCopter SITL (logs in runs/live/) ...")
        proc = sim.start_sitl(HERE / "runs" / "live", args.speedup)
    try:
        v = sim.Vehicle(args.connect or "tcp:127.0.0.1:5760")
        print("Waiting for geese.lua ...")
        v.wait(lambda: v.text_seen("GEESE: loaded"), 120, "geese.lua to load")
        v.upload_mission()
        print("\nReady. Mission Planner: TCP 127.0.0.1 port 5762.  Commands: start, smoke A|B|here, "
              "gps off|on, status, quit\n")
        while True:
            v.pump(0.05)
            if not select.select([sys.stdin], [], [], 0)[0]:
                continue
            words = sys.stdin.readline().strip().lower().split()
            if not words:
                continue
            cmd = words[0]
            try:
                if cmd == "quit":
                    break
                elif cmd == "start":
                    v.arm()
                    v.set_mode("AUTO")
                    v.command(300)   # MAV_CMD_MISSION_START
                    print("patrol started")
                elif cmd == "smoke" and len(words) == 2 and words[1] in ("a", "b"):
                    n, e = factory.TANKS[words[1].upper()][:2]
                    v.set_param("GEESE_SPOT_N", n)
                    v.set_param("GEESE_SPOT_E", e)
                    v.set_param("GEESE_SMOKE", 2)
                    print(f"smoke alarm sent: Tank {words[1].upper()}")
                elif cmd == "smoke" and len(words) == 2 and words[1] == "here":
                    v.set_param("GEESE_SMOKE", 1)
                    print("smoke alarm sent: here")
                elif cmd == "gps" and len(words) == 2 and words[1] in ("off", "on"):
                    v.set_param("SIM_GPS1_TYPE", 0 if words[1] == "off" else 1)
                    print(f"GPS {words[1]}")
                elif cmd == "status":
                    left = None if v.remaining_pct is None else v.remaining_pct
                    print(f"mode {MODE_NAMES.get(v.mode, v.mode)}, armed {v.armed}, "
                          f"N{v.n:.0f} E{v.e:.0f} alt {v.alt:.1f} m, battery {left} % ({v.used_mah:.0f} mAh used)")
                else:
                    print("commands: start, smoke A|B|here, gps off|on, status, quit")
            except (RuntimeError, TimeoutError) as exc:
                print(f"error: {exc}")
    finally:
        if proc:
            proc.terminate()
            proc.wait(timeout=10)
            print("SITL stopped")


if __name__ == "__main__":
    main()
