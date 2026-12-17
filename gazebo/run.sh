#!/usr/bin/env bash
# Geese factory world: Gazebo (Harmonic) + ArduCopter SITL with geese.lua, on the JSON backend.
#
#   bash gazebo/run.sh [--headless] [--no-wipe]
#
# Needs: Gazebo Harmonic, ardupilot_gazebo (its plugin and models on GZ_SIM_SYSTEM_PLUGIN_PATH and
# GZ_SIM_RESOURCE_PATH, as its README says), ArduCopter SITL (build/sitl/bin/arducopter) and pymavlink.
# ArduPilot is found as in sim.py: $ARDUPILOT, else an ardupilot/ folder in a parent folder, else ~/ardupilot.
#
# SITL waits for a ground station on TCP 5760: connect Mission Planner / QGroundControl there,
# or run the demo flight:  python3 gazebo/fly.py
# Ctrl-C (or closing Gazebo) stops both.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$HERE")"
HEADLESS=0
WIPE=1
for arg in "$@"; do
  case "$arg" in
    --headless) HEADLESS=1 ;;
    --no-wipe) WIPE=0 ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done

command -v gz > /dev/null || { echo "gz not found: install Gazebo Harmonic" >&2; exit 1; }
found=0
IFS=: read -ra dirs <<< "${GZ_SIM_RESOURCE_PATH:-}"
for d in "${dirs[@]}"; do [ -n "$d" ] && [ -d "$d/iris_with_gimbal" ] && found=1; done
if [ "$found" = 0 ]; then
  echo "model iris_with_gimbal not found: install ardupilot_gazebo (github.com/ArduPilot/ardupilot_gazebo) and" >&2
  echo "export GZ_SIM_RESOURCE_PATH=<ardupilot_gazebo>/models:<ardupilot_gazebo>/worlds:\$GZ_SIM_RESOURCE_PATH" >&2
  exit 1
fi
export GZ_SIM_RESOURCE_PATH="$HERE/models:$HERE/worlds:$GZ_SIM_RESOURCE_PATH"

AP="$(cd "$REPO" && python3 -c 'import sim; print(sim.ARDUPILOT)')"
BIN="$AP/build/sitl/bin/arducopter"
[ -x "$BIN" ] || { echo "no SITL binary at $BIN: build it (./waf configure --board sitl && ./waf copter) or set ARDUPILOT" >&2; exit 1; }
HOME_ARG="$(cd "$REPO" && python3 -c 'import factory; print(factory.HOME_ARG)')"

RUN="$REPO/runs/gazebo"                      # runs/ is in .gitignore
mkdir -p "$RUN"
[ -e "$RUN/scripts" ] || ln -s "$REPO/scripts" "$RUN/scripts"   # SITL loads Lua from <cwd>/scripts

GZ_ARGS=(-r -v 2 geese_factory.sdf)
[ "$HEADLESS" = 1 ] && GZ_ARGS=(-s --headless-rendering "${GZ_ARGS[@]}")
SITL_ARGS=(--model JSON -I0 --home "$HOME_ARG"
           --defaults "$AP/Tools/autotest/default_params/copter.parm,$AP/Tools/autotest/default_params/gazebo-iris.parm,$REPO/geese.parm")
[ "$WIPE" = 1 ] && SITL_ARGS+=(--wipe)

pids=()
# SITL quits only from its main loop: once Gazebo is gone it blocks waiting for physics and ignores
# INT / TERM, so stop asks first and then kills
stop() {
  trap - EXIT INT TERM
  kill -INT "${pids[@]}" 2> /dev/null || true
  for _ in 1 2 3 4 5 6; do kill -0 "${pids[@]}" 2> /dev/null || break; sleep 0.5; done
  kill -KILL "${pids[@]}" 2> /dev/null || true
  wait 2> /dev/null || true
}
trap stop EXIT INT TERM

gz sim "${GZ_ARGS[@]}" > "$RUN/gazebo.log" 2>&1 &
pids+=($!)
(cd "$RUN" && exec "$BIN" "${SITL_ARGS[@]}") > "$RUN/sitl.log" 2>&1 &
pids+=($!)

echo "Gazebo + SITL running (logs in runs/gazebo/). Home = drone port: $HOME_ARG"
echo "Connect a ground station to TCP 127.0.0.1:5760, or run: python3 gazebo/fly.py"
echo "Smoke you can see: gz topic -t /geese/smoke/B -m gz.msgs.ParticleEmitter -p 'emitting: {data: true}'"
echo "Ctrl-C to stop."
wait -n "${pids[@]}" || true
