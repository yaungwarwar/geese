#!/usr/bin/env python3
"""Virtual factory for the Geese Team demo: layout, patrol mission and a KML map overlay.

All positions are metres North / East of the drone port (= SITL home).
  python3 factory.py          -> writes patrol.waypoints (Mission Planner / MAVProxy) and factory.kml
"""
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent

# SITL home = drone port (ArduPilot's default SITL field, CMAC, Australia): lat, lon, alt AMSL (m), heading
HOME = (-35.363261, 149.165230, 584.0, 0.0)
HOME_ARG = ",".join(str(v) for v in HOME)

FACTORY = [(30, -50), (180, -50), (180, 50), (30, 50)]    # fence line of the factory, 150 m x 100 m
TANKS = {                                                 # name: (north, east, radius m, height m)
    "A": (80.0, -20.0, 8.0, 20.0),
    "B": (140.0, 25.0, 8.0, 20.0),
}
PATROL_ALT = 30.0                                         # m above the port: 10 m above the tanks
PATROL = [(20, -60), (190, -60), (190, 60), (20, 60)]     # 10 m outside the fence line


def ne_to_latlon(north, east):
    """Flat-earth offset from HOME (fine for a few hundred metres)."""
    lat0, lon0 = HOME[0], HOME[1]
    dlat = north / 6378137.0
    dlon = east / (6378137.0 * math.cos(math.radians(lat0)))
    return lat0 + math.degrees(dlat), lon0 + math.degrees(dlon)


def mission_items():
    """(command, p1..p4, north, east, alt) rows. Item 0 is home."""
    MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_TAKEOFF, MAV_CMD_DO_JUMP = 16, 22, 177
    rows = [(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, None, None, PATROL_ALT)]
    for n, e in PATROL:
        rows.append((MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, n, e, PATROL_ALT))
    rows.append((MAV_CMD_DO_JUMP, 2, -1, 0, 0, None, None, 0))   # back to the first corner, forever
    return rows


def write_waypoints(path=HERE / "patrol.waypoints"):
    lines = ["QGC WPL 110",
             f"0\t1\t0\t16\t0\t0\t0\t0\t{HOME[0]:.7f}\t{HOME[1]:.7f}\t{HOME[2]:.2f}\t1"]
    for i, (cmd, p1, p2, p3, p4, n, e, alt) in enumerate(mission_items(), start=1):
        frame = 3   # MAV_FRAME_GLOBAL_RELATIVE_ALT
        if n is None:
            lat = lon = 0.0
            if cmd == 177:
                frame = 2   # MAV_FRAME_MISSION
        else:
            lat, lon = ne_to_latlon(n, e)
        lines.append(f"{i}\t0\t{frame}\t{cmd}\t{p1}\t{p2}\t{p3}\t{p4}\t{lat:.7f}\t{lon:.7f}\t{alt:.2f}\t1")
    path.write_text("\n".join(lines) + "\n")
    return path


def circle(n, e, r, steps=24):
    return [(n + r * math.cos(2 * math.pi * k / steps), e + r * math.sin(2 * math.pi * k / steps))
            for k in range(steps + 1)]


def write_kml(path=HERE / "factory.kml"):
    def coords(points):
        return " ".join(f"{lon:.7f},{lat:.7f},0" for lat, lon in (ne_to_latlon(n, e) for n, e in points))

    marks = [("Factory", "ff00a5ff", FACTORY + FACTORY[:1])]
    marks += [(f"Tank {k}", "ff0000ff", circle(n, e, r)) for k, (n, e, r, _h) in TANKS.items()]
    marks += [("Drone port", "ff00ff00", circle(0, 0, 3, 12))]
    body = "".join(
        f"<Placemark><name>{name}</name><Style><LineStyle><color>{color}</color><width>3</width></LineStyle></Style>"
        f"<LineString><tessellate>1</tessellate><coordinates>{coords(pts)}</coordinates></LineString></Placemark>"
        for name, color, pts in marks)
    path.write_text('<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2">'
                    f"<Document><name>Geese factory</name>{body}</Document></kml>\n")
    return path


if __name__ == "__main__":
    print("wrote", write_waypoints())
    print("wrote", write_kml())
