#!/usr/bin/env python3
"""Gazebo world for the Geese Team factory patrol, generated from ../factory.py.

The layout comes from factory.py (read with ast, never executed): the drone port (= SITL home, the world
origin), the fence line, tanks A and B and the patrol loop. Everything else is scenery around that layout,
after the team's concept picture (drone port, tank yard = key monitoring area, main hall with a solar roof,
forest belt, river to the north, roads):
    gazebo/models/geese_factory/      static site model: textured meshes (OBJ) + simple collisions
    gazebo/worlds/geese_factory.sdf   the world, with the ArduPilot Gazebo iris (iris_with_gimbal) at the port
Frames: factory.py gives metres North / East of the port; Gazebo is ENU, so x = East, y = North.
Flight envelope kept free by design: every structure <= the tank height (20 m), i.e. below the patrol (30 m),
GEESE inspection (25 m) and return (35 m) altitudes; no building within 6 m of the port, no tree within 25 m.
Textures are generated here (seeded noise), so the world needs no downloaded images. Trees: Open Robotics
Oak tree / Pine Tree (CC0, gazebo/models/). Smoke: gz-sim particle emitters on the tank roofs, off until on:
    gz topic -t /geese/smoke/B -m gz.msgs.ParticleEmitter -p 'emitting: {data: true}'
Deterministic: running it twice writes identical files. Needs numpy.
    python3 gazebo/make_world.py
"""
import ast
import hashlib
import math
import os
import shutil
import struct
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GEESE = os.path.dirname(HERE)                       # the repo root: factory.py
OUT = os.path.join(HERE, "models", "geese_factory")
WORLD = os.path.join(HERE, "worlds", "geese_factory.sdf")
URI = "model://geese_factory"
MAX_STRUCT_H = 20.0   # = tank height in factory.py: nothing taller (flight envelope above)


# ------------------------------------------------------------------ layout from factory.py
def read_layout(path):
    want = {"HOME", "FACTORY", "TANKS", "PATROL", "PATROL_ALT"}
    out = {}
    for node in ast.parse(open(path).read()).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name) \
                and node.targets[0].id in want:
            out[node.targets[0].id] = ast.literal_eval(node.value)
    if want - set(out):
        sys.exit(f"{path}: missing {sorted(want - set(out))}")
    return out


# ------------------------------------------------------------------ textures (seeded, tileable)
def png(path, img):
    img = np.ascontiguousarray(np.clip(img, 0, 255).astype(np.uint8))
    h, w, c = img.shape
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, {3: 2, 4: 6}[c], 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def vnoise(rng, n, cells):
    g = rng.random((cells, cells))
    t = np.arange(n) * cells / n
    i0 = np.floor(t).astype(int)
    f = t - i0
    i1 = (i0 + 1) % cells
    f = f * f * (3 - 2 * f)
    fx, fy = f[None, :], f[:, None]
    return (g[i0][:, i0] * (1 - fx) + g[i0][:, i1] * fx) * (1 - fy) + (g[i1][:, i0] * (1 - fx) + g[i1][:, i1] * fx) * fy


def fbm(rng, n, base=4, octaves=5):
    s, amp, tot = 0.0, 1.0, 0.0
    for o in range(octaves):
        s = s + amp * vnoise(rng, n, min(base * 2 ** o, n))
        tot += amp
        amp *= 0.55
    return s / tot


def tint(rgb, field, k):
    return np.stack([255 * c * (1 + k * (field - 0.5)) for c in rgb], -1)


def textures():
    rng = np.random.default_rng(2026)
    n = 512
    t = {}
    g = fbm(rng, n, 4, 6)
    g2 = fbm(rng, n, 2, 3)[..., None]
    t["grass"] = (tint((0.27, 0.36, 0.16), g, 0.6) * (1 - 0.35 * g2) + 0.35 * g2 * np.array([120, 112, 70])) \
        * (0.9 + 0.2 * (rng.random((n, n, 1)) > 0.5))
    t["asphalt"] = tint((0.23, 0.23, 0.24), fbm(rng, n, 8, 5), 0.5) + 25 * (rng.random((n, n, 1)) > 0.985)
    c = tint((0.63, 0.62, 0.60), fbm(rng, n, 6, 5), 0.35)
    c[:3, :], c[:, :3] = c[:3, :] * 0.55, c[:, :3] * 0.55          # slab joints at the tile edges
    t["concrete"] = c
    f = np.ones((n, n, 1)) * np.array([212, 205, 190]) * (0.95 + 0.1 * fbm(rng, n, 8, 3)[..., None])
    win = np.array([46, 62, 80]) * (0.8 + 0.5 * np.linspace(0, 1, n)[:, None, None]) * np.ones((1, n, 1))
    f[int(n * .28):int(n * .72), int(n * .12):int(n * .88)] = win[int(n * .28):int(n * .72), int(n * .12):int(n * .88)]
    f[int(n * .28):int(n * .72), n // 2 - 3:n // 2 + 3] = 170                       # window mullion
    f[int(n * .90):, :] *= 0.8                                                       # floor band
    t["facade"] = f
    x = np.arange(n)
    rib = 0.88 + 0.12 * np.cos(2 * np.pi * x / 32)
    t["cladding"] = np.ones((n, n, 1)) * np.array([196, 200, 204]) * rib[None, :, None] \
        * (0.96 + 0.08 * fbm(rng, n, 8, 3)[..., None])
    t["roof"] = tint((0.52, 0.53, 0.54), fbm(rng, n, 8, 5), 0.3)
    s = np.ones((n, n // 2, 3)) * np.array([22, 34, 70])                            # one 1 x 2 m panel
    s[::n // 12, :], s[:, ::n // 12] = 150, 150                                     # cell grid (6 x 12)
    s[:6, :], s[-6:, :], s[:, :6], s[:, -6:] = 190, 190, 190, 190                    # frame
    t["solar"] = s * (0.9 + 0.2 * fbm(rng, n, 4, 2)[:, :n // 2, None])
    w = fbm(rng, n, 4, 6)
    t["water"] = tint((0.16, 0.30, 0.36), w, 0.6) + 40 * (np.sin(2 * np.pi * (x[None, :] / 64 + 2 * w)) > 0.97)[..., None]
    rows = 0.75 + 0.25 * np.sin(2 * np.pi * x / 21.3)[None, :]
    t["field"] = tint((0.42, 0.45, 0.20), fbm(rng, n, 6, 5), 0.5) * rows[..., None]
    r = tint((0.23, 0.23, 0.24), fbm(rng, n, 8, 5), 0.5)                            # road: u along, v across
    r[int(n * .48):int(n * .52), :n // 2] = 225                                      # centre dash
    r[int(n * .05):int(n * .07), :], r[int(n * .93):int(n * .95), :] = 220, 220      # edge lines
    t["road"] = r
    p = tint((0.25, 0.25, 0.26), fbm(rng, n, 8, 5), 0.5)                            # parking: bays 2.5 m (u)
    p[:, :8] = 220
    p[:8, :] = 220
    t["parking"] = p
    yy, xx = np.mgrid[0:n, 0:n] / (n - 1) * 2 - 1
    rr = np.hypot(xx, yy)
    h = tint((0.55, 0.56, 0.57), fbm(rng, n, 8, 4), 0.25)                           # helipad 8 x 8 m
    h[(rr > 0.78) & (rr < 0.88)] = (235, 190, 20)
    hb = (np.abs(yy) < 0.42) & ((np.abs(xx + 0.28) < 0.07) | (np.abs(xx - 0.28) < 0.07) | (np.abs(xx) < 0.28) & (np.abs(yy) < 0.06))
    h[hb] = (240, 240, 240)
    h[(np.abs(xx) > 0.97) | (np.abs(yy) > 0.97)] = (235, 190, 20)
    t["helipad"] = h
    m = 128
    yy, xx = np.mgrid[0:m, 0:m] / (m - 1) * 2 - 1
    a = np.exp(-3.0 * (xx ** 2 + yy ** 2)) * (0.6 + 0.4 * fbm(rng, m, 4, 4))
    t["smoke"] = np.dstack([np.full((m, m), 140.0)] * 3 + [255 * np.clip(a * (np.hypot(xx, yy) < 1), 0, 1)])
    return t


# ------------------------------------------------------------------ meshes
class Obj:
    def __init__(self):
        self.v, self.vt, self.vn, self.f = [], [], [], []

    def quad(self, pts, uvs, normal):
        b, bt = len(self.v), len(self.vt)
        self.v += pts
        self.vt += uvs
        self.vn.append(normal)
        k = len(self.vn)
        self.f.append(" ".join(f"{b + i + 1}/{bt + i + 1}/{k}" for i in range(4)))

    def flat(self, x0, y0, x1, y1, z, tu, tv):
        p = [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]
        self.quad(p, [(x / tu, y / tv) for x, y, _ in p], (0, 0, 1))

    def strip(self, a0, a1, c, w, z, tile, along_x):
        """road-like quad: u along its length (tile m), v 0..1 across"""
        if along_x:
            p = [(a0, c - w / 2, z), (a1, c - w / 2, z), (a1, c + w / 2, z), (a0, c + w / 2, z)]
            uv = [(a0 / tile, 0), (a1 / tile, 0), (a1 / tile, 1), (a0 / tile, 1)]
        else:
            p = [(c + w / 2, a0, z), (c + w / 2, a1, z), (c - w / 2, a1, z), (c - w / 2, a0, z)]
            uv = [(a0 / tile, 0), (a1 / tile, 0), (a1 / tile, 1), (a0 / tile, 1)]
        self.quad(p, uv, (0, 0, 1))

    def walls(self, x0, y0, x1, y1, z0, z1, tu, tv):
        faces = [([(x0, y0), (x1, y0)], (0, -1, 0)), ([(x1, y0), (x1, y1)], (1, 0, 0)),
                 ([(x1, y1), (x0, y1)], (0, 1, 0)), ([(x0, y1), (x0, y0)], (-1, 0, 0))]
        for (a, b), nrm in faces:
            ln = math.hypot(b[0] - a[0], b[1] - a[1])
            p = [(a[0], a[1], z0), (b[0], b[1], z0), (b[0], b[1], z1), (a[0], a[1], z1)]
            self.quad(p, [(0, 0), (ln / tu, 0), (ln / tu, (z1 - z0) / tv), (0, (z1 - z0) / tv)], nrm)

    def box(self, x0, y0, x1, y1, z0, z1, tile=1.0):
        self.walls(x0, y0, x1, y1, z0, z1, tile, tile)
        self.flat(x0, y0, x1, y1, z1, tile, tile)

    def write(self, path):
        with open(path, "w") as f:
            f.write("# generated by scripts/worlds/geese_factory_world.py\n")
            f.writelines(f"v {x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in self.v)
            f.writelines(f"vt {u:.4f} {v:.4f}\n" for u, v in self.vt)
            f.writelines(f"vn {x} {y} {z}\n" for x, y, z in self.vn)
            f.writelines(f"f {s}\n" for s in self.f)


# ------------------------------------------------------------------ site design (ENU: x = East, y = North)
def design(L):
    (n0, e0), (n1, e1) = [(min(p[0] for p in L["FACTORY"]), min(p[1] for p in L["FACTORY"])),
                          (max(p[0] for p in L["FACTORY"]), max(p[1] for p in L["FACTORY"]))]
    fence = (e0, n0, e1, n1)                         # x0, y0, x1, y1
    tanks = {k: (e, n, r, h) for k, (n, e, r, h) in L["TANKS"].items()}
    th = max(h for *_, h in tanks.values())
    if th > MAX_STRUCT_H + 1e-6:
        sys.exit(f"tank height {th} m > {MAX_STRUCT_H} m: the scenery limit assumes 20 m tanks")
    # buildings: name, (x0, y0, x1, y1), height, wall texture, wall tile (u, v)
    bld = [
        ("main_hall", (2, 52, 42, 100), 14.0, "cladding", (4, 4)),
        ("office", (-46, 36, -26, 54), 11.0, "facade", (3.6, 3.6)),
        ("warehouse_1", (-46, 104, -24, 120), 9.0, "cladding", (4, 4)),
        ("warehouse_2", (-46, 124, -24, 140), 9.0, "cladding", (4, 4)),
        ("process_1", (-46, 64, -34, 76), 12.0, "cladding", (4, 4)),
        ("process_2", (-46, 82, -36, 96), 8.0, "cladding", (4, 4)),
        ("substation", (28, 104, 41, 112), 3.5, "cladding", (4, 4)),
        ("port_station", (-15, -7, -8, 1), 4.0, "cladding", (4, 4)),
        ("gatehouse", (10, 24, 14, 28), 3.2, "facade", (3.6, 3.6)),
    ]
    cyl = [  # name, x, y, radius, height, rgb (small tanks, process columns)
        ("tank_b2", 8, 124, 3.5, 9, (0.85, 0.85, 0.82)), ("tank_b3", 36, 124, 3.5, 9, (0.85, 0.85, 0.82)),
        ("tank_b4", 8, 156, 3.5, 9, (0.85, 0.85, 0.82)), ("tank_b5", 36, 156, 3.5, 9, (0.85, 0.85, 0.82)),
        ("column_1", -31, 68, 1.4, 16, (0.75, 0.76, 0.78)), ("column_2", -31, 73, 1.0, 13, (0.75, 0.76, 0.78)),
        ("silo_1", -30, 100, 2.5, 12, (0.80, 0.80, 0.78)),
    ]
    yard = (2, 116, 42, 166)                          # tank yard B: bund wall, red monitoring-zone marking
    stack = (-16.0, 152.0, 1.3, 20.0)                  # x, y, r, h: red/white chimney
    # pipe runs at 6 m: (x0, y0, x1, y1, radius)
    pipes = [(-12, 79, 2, 79, 0.35), (-12, 81.5, 2, 81.5, 0.25), (20, 100, 20, 117, 0.35), (22, 100, 22, 117, 0.25),
             (-34, 70, -28, 77, 0.25)]
    trucks = [(10 + 9 * i, 38.5) for i in range(3)]   # trailer x centre, y of the rear (at the dock, facing south)
    cars = [(-20.75 + 2.5 * i, 36.6 + 4.9 * j) for i in range(7) for j in range(2) if (i * 3 + j) % 4 != 1]
    # checks: inside the fence, clear of the tanks, below the flight envelope, away from the port
    for name, (x0, y0, x1, y1), h, *_ in bld:
        inside = e0 <= x0 and x1 <= e1 and n0 <= y0 and y1 <= n1
        if name not in ("port_station", "gatehouse") and not inside:
            sys.exit(f"{name} outside the fence {fence}")
        for k, (tx, ty, r, _h) in tanks.items():
            dx = max(x0 - tx, 0, tx - x1)
            dy = max(y0 - ty, 0, ty - y1)
            if math.hypot(dx, dy) < r + 3:
                sys.exit(f"{name} within 3 m of tank {k}: factory.py layout changed, move the scenery")
        if h > MAX_STRUCT_H:
            sys.exit(f"{name} taller than {MAX_STRUCT_H} m")
        dx, dy = max(x0, 0, -x1), max(y0, 0, -y1)
        if math.hypot(dx, dy) < 6:
            sys.exit(f"{name} within 6 m of the port")
    for name, x, y, r, h, _ in cyl:
        for k, (tx, ty, tr, _h) in tanks.items():
            if math.hypot(x - tx, y - ty) < r + tr + 3:
                sys.exit(f"{name} within 3 m of tank {k}")
    return dict(fence=fence, tanks=tanks, bld=bld, cyl=cyl, yard=yard, stack=stack, pipes=pipes,
                trucks=trucks, cars=cars)


def trees(D):
    """forest belts outside the patrol loop, seeded"""
    rng = np.random.default_rng(22)
    x0, y0, x1, y1 = D["fence"]
    spots = []
    for xc in (x0 - 34, x0 - 24, x1 + 24, x1 + 34):                 # west / east belts
        for y in np.arange(-6, y1 + 46, 9.0):
            spots.append((xc, y))
    for yc in (y1 + 30, y1 + 40):                                    # north belt (south of the river)
        for x in np.arange(x0 - 14, x1 + 15, 9.0):
            spots.append((x, yc))
    for x in np.arange(-150, 151, 14.0):                             # far bank of the river
        spots.append((x, y1 + 110))
    for x, y in ((-40, -45), (-31, -48), (-48, -52), (35, -44), (44, -50), (27, -52), (-62, -8), (62, -6)):
        spots.append((x, y))                                         # small groups south of the road
    out = []
    for i, (x, y) in enumerate(spots):
        x += rng.uniform(-2.5, 2.5)
        y += rng.uniform(-2.5, 2.5)
        kind = "oak_tree" if rng.random() < 0.65 else "pine_tree"
        yaw = rng.uniform(0, 2 * math.pi)
        if math.hypot(x, y) < 25 or abs(y + 26) < 9 or abs(x + 96) < 9:   # port, south road, west road
            continue
        out.append((kind, x, y, yaw))
    return out


# ------------------------------------------------------------------ SDF pieces
def mat_tex(tex, rough=0.9, metal=0.0):
    return (f"<material><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular><pbr><metal>"
            f"<albedo_map>{URI}/materials/textures/{tex}.png</albedo_map><roughness>{rough}</roughness>"
            f"<metalness>{metal}</metalness></metal></pbr></material>")


def mat_rgb(rgb, rough=0.6, metal=0.0, alpha=None):
    c = " ".join(f"{v:.3f}" for v in rgb)
    return (f"<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.1 0.1 0.1 1</specular>"
            f"<pbr><metal><roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr></material>"
            + (f"<transparency>{alpha}</transparency>" if alpha is not None else ""))


def vis_mesh(name, tex, shadows=False, **kw):
    return (f'        <visual name="{name}"><cast_shadows>{str(shadows).lower()}</cast_shadows>'
            f"<geometry><mesh><uri>{URI}/meshes/{name}.obj</uri></mesh></geometry>{mat_tex(tex, **kw)}</visual>\n")


def box_xml(name, x0, y0, x1, y1, z0, z1, rgb=None, collide=True, visual=True, yaw=0.0, **kw):
    pose = f"<pose>{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} {(z0 + z1) / 2:.3f} 0 0 {yaw:.4f}</pose>"
    geo = f"<geometry><box><size>{x1 - x0:.3f} {y1 - y0:.3f} {z1 - z0:.3f}</size></box></geometry>"
    s = ""
    if collide:
        s += f'        <collision name="c_{name}">{pose}{geo}</collision>\n'
    if visual:
        s += f'        <visual name="v_{name}">{pose}{geo}{mat_rgb(rgb, **kw)}</visual>\n'
    return s


def cyl_xml(name, x, y, z0, r, h, rgb, collide=True, roll=0.0, pitch=0.0, yaw=0.0, **kw):
    pose = f"<pose>{x:.3f} {y:.3f} {z0 + h / 2:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>"
    geo = f"<geometry><cylinder><radius>{r}</radius><length>{h:.3f}</length></cylinder></geometry>"
    s = f'        <collision name="c_{name}">{pose}{geo}</collision>\n' if collide else ""
    return s + f'        <visual name="v_{name}">{pose}{geo}{mat_rgb(rgb, **kw)}</visual>\n'


def site_model(D):
    """meshes + model.sdf of the static site"""
    x0, y0, x1, y1 = D["fence"]
    m = {k: Obj() for k in ("grass", "field", "water", "concrete", "asphalt", "road", "parking", "helipad",
                            "cladding", "facade", "roof", "solar")}
    # ground layers (z steps of 2 cm against z-fighting); world ground plane collision is at z = 0
    m["grass"].flat(-320, -320, 320, 320, 0.0, 8, 8)
    for fx0, fy0, fx1, fy1 in ((100, -120, 220, -40), (100, -30, 220, 60), (100, 70, 220, 180), (-220, -120, -110, -40),
                               (-220, -30, -110, 80)):
        m["field"].flat(fx0, fy0, fx1, fy1, 0.02, 10, 10)
    m["water"].flat(-320, y1 + 58, 320, y1 + 98, 0.04, 25, 25)
    m["concrete"].flat(x0 + 1, y0 + 1, x1 - 1, y1 - 1, 0.04, 5, 5)                    # factory yard
    m["concrete"].flat(-18, -12, 16, 12, 0.04, 5, 5)                                  # drone port apron
    m["road"].strip(-320, 320, -26, 8, 0.06, 12, True)                                # public roads
    m["road"].strip(-320, 320, -96, 8, 0.07, 12, False)
    m["asphalt"].flat(1, 12, 8, y0 + 1, 0.06, 6, 6)                                   # port -> gate
    m["asphalt"].flat(-3, -22, 3, -12, 0.06, 6, 6)                                    # port -> road
    m["asphalt"].flat(x0 + 1, y0 + 1, x1 - 1, y0 + 14, 0.08, 6, 6)                     # internal ring road
    m["asphalt"].flat(x0 + 1, y1 - 9, x1 - 1, y1 - 1, 0.08, 6, 6)
    m["asphalt"].flat(-10, y0 + 14, -3, y1 - 9, 0.08, 6, 6)
    m["asphalt"].flat(x1 - 7, y0 + 14, x1 - 1, y1 - 9, 0.08, 6, 6)
    m["parking"].flat(-22, 34, -2, 44, 0.10, 2.5, 10)
    m["helipad"].flat(-4, -4, 4, 4, 0.12, 8, 8)
    m["helipad"].vt[-4:] = [(0, 0), (1, 0), (1, 1), (0, 1)]
    for name, (bx0, by0, bx1, by1), h, wt, (tu, tv) in D["bld"]:
        m[wt].walls(bx0, by0, bx1, by1, 0, h, tu, tv)
        m["roof"].flat(bx0, by0, bx1, by1, h, 6, 6)
    bx0, by0, bx1, by1 = D["bld"][0][1]                                              # solar rows on the hall
    hh = D["bld"][0][2]
    for y in np.arange(by0 + 2, by1 - 3, 3.0):
        m["solar"].flat(bx0 + 2, y, bx1 - 2, y + 2, hh + 0.25, 1, 2)
    os.makedirs(os.path.join(OUT, "meshes"))
    for k, o in m.items():
        o.write(os.path.join(OUT, "meshes", f"{k}.obj"))

    v = ""
    for k, kw in (("grass", {}), ("field", {}), ("water", {"rough": 0.15}), ("concrete", {}), ("asphalt", {}),
                  ("road", {}), ("parking", {}), ("helipad", {}), ("roof", {}), ("solar", {"rough": 0.3, "metal": 0.2})):
        v += vis_mesh(k, k, **kw)
    v += vis_mesh("cladding", "cladding", shadows=True, rough=0.5, metal=0.3)
    v += vis_mesh("facade", "facade", shadows=True)
    c = ""
    # building collisions (boxes) + dock doors on the hall's south face
    for name, (bx0, by0, bx1, by1), h, *_ in D["bld"]:
        c += box_xml(name, bx0, by0, bx1, by1, 0, h, visual=False)
    hall_y0 = D["bld"][0][1][1]
    for i in range(4):
        v += box_xml(f"dock_{i}", 8 + 9 * i, hall_y0 - 0.05, 12 + 9 * i, hall_y0 + 0.02, 0, 4.2, (0.25, 0.28, 0.32),
                     collide=False)
    # tanks A / B (factory.py) and the small ones
    for k, (tx, ty, r, h) in D["tanks"].items():
        c += cyl_xml(f"tank_{k.lower()}", tx, ty, 0, r, h, (0.90, 0.90, 0.87), rough=0.4, metal=0.5)
        c += cyl_xml(f"tank_{k.lower()}_ring", tx, ty, h - 0.9, r + 0.15, 0.6, (0.55, 0.57, 0.60), collide=False)
        c += box_xml(f"tank_{k.lower()}_ladder", tx + r, ty - 0.4, tx + r + 0.5, ty + 0.4, 0, h, (0.4, 0.4, 0.42),
                     collide=False)
    for name, x, y, r, h, rgb in D["cyl"]:
        c += cyl_xml(name, x, y, 0, r, h, rgb, rough=0.4, metal=0.4)
    # tank yard B: bund wall + red key-monitoring-zone marking on the ground
    yx0, yy0, yx1, yy1 = D["yard"]
    for nm, a in (("s", (yx0, yy0, yx1, yy0 + 0.4)), ("n", (yx0, yy1 - 0.4, yx1, yy1)),
                  ("w", (yx0, yy0, yx0 + 0.4, yy1)), ("e", (yx1 - 0.4, yy0, yx1, yy1))):
        c += box_xml(f"bund_{nm}", *a[:2], *a[2:], 0, 1.2, (0.62, 0.61, 0.58))
    for nm, a in (("s", (yx0 - 1.5, yy0 - 1.5, yx1 + 1.5, yy0 - 0.8)), ("n", (yx0 - 1.5, yy1 + 0.8, yx1 + 1.5, yy1 + 1.5)),
                  ("w", (yx0 - 1.5, yy0 - 1.5, yx0 - 0.8, yy1 + 1.5)), ("e", (yx1 + 0.8, yy0 - 1.5, yx1 + 1.5, yy1 + 1.5))):
        v += box_xml(f"zone_{nm}", *a[:2], *a[2:], 0.12, 0.14, (0.80, 0.10, 0.08), collide=False)
    # chimney: red / white bands
    sx, sy, sr, sh = D["stack"]
    c += f'        <collision name="c_stack"><pose>{sx} {sy} {sh / 2} 0 0 0</pose><geometry><cylinder><radius>{sr}</radius><length>{sh}</length></cylinder></geometry></collision>\n'
    for i in range(int(sh // 2)):
        v += cyl_xml(f"stack_{i}", sx, sy, 2 * i, sr, 2.0, (0.78, 0.12, 0.10) if i % 2 else (0.92, 0.92, 0.90), collide=False)
    # pipe runs at 6 m on supports
    for i, (px0, py0, px1, py1, pr) in enumerate(D["pipes"]):
        ln = math.hypot(px1 - px0, py1 - py0)
        yaw = math.atan2(py1 - py0, px1 - px0)
        c += (f'        <collision name="c_pipe_{i}"><pose>{(px0 + px1) / 2:.3f} {(py0 + py1) / 2:.3f} 6 0 1.5708 {yaw:.4f}</pose>'
              f'<geometry><cylinder><radius>{pr}</radius><length>{ln:.3f}</length></cylinder></geometry></collision>\n')
        v += (f'        <visual name="v_pipe_{i}"><pose>{(px0 + px1) / 2:.3f} {(py0 + py1) / 2:.3f} 6 0 1.5708 {yaw:.4f}</pose>'
              f'<geometry><cylinder><radius>{pr}</radius><length>{ln:.3f}</length></cylinder></geometry>'
              f'{mat_rgb((0.70, 0.62, 0.20), rough=0.5, metal=0.4)}</visual>\n')
        for j, f in enumerate((0.15, 0.85)):
            sx_, sy_ = px0 + f * (px1 - px0), py0 + f * (py1 - py0)
            c += box_xml(f"pipe_{i}_post_{j}", sx_ - 0.15, sy_ - 0.15, sx_ + 0.15, sy_ + 0.15, 0, 5.6, (0.35, 0.35, 0.37))
    # fence: posts every 3 m (visual), chain-link panels (see-through), collisions; gate gap on the south side
    gate = (0.0, 9.0)
    panels = [("s1", x0, y0, gate[0], y0), ("s2", gate[1], y0, x1, y0), ("e", x1, y0, x1, y1), ("n", x0, y1, x1, y1),
              ("w", x0, y0, x0, y1)]
    posts = Obj()
    for nm, ax, ay, bx, by in panels:
        lo_x, hi_x, lo_y, hi_y = min(ax, bx) - 0.03, max(ax, bx) + 0.03, min(ay, by) - 0.03, max(ay, by) + 0.03
        c += box_xml(f"fence_{nm}", lo_x, lo_y, hi_x, hi_y, 0, 2.4, visual=False)
        v += box_xml(f"fence_{nm}", lo_x, lo_y, hi_x, hi_y, 0.1, 2.4, (0.55, 0.58, 0.60), collide=False, alpha=0.65)
        ln = math.hypot(bx - ax, by - ay)
        for t in np.linspace(0, 1, max(int(ln // 3), 1) + 1):
            px, py = ax + t * (bx - ax), ay + t * (by - ay)
            posts.box(px - 0.05, py - 0.05, px + 0.05, py + 0.05, 0, 2.5)
    posts.write(os.path.join(OUT, "meshes", "fence_posts.obj"))
    v += (f'        <visual name="fence_posts"><geometry><mesh><uri>{URI}/meshes/fence_posts.obj</uri></mesh></geometry>'
          f'{mat_rgb((0.30, 0.32, 0.33), rough=0.5, metal=0.5)}</visual>\n')
    # trucks at the docks (trailer + cab), cars in the car park, a charging cabinet at the port
    for i, (tx, ty) in enumerate(D["trucks"]):
        c += box_xml(f"trailer_{i}", tx - 1.25, ty, tx + 1.25, ty + 12.5, 0.4, 4.0, (0.93, 0.93, 0.92))
        c += box_xml(f"cab_{i}", tx - 1.25, ty - 3.0, tx + 1.25, ty - 0.3, 0.4, 3.4,
                     [(0.15, 0.30, 0.65), (0.75, 0.15, 0.12), (0.92, 0.92, 0.92)][i % 3])
    for i, (cx, cy) in enumerate(D["cars"]):
        rgb = [(0.75, 0.75, 0.78), (0.10, 0.10, 0.12), (0.85, 0.85, 0.86), (0.55, 0.08, 0.08), (0.20, 0.30, 0.55)][i % 5]
        c += box_xml(f"car_{i}", cx - 0.9, cy - 2.2, cx + 0.9, cy + 2.2, 0.15, 1.45, rgb, rough=0.3, metal=0.6)
    c += box_xml("charger", -7.6, -3.0, -6.8, -1.6, 0, 1.6, (0.95, 0.95, 0.95))
    with open(os.path.join(OUT, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0" ?>
<!-- GENERATED by scripts/worlds/geese_factory_world.py. Do not edit.
     Geese Team factory site: layout (fence, tanks A/B, port) from the project's factory.py; scenery around it.
     ENU, origin = drone port (SITL home). Visuals: textured OBJ meshes (one per material) + primitives;
     collisions: boxes and cylinders only. -->
<sdf version="1.9">
  <model name="geese_factory">
    <static>true</static>
    <link name="site">
{v}{c}    </link>
  </model>
</sdf>
""")
    with open(os.path.join(OUT, "model.config"), "w") as f:
        f.write("""<?xml version="1.0" ?>
<model>
  <name>geese_factory</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Geese Team factory site (scripts/worlds/geese_factory_world.py).</description>
</model>
""")


def smoke_model(name, x, y, z):
    return f"""
    <!-- smoke on tank {name}: off until switched on (topic /geese/smoke/{name}, gz.msgs.ParticleEmitter) -->
    <model name="smoke_{name.lower()}">
      <static>true</static>
      <!-- an emitter emits along its x axis: pitched up, leaning a little to the east (wind) -->
      <pose>{x} {y} {z} 0 -1.3 0</pose>
      <link name="link">
        <particle_emitter name="smoke" type="box">
          <emitting>false</emitting>
          <size>3 3 0.5</size>
          <particle_size>2.5 2.5 2.5</particle_size>
          <lifetime>14</lifetime>
          <rate>25</rate>
          <min_velocity>1.2</min_velocity>
          <max_velocity>2.4</max_velocity>
          <scale_rate>0.9</scale_rate>
          <color_start>0.30 0.30 0.30 0.9</color_start>
          <color_end>0.75 0.75 0.75 0.0</color_end>
          <topic>/geese/smoke/{name}</topic>
          <material>
            <diffuse>0.7 0.7 0.7 1</diffuse>
            <pbr><metal><albedo_map>{URI}/materials/textures/smoke.png</albedo_map></metal></pbr>
          </material>
        </particle_emitter>
      </link>
    </model>
"""


def world(L, D, tr):
    lat, lon, alt, hdg = L["HOME"]
    out = [f"""<?xml version="1.0" ?>
<!-- GENERATED by gazebo/make_world.py from factory.py. Do not edit: change factory.py, then run the script.
     Geese Team factory (github.com/yaungwarwar/geese): layout from factory.py; origin = drone port = SITL home.
     Start SITL with the same home: {lat},{lon},{alt:g},{hdg:g} (sim_vehicle.py -l, see gazebo/README.md). -->
<sdf version="1.9">
  <world name="geese_factory">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.62 0.74 0.88 1</background>
      <sky></sky>
    </scene>

    <!-- = factory.py HOME (the drone port) -->
    <spherical_coordinates>
      <latitude_deg>{lat}</latitude_deg>
      <longitude_deg>{lon}</longitude_deg>
      <elevation>{alt:g}</elevation>
      <heading_deg>0</heading_deg>
      <surface_model>EARTH_WGS84</surface_model>
    </spherical_coordinates>

    <!-- sun: intensity 3, from the south-south-west -->
    <light type="directional" name="sun">
      <intensity>3</intensity>
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.8 0.8 0.8 1</specular>
      <attenuation><range>1000</range><constant>0.9</constant><linear>0.01</linear><quadratic>0.001</quadratic></attenuation>
      <direction>0.3 0.5 -0.8</direction>
    </light>

    <!-- ground: the only ground collision (the site's ground meshes are visual) -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>640 640</size></plane></geometry></collision>
      </link>
    </model>

    <include><uri>model://geese_factory</uri><name>geese_factory</name><pose>0 0 0 0 0 0</pose></include>
"""]
    for k, (tx, ty, r, h) in D["tanks"].items():
        out.append(smoke_model(k, tx, ty, h + 0.3))
    out.append(f"\n    <!-- forest belts: {len(tr)} trees (Open Robotics Oak tree / Pine Tree, CC0) -->\n")
    for i, (kind, x, y, yaw) in enumerate(tr):
        out.append(f"    <include><uri>model://{kind}</uri><name>tree_{i:03d}</name>"
                   f"<pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.3f}</pose></include>\n")
    out.append("""
    <!-- the drone: ArduPilot Gazebo iris with a gimbal camera (github.com/ArduPilot/ardupilot_gazebo),
         on the port facing north. SITL: sim_vehicle.py, frame gazebo-iris, model JSON (see gazebo/README.md) -->
    <include>
      <uri>model://iris_with_gimbal</uri>
      <name>iris_with_gimbal</name>
      <pose degrees="true">0 0 0.195 0 0 90</pose>
    </include>

  </world>
</sdf>
""")
    return "".join(out)


def main():
    src = os.path.join(GEESE, "factory.py")
    if not os.path.isfile(src):
        sys.exit(f"no {src}")
    L = read_layout(src)
    D = design(L)
    tr = trees(D)
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    os.makedirs(os.path.join(OUT, "materials", "textures"))
    for k, img in textures().items():
        png(os.path.join(OUT, "materials", "textures", f"{k}.png"), img)
    site_model(D)
    with open(os.path.join(OUT, "SOURCE.txt"), "w") as f:
        f.write(f"""Generated by gazebo/make_world.py from factory.py
(layout: fence {L['FACTORY']}, tanks {L['TANKS']}, home {L['HOME']}).
Textures: generated procedurally by the same script (seeded noise); no third-party images.
""")
    os.makedirs(os.path.dirname(WORLD), exist_ok=True)
    with open(WORLD, "w") as f:
        f.write(world(L, D, tr))
    h = hashlib.sha256()
    for root, _, files in sorted(os.walk(OUT)):
        for fn in sorted(files):
            h.update(open(os.path.join(root, fn), "rb").read())
    h.update(open(WORLD, "rb").read())
    print(f"wrote gazebo/models/geese_factory + gazebo/worlds/geese_factory.sdf: fence {D['fence']}, "
          f"tanks {', '.join(f'{k} ({x:g}, {y:g})' for k, (x, y, *_) in D['tanks'].items())}, {len(D['bld'])} buildings, "
          f"{len(tr)} trees; sha256 {h.hexdigest()[:16]}")


if __name__ == "__main__":
    main()
