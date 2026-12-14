#!/usr/bin/env python3
"""
sdf_to_map — build a Nav2 occupancy map (hospital.pgm + hospital.yaml)
directly from a Gazebo world .sdf, with no driving / SLAM needed.

Every box / cylinder / sphere collision whose height overlaps the robot's
height band is drawn as an obstacle. Mesh-only models (Fuel beds, carts,
people) can't be read exactly, so they are skipped and listed; Nav2's live
laser costmap still avoids them while driving. Moving nurses are skipped.

The map is in Gazebo WORLD coordinates, so locations from
config/emergency_spacious_locations.json can be used as-is
(set waypoints_in_world_frame: false).

Usage:
  ros2 run hospital_navigation sdf_to_map \
      --world ~/hospital-delivery-robot/worlds/emergency_two_nurses.sdf \
      --models ~/hospital-delivery-robot/models \
      --locations ~/hospital-delivery-robot/config/emergency_spacious_locations.json \
      --out ~/maps/hospital
Only needs the Python standard library.
"""
import argparse
import json
import math
import os
import struct
import xml.etree.ElementTree as ET
import zlib

# ------------------------------------------------------------ pose math
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def apply(T, v):
    R, t = T
    return [sum(R[i][k] * v[k] for k in range(3)) + t[i] for i in range(3)]


def compose(A, B):
    """world_T_child = A (parent in world) * B (child in parent)."""
    return matmul(A[0], B[0]), apply(A, B[1])


IDENTITY = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0])


def parse_pose(elem):
    if elem is None:
        return IDENTITY
    p = elem.find('pose')
    if p is None or not (p.text or '').strip():
        return IDENTITY
    v = [float(s) for s in p.text.split()]
    v += [0.0] * (6 - len(v))
    if p.get('degrees', 'false').lower() == 'true':
        v[3:] = [math.radians(a) for a in v[3:]]
    return rpy_matrix(v[3], v[4], v[5]), v[:3]


# ------------------------------------------------------- shape gathering
class Collector:
    def __init__(self, models_dir, z_min, z_max, skip_words):
        self.models_dir = models_dir
        self.z_min, self.z_max = z_min, z_max
        self.skip_words = skip_words
        self.polys = []      # list of [(x,y)...] convex footprints
        self.circles = []    # (x, y, r)
        self.skipped = {}    # model name -> reason
        self.drawn = set()

    def in_band(self, zs):
        return max(zs) >= self.z_min and min(zs) <= self.z_max

    def add_geometry(self, T, geom, owner):
        box = geom.find('box')
        cyl = geom.find('cylinder')
        sph = geom.find('sphere')
        if box is not None:
            sx, sy, sz = (float(s) for s in box.findtext('size', '1 1 1').split())
            corners = [apply(T, [dx * sx / 2, dy * sy / 2, dz * sz / 2])
                       for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
            if self.in_band([c[2] for c in corners]):
                self.polys.append(convex_hull([(c[0], c[1]) for c in corners]))
                self.drawn.add(owner)
            return True
        if cyl is not None or sph is not None:
            if cyl is not None:
                r = float(cyl.findtext('radius', '0.5'))
                h = float(cyl.findtext('length', '1')) / 2
            else:
                r = h = float(sph.findtext('radius', '0.5'))
            c = apply(T, [0, 0, 0])
            if self.in_band([c[2] - h, c[2] + h]):
                self.circles.append((c[0], c[1], r))
                self.drawn.add(owner)
            return True
        if geom.find('mesh') is not None:
            self.skipped.setdefault(owner, 'mesh geometry')
        return False

    def add_model(self, model, T_parent, name_prefix=''):
        name = name_prefix + model.get('name', '?')
        if any(w in name.lower() for w in self.skip_words):
            self.skipped[name] = 'ignored (moving nurse / ground)'
            return
        T_model = compose(T_parent, parse_pose(model))
        for link in model.findall('link'):
            T_link = compose(T_model, parse_pose(link))
            for col in link.findall('collision'):
                g = col.find('geometry')
                if g is not None:
                    self.add_geometry(compose(T_link, parse_pose(col)), g, name)
        for sub in model.findall('model'):
            self.add_model(sub, T_model, name + '::')
        for inc in model.findall('include'):
            self.add_include(inc, T_model, name + '::')

    def add_include(self, inc, T_parent, name_prefix=''):
        uri = (inc.findtext('uri') or '').strip()
        name = name_prefix + (inc.findtext('name') or uri.rstrip('/').split('/')[-1])
        if any(w in name.lower() for w in self.skip_words):
            self.skipped[name] = 'ignored (moving nurse / ground)'
            return
        sdf_path = self.resolve(uri)
        if sdf_path is None:
            self.skipped[name] = f'model not found locally ({uri})'
            return
        root = ET.parse(sdf_path).getroot()
        model = root.find('model')
        if model is None:
            self.skipped[name] = 'no <model> in included file'
            return
        T_inc = compose(T_parent, parse_pose(inc))
        # the included model's own <pose> is replaced by the include pose
        T_model_inv_free = T_inc
        for link in model.findall('link'):
            T_link = compose(T_model_inv_free, parse_pose(link))
            for col in link.findall('collision'):
                g = col.find('geometry')
                if g is not None:
                    self.add_geometry(compose(T_link, parse_pose(col)), g, name)
        for sub in model.findall('model'):
            self.add_model(sub, T_inc, name + '::')

    def resolve(self, uri):
        cands = []
        if uri.startswith('model://'):
            rel = uri[len('model://'):]
            if self.models_dir:
                cands.append(os.path.join(self.models_dir, rel))
        elif uri.startswith('file://'):
            cands.append(uri[len('file://'):])
        elif uri.startswith('http'):  # Fuel cache
            parts = uri.rstrip('/').split('/')
            if 'models' in parts:
                i = parts.index('models')
                owner, mname = parts[i - 1].lower(), parts[i + 1].lower()
                base = os.path.expanduser(
                    f'~/.gz/fuel/fuel.gazebosim.org/{owner}/models/{mname}')
                if os.path.isdir(base):
                    vers = sorted(os.listdir(base), key=lambda s: int(s) if s.isdigit() else 0)
                    if vers:
                        cands.append(os.path.join(base, vers[-1]))
        else:
            cands.append(uri)
        for c in cands:
            for f in ('model.sdf',):
                p = os.path.join(c, f) if os.path.isdir(c) else c
                if os.path.isfile(p):
                    return p
        return None


def convex_hull(pts):
    pts = sorted(set(pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


# ------------------------------------------------------------ rasterize
def rasterize(polys, circles, res, margin):
    xs = [p[0] for poly in polys for p in poly] + [c[0] - c[2] for c in circles] + [c[0] + c[2] for c in circles]
    ys = [p[1] for poly in polys for p in poly] + [c[1] - c[2] for c in circles] + [c[1] + c[2] for c in circles]
    if not xs:
        raise SystemExit('No box/cylinder obstacles found in the world — nothing to map.')
    x0, y0 = min(xs) - margin, min(ys) - margin
    w = int(math.ceil((max(xs) + margin - x0) / res))
    h = int(math.ceil((max(ys) + margin - y0) / res))
    grid = bytearray([254]) * (w * h)  # free

    def mark(ix, iy):
        if 0 <= ix < w and 0 <= iy < h:
            grid[(h - 1 - iy) * w + ix] = 0  # row 0 = top = max y

    for poly in polys:
        if len(poly) < 3:
            continue
        px = [p[0] for p in poly]
        py = [p[1] for p in poly]
        ix0, ix1 = int((min(px) - x0) / res), int((max(px) - x0) / res)
        iy0, iy1 = int((min(py) - y0) / res), int((max(py) - y0) / res)
        for iy in range(iy0, iy1 + 1):
            cy = y0 + (iy + 0.5) * res
            for ix in range(ix0, ix1 + 1):
                cx = x0 + (ix + 0.5) * res
                inside = True
                n = len(poly)
                for k in range(n):
                    ax, ay = poly[k]
                    bx, by = poly[(k + 1) % n]
                    if (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) < -1e-9:
                        inside = False
                        break
                # thin walls narrower than a cell: always mark the nearest cell
                if inside:
                    mark(ix, iy)
        # make sure very thin shapes still appear
        for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
            steps = max(1, int(math.hypot(bx - ax, by - ay) / (res / 2)))
            for s in range(steps + 1):
                t = s / steps
                mark(int((ax + t * (bx - ax) - x0) / res), int((ay + t * (by - ay) - y0) / res))
    for cx, cy, r in circles:
        for iy in range(int((cy - r - y0) / res), int((cy + r - y0) / res) + 1):
            for ix in range(int((cx - r - x0) / res), int((cx + r - x0) / res) + 1):
                if math.hypot(x0 + (ix + 0.5) * res - cx, y0 + (iy + 0.5) * res - cy) <= r + res / 2:
                    mark(ix, iy)
    # Block everything outside the building's outer extent, so the planner
    # can't route out through an exterior door and around the outside.
    bx0, bx1 = int((min(xs) - x0) / res), int((max(xs) - x0) / res)
    by0, by1 = int((min(ys) - y0) / res), int((max(ys) - y0) / res)
    for iy in range(h):
        for ix in range(w):
            if ix < bx0 or ix > bx1 or iy < by0 or iy > by1:
                mark(ix, iy)
    return grid, w, h, x0, y0


# --------------------------------------------------------------- output
def write_png(path, rgb, w, h):
    raw = b''.join(b'\x00' + bytes(rgb[y * w * 3:(y + 1) * w * 3]) for y in range(h))

    def chunk(t, d):
        c = struct.pack('>I', len(d)) + t + d
        return c + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', required=True)
    ap.add_argument('--models', default='')
    ap.add_argument('--locations', default='')
    ap.add_argument('--out', default=os.path.expanduser('~/maps/hospital'))
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--z-min', type=float, default=0.03, help='ignore shapes entirely below this (floor)')
    ap.add_argument('--z-max', type=float, default=0.35, help='ignore shapes entirely above this (overhangs)')
    ap.add_argument('--margin', type=float, default=1.0)
    ap.add_argument('--skip', default='route_nurse,rounds_nurse,ground_plane',
                    help='comma-separated words; models whose names contain them are ignored')
    a = ap.parse_args()

    world_path = os.path.expanduser(a.world)
    root = ET.parse(world_path).getroot()
    world = root.find('world') if root.tag != 'world' else root
    col = Collector(os.path.expanduser(a.models), a.z_min, a.z_max,
                    [w.strip().lower() for w in a.skip.split(',') if w.strip()])
    for m in world.findall('model'):
        col.add_model(m, IDENTITY)
    for inc in world.findall('include'):
        col.add_include(inc, IDENTITY)

    grid, w, h, x0, y0 = rasterize(col.polys, col.circles, a.resolution, a.margin)
    out = os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    with open(out + '.pgm', 'wb') as f:
        f.write(f'P5\n# generated from {os.path.basename(world_path)}\n{w} {h}\n255\n'.encode())
        f.write(bytes(grid))
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(out)}.pgm\nmode: trinary\n'
                f'resolution: {a.resolution}\norigin: [{x0:.3f}, {y0:.3f}, 0.0]\n'
                f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')

    # preview PNG with delivery locations as red dots, robot_start in green
    rgb = bytearray()
    for v in grid:
        rgb += bytes((v, v, v)) if v else b'\x20\x20\x20'
    if a.locations and os.path.exists(os.path.expanduser(a.locations)):
        locs = json.load(open(os.path.expanduser(a.locations)))
        for name, p in locs.items():
            ix, iy = int((p['x'] - x0) / a.resolution), int((p['y'] - y0) / a.resolution)
            color = (0, 170, 0) if 'start' in name else (220, 30, 30)
            hit = 'BLOCKED' if 0 <= ix < w and 0 <= iy < h and grid[(h - 1 - iy) * w + ix] == 0 else 'ok'
            print(f'  location {name:18s} x={p["x"]:6.2f} y={p["y"]:6.2f}  {hit}')
            for dy in range(-4, 5):
                for dx in range(-4, 5):
                    if dx * dx + dy * dy <= 16:
                        X, Y = ix + dx, h - 1 - (iy + dy)
                        if 0 <= X < w and 0 <= Y < h:
                            rgb[(Y * w + X) * 3:(Y * w + X) * 3 + 3] = bytes(color)
    write_png(out + '_preview.png', rgb, w, h)

    print(f'\nObstacles drawn: {len(col.polys)} boxes, {len(col.circles)} round shapes')
    for n in col.drawn:
        if col.skipped.get(n) == 'mesh geometry':
            del col.skipped[n]
    if col.skipped:
        print(f'Skipped {len(col.skipped)} models (Nav2 will still see these with the laser):')
        for n, why in sorted(col.skipped.items()):
            print(f'  - {n}: {why}')
    print(f'\nWrote {out}.pgm, {out}.yaml, {out}_preview.png  ({w}x{h} cells, {a.resolution} m/cell)')


if __name__ == '__main__':
    main()
