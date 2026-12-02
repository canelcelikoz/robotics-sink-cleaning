"""
Sink path tool: open the probed sink mesh in a 3D window, draw cleaning paths on it,
compare them with a coverage score and save the best one (with a sponge orientation per point).

Input
  A probe file from Task_12 (data/probe/sink_mesh_*.json):
    - "surface" and "single" points  -> the mesh
    - "drain" points                 -> origin of the sink frame (average of all drain clicks)
    - "pivot" points                 -> ignored here
  or a mesh file (.ply / .stl / .obj / .vtk) with --mesh.

Run
  pip install pyvista scipy
  python sink_path_tool.py ../data/probe/sink_mesh_2026-12-02_14-30-00.json
  python sink_path_tool.py --demo                       # made-up sink, to try the tool
  python sink_path_tool.py FILE --faucet -215 0 150 18 120  # faucet cylinder: x y z radius height [mm, sink frame]

In the window
  hold P      draw: adds the surface point under the mouse (hold P and move the mouse)
  Z           undo the last 10 drawn points
  K           clear the current path
  N           keep the current path as a candidate and start a new one
  B           show the best candidate (highest coverage)
  O           save all candidates to <input>_paths.json
  H           show / hide help
  mouse       left drag = rotate, right drag / wheel = zoom, middle drag = pan

Frames and units
  Everything is in mm. Sink frame = robot base axes, origin at the drain
  (no rotation yet: AprilTags / a fitted sink frame can add that later).
  The saved file contains every path point in the sink frame AND in the robot base frame.

Sponge orientation (first, simple version)
  sponge z axis = into the surface (-normal); the sponge keeps facing the same way (x = robot base X
  projected onto the surface) and only tilts with the surface, so the wrist does not spin at every turn.
  This is the place where a learned (ProSIP-like) orientation will plug in later.

Coverage
  Target points every 10 mm on the mesh. A target counts as cleaned if a path point is within
  COVER_RADIUS_MM (3 cm = half of the 6 cm sponge side). Score = % of targets cleaned.
"""
import argparse
import json
import os
import sys

import numpy as np
import pyvista as pv
from scipy.spatial import cKDTree

COVER_RADIUS_MM = 30.0
TARGET_SPACING_MM = 10.0
PATH_STEP_MM = 5.0
FAUCET_MARGIN_MM = 30.0
BODY_DEPTH_MM = 180.0      # only for the picture: how far the sink body goes down below the rim


# ------------------------------------------------------------------ loading

def load_probe(path):
    with open(path) as f:
        d = json.load(f)
    pts, drains = [], []
    for p in d["points"]:
        kind = p.get("kind", p.get("region", "surface"))
        tip = p.get("tip") or p["tcp"][:3]
        if kind == "drain":
            drains.append(tip)
        elif kind in ("surface", "single", "all", "bowl", "rim", "deck"):
            pts.append(tip)
    pts = np.array(pts, float)
    if len(pts) < 20:
        sys.exit(f"Only {len(pts)} surface points in {path}: not enough for a mesh.")
    if drains:
        origin = np.mean(np.array(drains, float), axis=0)
        print(f"Drain (origin) from {len(drains)} clicks: {np.round(origin, 1)} mm")
    else:
        origin = np.array([pts[:, 0].mean(), pts[:, 1].mean(), pts[:, 2].min()])
        print("WARNING: no drain point in the file -> origin = lowest point under the centre")
    return pts, origin


def thin(points, spacing):
    """keep one point per spacing x spacing x spacing cell (averaged)"""
    keys = np.floor(points / spacing).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    out = np.zeros((inv.max() + 1, 3))
    np.add.at(out, inv, points)
    cnt = np.bincount(inv)[:, None]
    return out / cnt


def drop_long_triangles(mesh, max_edge):
    """remove triangles with an edge longer than max_edge (they bridge holes or the outline)"""
    tri = mesh.faces.reshape(-1, 4)[:, 1:]
    v = np.asarray(mesh.points)
    # edge length seen from above (x, y only): steep bowl walls have long 3D edges but are fine
    e = np.stack([np.linalg.norm((v[tri[:, i]] - v[tri[:, (i + 1) % 3]])[:, :2], axis=1) for i in range(3)], axis=1)
    keep = e.max(axis=1) <= max_edge
    faces = np.column_stack([np.full(keep.sum(), 3), tri[keep]]).ravel()
    return pv.PolyData(v, faces).clean()


def mesh_from_points(pts):
    """The sink seen from above is a height field -> 2.5D Delaunay works well."""
    p = thin(pts, 4.0)
    cloud = pv.PolyData(p)
    mesh = cloud.delaunay_2d(alpha=30.0)          # no triangles across gaps wider than ~3 cm
    mesh = drop_long_triangles(mesh, 30.0)
    mesh = mesh.smooth(n_iter=30, relaxation_factor=0.05)
    mesh = mesh.compute_normals(point_normals=True, cell_normals=False, auto_orient_normals=False)
    n = mesh.point_data["Normals"]
    flip = n[:, 2] < 0                            # normals point up, out of the sink
    n[flip] *= -1
    mesh.point_data["Normals"] = n
    return mesh


# ---- the fake half-round sink (about 60 x 48 cm, like the real one), drain = origin, mm
SINK_BACK_X = -260.0      # straight back edge (wall side, where the faucet deck is)
SINK_FRONT_CX = -40.0     # centre of the round front (half ellipse)
SINK_FRONT_AX = 260.0     #   -> front edge at x = +220
SINK_HALF_W = 300.0       # 60 cm wide
BOWL_AX, BOWL_AY = 165.0, 230.0   # bowl 33 x 46 cm
RIM_H = 150.0             # rim / deck height above the drain


def sink_height(x, y):
    """top surface of the fake sink above the drain [mm], or None outside the sink"""
    if x < SINK_BACK_X or abs(y) > SINK_HALF_W:
        return None
    if x > SINK_FRONT_CX and np.hypot((x - SINK_FRONT_CX) / SINK_FRONT_AX, y / SINK_HALF_W) > 1.0:
        return None
    rb = np.hypot(x / BOWL_AX, y / BOWL_AY)
    if rb < 1.0:
        return RIM_H * (1.0 - (1.0 - rb ** 2) ** 0.7)    # steep walls, rounder bottom, drain lowest
    return RIM_H


def demo_points():
    """made-up half-round sink (same shape as make_fake_probe.py), drain at x=550 y=0 z=300 mm"""
    rng = np.random.default_rng(0)
    pts = []
    for x in np.arange(-270, 230, 6.0):
        for y in np.arange(-310, 310, 6.0):
            xx, yy = x + rng.uniform(-3, 3), y + rng.uniform(-3, 3)
            z = sink_height(xx, yy)
            if z is not None:
                pts.append([xx, yy, z + rng.normal(0, 0.5)])
    origin = np.array([550.0, 0, 300.0])
    return np.array(pts) + origin, origin


# ------------------------------------------------------------------ path

def resample_polyline(p, step):
    if len(p) < 2:
        return p
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < step:
        return p
    t = np.arange(0, s[-1], step)
    return np.column_stack([np.interp(t, s, p[:, i]) for i in range(3)])


class Surface:
    def __init__(self, mesh):
        self.mesh = mesh
        self.v = np.asarray(mesh.points)
        self.n = np.asarray(mesh.point_data["Normals"])
        self.tree = cKDTree(self.v)

    def project(self, p):
        """closest mesh point + its normal (nearest vertex normal)"""
        _, cp = self.mesh.find_closest_cell(p, return_closest_point=True)
        _, idx = self.tree.query(cp)
        return np.asarray(cp), self.n[idx]

    def path(self, picked):
        if len(picked) < 2:
            return np.zeros((0, 3)), np.zeros((0, 3))
        p = resample_polyline(np.array(picked), PATH_STEP_MM)
        if len(p) > 4:                               # light smoothing of the hand-drawn line
            k = np.ones(5) / 5
            ps = np.column_stack([np.convolve(np.pad(p[:, i], 2, mode="edge"), k, "valid") for i in range(3)])
            p = ps
        cp, n = self.project(p)
        return cp, n


def sponge_frames(points, normals):
    """per point: z = into the surface, x = robot base X projected onto the surface, y = z cross x.

    The sponge does NOT turn with the path direction: it keeps facing the same way and only tilts with the
    surface. A sponge that turns with the path would spin the wrist around at every turn of a zig-zag
    and quickly hit the A7 joint limit.
    """
    frames = []
    ref = np.array([1.0, 0.0, 0.0])
    for ni in normals:
        z = -ni / (np.linalg.norm(ni) + 1e-12)
        r = ref if abs(np.dot(ref, z)) < 0.9 else np.array([0.0, 1.0, 0.0])
        x = r - np.dot(r, z) * z
        x /= np.linalg.norm(x) + 1e-12
        y = np.cross(z, x)
        frames.append(np.column_stack([x, y, z]))
    return np.array(frames)


def kuka_abc(R):
    """rotation matrix -> KUKA A, B, C [rad] with R = Rz(A) * Ry(B) * Rx(C)"""
    a = np.arctan2(R[1, 0], R[0, 0])
    b = np.arctan2(-R[2, 0], np.hypot(R[0, 0], R[1, 0]))
    c = np.arctan2(R[2, 1], R[2, 2])
    return a, b, c


def coverage(targets, path_pts):
    if len(path_pts) == 0:
        return np.zeros(len(targets), bool)
    d, _ = cKDTree(path_pts).query(targets, distance_upper_bound=COVER_RADIUS_MM)
    return np.isfinite(d)


def faucet_hits(path_pts, faucets):
    """indices of path points that come too close to a faucet cylinder"""
    bad = np.zeros(len(path_pts), bool)
    for (x, y, z, r, h) in faucets:
        dxy = np.hypot(path_pts[:, 0] - x, path_pts[:, 1] - y)
        inz = (path_pts[:, 2] > z - FAUCET_MARGIN_MM) & (path_pts[:, 2] < z + h + FAUCET_MARGIN_MM)
        bad |= (dxy < r + FAUCET_MARGIN_MM) & inz
    return bad


# ------------------------------------------------------------------ app

class App:
    def __init__(self, mesh, origin, out_path, faucets, off_screen=False):
        self.surf = Surface(mesh)
        self.origin = origin
        self.out_path = out_path
        self.faucets = faucets
        self.targets = thin(np.asarray(mesh.points), TARGET_SPACING_MM)
        self.picked = []
        self.candidates = []       # list of dict(points, normals, score)
        self.show_help = True

        self.pl = pv.Plotter(off_screen=off_screen, window_size=(1300, 850))
        self.pl.set_background("#1e222a")
        # display only: side walls and underside, so the measured top surface looks like a whole sink
        try:
            edges = mesh.extract_feature_edges(boundary_edges=True, feature_edges=False, manifold_edges=False,
                                               non_manifold_edges=False)
            walls = edges.extrude((0, 0, -BODY_DEPTH_MM), capping=False)
            under = mesh.translate((0, 0, -BODY_DEPTH_MM), inplace=False)
            self.pl.add_mesh(walls, color="#b9bfc8", smooth_shading=True, pickable=False, name="walls")
            self.pl.add_mesh(under, color="#aab0b9", smooth_shading=True, pickable=False, name="under")
        except Exception as e:  # the body is only decoration
            print("No sink body drawn:", e)
        self.pl.add_mesh(pv.Disc(center=(0, 0, 0.8), inner=0, outer=22, normal=(0, 0, 1), c_res=40),
                         color="#3a3f47", pickable=False, name="drainhole")
        for i, (x, y, z, r, h) in enumerate(faucets):
            cyl = pv.Cylinder(center=(x, y, z + h / 2), direction=(0, 0, 1), radius=r, height=h)
            self.pl.add_mesh(cyl, color="#9aa4b1", opacity=0.6, pickable=False, name=f"faucet{i}")
        self.pl.add_axes(xlabel="X", ylabel="Y", zlabel="Z")
        self.pl.add_mesh(pv.Sphere(radius=6, center=(0, 0, 0)), color="yellow", pickable=False, name="drain")

        if not off_screen:
            self.pl.enable_surface_point_picking(callback=self.on_pick, show_message=False, show_point=False,
                                                 left_clicking=False, tolerance=0.01)
            self.pl.add_key_event("z", self.undo)
            self.pl.add_key_event("k", self.clear)
            self.pl.add_key_event("n", self.keep)
            self.pl.add_key_event("b", self.best)
            self.pl.add_key_event("o", self.save)
            self.pl.add_key_event("h", self.toggle_help)
        self.redraw()

    # ---- events
    def on_pick(self, point, *args):
        if point is None:
            return
        p = np.asarray(point, float)
        if self.picked and np.linalg.norm(p - self.picked[-1]) < 2.0:
            return
        self.picked.append(p)
        self.redraw()

    def undo(self):
        self.picked = self.picked[:-10]
        self.redraw()

    def clear(self):
        self.picked = []
        self.redraw()

    def keep(self):
        pts, n = self.surf.path(self.picked)
        if len(pts) < 2:
            return
        score = coverage(self.targets, pts).mean() * 100
        self.candidates.append({"points": pts, "normals": n, "score": score})
        print(f"Kept path {len(self.candidates)}: {score:.1f} % covered, {self.length(pts) / 1000:.2f} m")
        self.picked = []
        self.redraw()

    def best(self):
        if not self.candidates:
            return
        i = int(np.argmax([c["score"] for c in self.candidates]))
        c = self.candidates[i]
        self.picked = list(c["points"])
        print(f"Best: path {i + 1} with {c['score']:.1f} %")
        self.redraw()

    def toggle_help(self):
        self.show_help = not self.show_help
        self.redraw()

    @staticmethod
    def length(p):
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0

    # ---- drawing
    def redraw(self):
        pts, n = self.surf.path(self.picked)
        cov = coverage(self.targets, pts)
        # colour the sink surface itself: light grey = not cleaned yet, green = cleaned (within 3 cm of the path)
        cov_v = coverage(self.surf.v, pts)
        vcol = np.where(cov_v[:, None], [[90, 200, 110]], [[205, 210, 218]]).astype(np.uint8)
        self.surf.mesh.point_data["colour"] = vcol
        self.pl.add_mesh(self.surf.mesh, scalars="colour", rgb=True, smooth_shading=True, specular=0.3,
                         pickable=True, name="sink", reset_camera=False)
        if len(pts) >= 2:
            line = pv.lines_from_points(pts + 2 * n)
            bad = faucet_hits(pts, self.faucets)
            col = np.where(bad[:, None], [[255, 60, 60]], [[60, 140, 255]]).astype(np.uint8)
            line.point_data["c"] = col
            self.pl.add_mesh(line, scalars="c", rgb=True, line_width=6, pickable=False, name="path")
            # sponge orientation every ~3 cm: the arrow is the sponge z axis (into the surface)
            fr = sponge_frames(pts, n)
            idx = np.arange(0, len(pts), 6)
            arrows = pv.PolyData(pts[idx] + 25 * n[idx])
            arrows["v"] = fr[idx][:, :, 2] * 22
            self.pl.add_mesh(arrows.glyph(orient="v", scale=False, factor=22), color="#f2b632",
                             pickable=False, name="sponge")
        else:
            for nm in ("path", "sponge"):
                self.pl.remove_actor(nm)

        lines = [f"current path: {cov.mean() * 100:5.1f} % covered   {self.length(pts) / 1000:.2f} m"]
        if len(pts) >= 2 and faucet_hits(pts, self.faucets).any():
            lines.append("WARNING: path too close to the faucet (red part)")
        for i, c in enumerate(self.candidates):
            lines.append(f"path {i + 1}: {c['score']:5.1f} %   {self.length(c['points']) / 1000:.2f} m")
        self.pl.add_text("\n".join(lines), position="upper_left", font_size=11, color="white", name="status")
        help_txt = ("hold P: draw   Z: undo   K: clear   N: keep path   B: best   O: save   H: help\n"
                    "green = cleaned (within 3 cm of the path), grey = not cleaned yet, yellow arrows = sponge direction")
        self.pl.add_text(help_txt if self.show_help else "", position="lower_left", font_size=10,
                         color="#c9d1d9", name="help")
        self.pl.render()

    def save(self):
        cands = list(self.candidates)
        pts, n = self.surf.path(self.picked)
        if len(pts) >= 2 and not any(len(c["points"]) == len(pts) and np.allclose(c["points"], pts) for c in cands):
            cands.append({"points": pts, "normals": n, "score": coverage(self.targets, pts).mean() * 100})
        if not cands:
            print("Nothing to save.")
            return
        best = int(np.argmax([c["score"] for c in cands]))
        out = {"units": "mm", "origin_in_robot_base": self.origin.round(3).tolist(),
               "sink_frame": "robot base axes, origin at the drain",
               "cover_radius_mm": COVER_RADIUS_MM, "best": best, "faucets": self.faucets, "paths": []}
        for c in cands:
            fr = sponge_frames(c["points"], c["normals"])
            out["paths"].append({
                "score_percent": round(float(c["score"]), 2),
                "length_mm": round(self.length(c["points"]), 1),
                "points_sink": c["points"].round(2).tolist(),
                "points_robot_base": (c["points"] + self.origin).round(2).tolist(),
                "normals": c["normals"].round(4).tolist(),
                "sponge_R": fr.round(4).tolist(),
                "too_close_to_faucet": faucet_hits(c["points"], self.faucets).tolist(),
            })
        with open(self.out_path, "w") as f:
            json.dump(out, f)
        print(f"Saved {len(cands)} paths to {self.out_path} (best: path {best + 1}, {cands[best]['score']:.1f} %)")
        # the best path for the robot (Task_13): sponge contact point + sponge orientation, robot base frame
        csv_path = os.path.splitext(self.out_path)[0].replace("_paths", "") + "_best_path.csv"
        c = cands[best]
        fr = sponge_frames(c["points"], c["normals"])
        near = faucet_hits(c["points"], self.faucets)
        with open(csv_path, "w") as f:
            f.write("x_mm,y_mm,z_mm,a_rad,b_rad,c_rad,near_faucet\n")
            for p, R, bad in zip(c["points"] + self.origin, fr, near):
                a, b, cc = kuka_abc(R)
                f.write(f"{p[0]:.2f},{p[1]:.2f},{p[2]:.2f},{a:.6f},{b:.6f},{cc:.6f},{int(bad)}\n")
        print(f"Best path for the robot: {csv_path}  (copy it to data/paths/ for Task_13)")


def n_offset(targets, surf):
    """lift the target dots 1.5 mm above the surface so they are visible"""
    _, idx = surf.tree.query(targets)
    return 1.5 * surf.n[idx]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("probe", nargs="?", help="probe file from Task_12 (sink_mesh_*.json)")
    ap.add_argument("--mesh", help="use this mesh file instead (.ply/.stl/.obj/.vtk), in the sink frame [mm]")
    ap.add_argument("--demo", action="store_true", help="use a made-up sink")
    ap.add_argument("--faucet", nargs=5, type=float, action="append", metavar=("X", "Y", "Z", "R", "H"),
                    help="faucet cylinder in the sink frame [mm]; can be given more than once")
    ap.add_argument("--screenshot", help="no window: draw a test path and save a picture")
    a = ap.parse_args()

    if a.demo:
        pts, origin = demo_points()
        out = "demo_paths.json"
    elif a.probe:
        pts, origin = load_probe(a.probe)
        out = os.path.splitext(a.probe)[0] + "_paths.json"
    elif a.mesh:
        pts, origin = None, np.zeros(3)
        out = os.path.splitext(a.mesh)[0] + "_paths.json"
    else:
        ap.error("give a probe file, --mesh FILE or --demo")

    if a.mesh:
        mesh = pv.read(a.mesh).extract_surface().triangulate()
        mesh = mesh.compute_normals(point_normals=True, cell_normals=False)
        if a.probe or a.demo:
            print("Note: --mesh is used as it is (sink frame); the probe file only gives the origin.")
    else:
        mesh = mesh_from_points(pts - origin)
    print(f"Mesh: {mesh.n_points} points, {mesh.n_cells} triangles")

    faucets = [list(f) for f in (a.faucet or [])]
    if a.demo and not faucets:
        faucets = [[-215.0, 0.0, 150.0, 18.0, 120.0]]

    app = App(mesh, origin, out, faucets, off_screen=bool(a.screenshot))
    if a.screenshot:
        # a test zig-zag over the bowl, to check the tool without a window
        ys = np.linspace(-200, 200, 60)
        for k, x in enumerate(np.arange(-120, 140, 40)):
            for y in (ys if k % 2 == 0 else ys[::-1]):
                app.picked.append(np.array([x, y, 400.0]))
        app.picked = [app.surf.project(np.array([p]))[0][0] for p in app.picked]
        app.keep()
        app.picked = [app.surf.project(np.array([[x, 0.6 * x + 20, 400.0]]))[0][0] for x in np.linspace(-150, 150, 40)]
        app.redraw()
        app.pl.camera_position = [(380, -620, 620), (-60, 0, 80), (0, 0, 1)]
        app.pl.screenshot(a.screenshot)
        app.save()
        print("screenshot:", a.screenshot)
        return
    app.pl.camera_position = "iso"
    print("Window open. Hold P and move the mouse over the sink to draw. H = help.")
    app.pl.show()


if __name__ == "__main__":
    main()
