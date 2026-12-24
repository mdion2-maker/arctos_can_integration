#!/usr/bin/env python3
"""Motion safety for the Arctos arm: joint limits, self-collision, and the surface.

Every guarded move script (joint_move.py, joint_pair_move.py, joint_endstop_sweep.py)
asks this module before it sends a single motion frame, and refuses the move if:

  1. Positions are not trusted. The encoders reset to 0 at every power-up wherever
     the arm sits, so after a power cycle (or a hand move, or a move by an
     unguarded script) the counts say nothing about the real pose. Each guarded
     script records where the arm ended up; before a move the live counts must
     match that record. If they do not: re-home (home_all.py), or check the arm
     against the RViz mirror and run  python3 arm_safety.py accept.
  2. Any configuration along the path breaks a joint's soft limit (SOFT_LIMITS:
     a few degrees inside the endstops, and inside the URDF's limits).
  3. Any configuration along the path puts the arm closer than FLOOR_MARGIN to the
     surface the base stands on (the lowest point of the base mesh). Every link
     from the shoulder (Link_2) out is checked, gripper and jaws included.
  4. Any configuration along the path brings two non-adjacent parts of the arm
     closer than SELF_MARGIN to each other, base included.

The path is checked in steps of at most 1 joint degree, interpolated the way the
scripts move (each moving motor at a proportional rate). Geometry comes from the
URDF's collision meshes, sampled as surface points every 3 mm; clearances are
therefore good to about +/-2 mm, which the margins cover.

Not covered, and you should know it:
  * Anything not in the URDF: the table edge, a stand, cables, objects, people.
    The surface is modelled as an infinite plane at the base's underside.
  * Slip. The encoders are on the motors; a slipping gear or belt means the arm
    is not where the counts say. Y slips above speed 25; the wrist belts skipped
    teeth when loose.
  * Unguarded tools: old scratch scripts, the ROS driver and MoveIt (its demo
    drives the real CAN driver, with its own offsets and no differential).
  * Joint pairs that already touch in the CAD at the zero pose cannot be checked
    by distance and are listed as excluded by  python3 arm_safety.py status.

Command line:
    python3 arm_safety.py status          # pose, limits, clearances, trust
    python3 arm_safety.py check x cw 10   # would this move be allowed? (moves nothing)
    python3 arm_safety.py accept          # trust the current counts (check RViz first!)
    python3 arm_safety.py build           # rebuild the geometry cache from the URDF
"""
import hashlib
import json
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

# --- configuration ----------------------------------------------------------------
CPR = 16384
GEAR = {"x": 13.5, "y": 150.0, "z": 150.0, "a": 48.0, "b": 67.82, "c": 67.82}
IDS = {"x": 0x01, "y": 0x02, "z": 0x03, "a": 0x04, "b": 0x05, "c": 0x06}
ROLL_PER_SCALE_DEG = 360.0 / 154.9
# Tilt shares the roll's ratio (a bevel differential with 1:1 bevels). Found 2026-12-21
# when a "straight down" pose came out ~45 deg over-tilted with tilt taken as 1:1.
TILT_PER_SCALE_DEG = 2.788
# 2026-12-22: refit from two eye checks, level at the home pose and pen vertical at
# a --down pose over the paper (it leaned 7 deg toward the base with 360/154.9 = 2.324,
# the roll's ratio). Level stays at the same raw tilt (18/2.788 = 15/2.324).
# The tilt zero was set by eye ("good enough for now"). A straight-down pose then leaned
# 5 deg off; correcting with -5 made it worse (owner: "the other way"), so it is +5.
# 2026-12-22: after a fresh home the owner judged level 15 deg down from the raw tilt
# zero ("perfect, it is level now"), so +15 (was +5; wrist belts are loose, may have skipped).
TILT_OFFSET_DEG = 18.0

# URDF-joint signs, checked by eye against RViz on 2026-12-21 (joint_state_mirror.py).
# Roll was +1 until 2026-12-24: backwards. Slots that all point the same way needed 10 deg ccw at
# tray column 1 and 22 deg cw at column 5, and the owner saw a "ccw" turn go clockwise.
SIGN = {"x": 1, "y": -1, "z": 1, "a": 1, "tilt": -1, "roll": -1}
# Roll at C's sensor. From the three slots lined up by eye that day (columns 1, 3, 5: -87, -85, -85),
# taking the tray's slots to lie along the base's y axis.
ROLL_OFFSET_DEG = -85.6

# Which way each motor's raw count rises, in the scripts' cw/ccw labels.
RAW_RISING = {"x": "ccw", "y": "cw", "z": "ccw", "a": "ccw", "b": "cw", "c": "ccw"}

# Soft limits in URDF joint degrees (the RViz mirror's numbers), from the
# 2026-12-21 endstop positions relative to the calibrated zeros:
#   X  home sensor trips at +28.05; CW side to -275 (owner: 270 CW is OK for the cables).
#   Y  home (CW) sensor at -44.57; upper from the URDF (125), minus a margin.
#   Z  home sensor at -85.34, second sensor 125.7 deg away at +40.4.
#   A  passes through its sensor (+92); limited for the cables through the forearm.
#   tilt  Dir sensor at -45.8 scale deg (-106 real), En at about +31.7 scale (+74 real).
#   roll  no stop at all (sensor once per turn); limited for the gripper's cable.
SOFT_LIMITS = {
    "x": (-275.0, 25.0),   # owner OK to 270 CW for the cables (2026-12-21)
    "y": (-42.0, 120.0),
    "z": (-82.0, 37.0),
    "a": (-90.0, 90.0),
    "tilt": (-100.0, 68.0),   # real wrist degrees (scale x 2.324), a few deg inside the sensors
    "roll": (ROLL_OFFSET_DEG - 170.0, ROLL_OFFSET_DEG + 170.0),   # 170 either way from the sensor
}
FLOOR_MARGIN = 0.030     # m above the surface
# The arm stands on a raised plate; the table (and the paper) is 1.75 in below the
# base's underside (owner, 2026-12-22: "change the safety for z to -1.75"). The plate
# itself is NOT modelled: links can be planned into its edges.
SURFACE_BELOW_BASE_M = -1.75 * 0.0254
# A pen held in the gripper (owner, 2026-12-22: sticks out 5 in past the fingers' tip,
# along the gripper's pointing axis). 0 = no tool. The tool tip is what goto_xyz and
# pick.py aim, and the pen is checked against the surface with its own margin.
# PEN_MARGIN is lowered (goto_xyz --touch) only for moves meant to touch the paper.
PEN_LENGTH_M = 0.0   # no pen: marker removed 2026-12-23 (was 4.25 in); aim is the fingers' tip
PEN_MARGIN = 0.010
PEN_TOUCH_MARGIN = -0.003   # --touch: pen tip may press up to 3 mm into the surface
SELF_MARGIN = 0.015      # m between non-adjacent parts
SAMPLE_SPACING = 0.004   # m between surface samples
QUERY_CAP = 0.050        # m; clearances beyond this are reported as ">= 50 mm"
TRUST_TOL_DEG = 0.5      # live counts must match the record within this (joint deg)
STEP_DEG = 1.0           # path check resolution

WS = os.path.expanduser("~/arctos_ws")
XACRO = os.path.join(WS, "install/arctos_description/share/arctos_description/urdf/arctos.xacro")
MESHES = os.path.join(WS, "install/arctos_description/share/arctos_description/meshes")
CACHE = os.path.expanduser("~/.cache/arctos_safety")
STATE = os.path.expanduser("~/.arctos_arm_state.json")

URDF_JOINT = {"x": "X_joint", "y": "Y_joint", "z": "Z_joint", "a": "A_joint",
              "tilt": "B_joint", "roll": "C_joint"}
# Bodies for collision: the gripper and both jaws count as one body.
BODY_OF = {"base_link": "base", "Link_1_1": "link1", "Link_2_1": "link2", "Link_3_1": "link3",
           "Link_4_1": "link4", "Link_5_1": "link5", "Link_6_1": "link6",
           "Gripper_1": "gripper", "Left_jaw_1": "gripper", "Right_jaw_1": "gripper"}
CHAIN = ["base", "link1", "link2", "link3", "link4", "link5", "link6", "gripper"]
FLOOR_BODIES = ["link2", "link3", "link4", "link5", "link6", "gripper"]
JAW_TRAVEL = 0.015


class Unsafe(Exception):
    pass


# --- motor counts <-> URDF joint degrees -----------------------------------------
def cpd(m):
    return GEAR[m] * CPR / 360.0


# Where C's roll sensor last tripped, in real gripper degrees on the motors' own count. Roll is
# measured from there: the wrist belts let it drift from trip to trip (owner, 2026-12-24).
# motion.py updates it on each pass; homing the wrist sets it to 0. In a file, because the
# go-to app and its movers are separate programs.
TRIM_FILE = os.path.expanduser("~/.arctos_roll_trim.json")
roll_trim = 0.0


def load_roll_trim():
    global roll_trim
    try:
        with open(TRIM_FILE) as f:
            roll_trim = float(json.load(f)["deg"])
    except (OSError, ValueError, KeyError, TypeError):
        roll_trim = 0.0


def set_roll_trim(deg):
    global roll_trim
    with open(TRIM_FILE + ".tmp", "w") as f:
        json.dump({"deg": round(deg, 3), "time": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
    os.replace(TRIM_FILE + ".tmp", TRIM_FILE)
    roll_trim = deg


HOMED_FILE = os.path.expanduser("~/.arctos_homed.json")


def _homed():
    try:
        with open(HOMED_FILE) as f:
            return {k: float(v) for k, v in json.load(f).items()}
    except (OSError, ValueError, AttributeError, TypeError):
        return {}


def note_homed(names):
    """Remember when these joints were homed with their sensors (wrist = B and C)."""
    d = _homed()
    d.update({m: time.time() for n in names for m in (("b", "c") if n == "wrist" else (n,))})
    path = f"{HOMED_FILE}.{os.getpid()}.tmp"
    with open(path, "w") as f:
        json.dump(d, f)
    os.replace(path, HOMED_FILE)


def raw_to_q(raw):
    """raw: {x..c: counts} -> {x,y,z,a,tilt,roll: URDF joint degrees}."""
    q = {m: SIGN[m] * raw[m] / cpd(m) for m in ("x", "y", "z", "a")}
    q["tilt"] = SIGN["tilt"] * (raw["b"] - raw["c"]) / 2 / cpd("b") * TILT_PER_SCALE_DEG + TILT_OFFSET_DEG
    q["roll"] = (SIGN["roll"] * ((raw["b"] + raw["c"]) / 2 / cpd("b") * ROLL_PER_SCALE_DEG - roll_trim)
                 + ROLL_OFFSET_DEG)
    return q


def signed_counts(motor, direction, deg):
    """A script move (motor, 'cw'/'ccw', joint degrees) as a signed raw-count change."""
    s = 1 if direction == RAW_RISING[motor] else -1
    return s * deg * cpd(motor)


# --- geometry ---------------------------------------------------------------------
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _tf(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = _rpy(*rpy)
    T[:3, 3] = xyz
    return T


def _axis_rot(axis, ang):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
    return T


def _vec(s, default="0 0 0"):
    return [float(v) for v in (s or default).split()]


def _read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = int.from_bytes(data[80:84], "little")
    if len(data) != 84 + 50 * n:
        raise RuntimeError(f"{path}: not a binary STL")
    rec = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n)
    return rec["v"].astype(np.float64)


def _sample(tris, spacing):
    """Points on the triangles' surfaces, about `spacing` apart, plus all vertices."""
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    rng = np.random.default_rng(0)
    k = np.floor(area / (spacing ** 2) * 2 + rng.random(len(area))).astype(int)
    idx = np.repeat(np.arange(len(tris)), k)
    u, v = rng.random(len(idx)), rng.random(len(idx))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    pts = a[idx] + u[:, None] * (b[idx] - a[idx]) + v[:, None] * (c[idx] - a[idx])
    pts = np.vstack([pts, tris.reshape(-1, 3)])
    key = np.floor(pts / spacing).astype(np.int64)
    _, keep = np.unique(key, axis=0, return_index=True)
    return pts[keep]


def _urdf_text():
    cmd = (f"source /opt/ros/humble/setup.bash >/dev/null 2>&1; "
           f"source {WS}/install/setup.bash >/dev/null 2>&1; xacro {XACRO}")
    return subprocess.run(["bash", "-c", cmd], check=True, capture_output=True, text=True).stdout


def build(verbose=True):
    """Parse the URDF and sample every collision mesh; cache the result."""
    text = _urdf_text()
    root = ET.fromstring(text)
    joints = []
    for j in root.findall("joint"):
        o, ax = j.find("origin"), j.find("axis")
        joints.append(dict(name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                           child=j.find("child").get("link"),
                           xyz=_vec(o.get("xyz") if o is not None else None),
                           rpy=_vec(o.get("rpy") if o is not None else None),
                           axis=_vec(ax.get("xyz") if ax is not None else None, "1 0 0")))
    clouds = {}
    for link in root.findall("link"):
        name = link.get("name")
        col = link.find("collision")
        if col is None or name not in BODY_OF:
            continue
        mesh = col.find("geometry/mesh")
        fn = os.path.join(MESHES, mesh.get("filename").split("/")[-1])
        scale = _vec(mesh.get("scale"), "1 1 1")
        o = col.find("origin")
        T = _tf(_vec(o.get("xyz") if o is not None else None), _vec(o.get("rpy") if o is not None else None))
        tris = _read_stl(fn) * np.array(scale)
        pts = _sample(tris, SAMPLE_SPACING)
        pts = (T[:3, :3] @ pts.T).T + T[:3, 3]
        clouds[name] = pts
        if verbose:
            print(f"  {name:12s} {len(pts):6d} points", flush=True)
    os.makedirs(CACHE, exist_ok=True)
    h = hashlib.sha1(text.encode()).hexdigest()[:12]
    np.savez_compressed(os.path.join(CACHE, "clouds.npz"), **clouds)
    with open(os.path.join(CACHE, "model.json"), "w") as f:
        json.dump(dict(hash=h, joints=joints, xacro_mtime=os.path.getmtime(XACRO),
                       spacing=SAMPLE_SPACING), f)
    return h


class Model:
    def __init__(self):
        mj = os.path.join(CACHE, "model.json")
        stale = (not os.path.exists(mj)
                 or json.load(open(mj)).get("xacro_mtime") != os.path.getmtime(XACRO)
                 or json.load(open(mj)).get("spacing") != SAMPLE_SPACING)
        if stale:
            print("arm_safety: building the geometry cache from the URDF (once) ...", flush=True)
            build(verbose=False)
        info = json.load(open(mj))
        self.joints = info["joints"]
        c = np.load(os.path.join(CACHE, "clouds.npz"))
        self.clouds = {k: c[k] for k in c.files}
        from scipy.spatial import cKDTree
        self.trees = {k: cKDTree(v) for k, v in self.clouds.items()}
        # Local bounding-box corners per link, for a cheap far-apart test.
        self.corners = {}
        for k, v in self.clouds.items():
            lo, hi = v.min(0), v.max(0)
            self.corners[k] = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        self.by_child = {j["child"]: j for j in self.joints}
        self.fixed_tf = {j["child"]: _tf(j["xyz"], j["rpy"]) for j in self.joints}
        base = self.clouds["base_link"]
        self.floor_z = float(base[:, 2].min()) + SURFACE_BELOW_BASE_M
        self.adjacent = set()
        for j in self.joints:
            a, b = BODY_OF.get(j["parent"]), BODY_OF.get(j["child"])
            if a and b and a != b:
                self.adjacent.add(frozenset((a, b)))
        bodies = sorted(set(BODY_OF.values()))
        self.pairs = [(a, b) for i, a in enumerate(bodies) for b in bodies[i + 1:]
                      if frozenset((a, b)) not in self.adjacent]
        # Pairs already within the margin at the zero pose (nested in the CAD) can't be
        # checked by distance; exclude them and say so.
        z = self._clearances(self.link_tfs({k: 0.0 for k in SOFT_LIMITS}), self.pairs)
        self.excluded = [p for p in self.pairs if z[p] < SELF_MARGIN]
        self.pairs = [p for p in self.pairs if p not in self.excluded]
        # The gripper's tip (its farthest point along +x at the zero pose) in Link_6's
        # frame, and the tool tip PEN_LENGTH_M beyond it along the pointing axis (-y).
        tfs0 = self.link_tfs({k: 0.0 for k in SOFT_LIMITS})
        g = self.body_points(tfs0, "gripper")
        self.grip_local = np.linalg.inv(tfs0["Link_6_1"]) @ np.r_[g[np.argmax(g[:, 0])], 1.0]
        self.tool_local = self.grip_local + np.array([0.0, -PEN_LENGTH_M, 0.0, 0.0])
        n = max(2, int(PEN_LENGTH_M / SAMPLE_SPACING) + 1)
        self.pen_local = np.array([self.grip_local + (self.tool_local - self.grip_local) * i / (n - 1)
                                   for i in range(n)])[:, :3] if PEN_LENGTH_M > 0 else None

    def link_tfs(self, q):
        """q in URDF joint degrees -> {link name: 4x4 transform in base_link}."""
        jq = {URDF_JOINT[k]: math.radians(v) for k, v in q.items()}
        out = {"base_link": np.eye(4), "world": np.eye(4)}

        def tf(link):
            if link in out:
                return out[link]
            j = self.by_child[link]
            T = tf(j["parent"]) @ self.fixed_tf[link]
            if j["type"] in ("revolute", "continuous"):
                T = T @ _axis_rot(j["axis"], jq.get(j["name"], 0.0))
            out[link] = T
            return T

        for link in self.clouds:
            tf(link)
        return out

    def _jaw_points(self, tfs, link):
        """Jaw points at both ends of their travel (union), in base_link."""
        j = self.by_child[link]
        P = self.clouds[link]
        res = []
        for d in (0.0, JAW_TRAVEL):
            T = tfs[j["parent"]] @ _tf(j["xyz"], j["rpy"])
            off = np.asarray(j["axis"]) * d
            res.append((T[:3, :3] @ (P + off).T).T + T[:3, 3])
        return np.vstack(res)

    def body_points(self, tfs, body):
        pts = []
        for link, b in BODY_OF.items():
            if b != body:
                continue
            if link in ("Left_jaw_1", "Right_jaw_1"):
                pts.append(self._jaw_points(tfs, link))
            else:
                T = tfs[link]
                pts.append((T[:3, :3] @ self.clouds[link].T).T + T[:3, 3])
        return np.vstack(pts)

    def _aabb(self, tfs, body):
        pts = []
        for link, b in BODY_OF.items():
            if b != body:
                continue
            T = tfs[self.by_child[link]["parent"]] if link in ("Left_jaw_1", "Right_jaw_1") else tfs[link]
            c = self.corners[link]
            if link in ("Left_jaw_1", "Right_jaw_1"):
                c = np.vstack([c, c + np.asarray(self.by_child[link]["axis"]) * JAW_TRAVEL])
            pts.append((T[:3, :3] @ c.T).T + T[:3, 3])
        P = np.vstack(pts)
        return P.min(0), P.max(0)

    def _clearances(self, tfs, pairs, cache=None, cap=QUERY_CAP):
        """{pair: distance}, not measured beyond cap (then at least cap is returned)."""
        out = {}
        cache = {} if cache is None else cache
        boxes = {}
        for a, b in pairs:
            for k in (a, b):
                if k not in boxes:
                    boxes[k] = self._aabb(tfs, k)
            (alo, ahi), (blo, bhi) = boxes[a], boxes[b]
            gap = np.maximum(0.0, np.maximum(alo - bhi, blo - ahi))
            g = float(np.linalg.norm(gap))
            if g >= cap:
                out[(a, b)] = g          # boxes this far apart: the bodies are at least this far
                continue
            # query the smaller body against the larger body's tree, in that link's frame
            la = [l for l, bb in BODY_OF.items() if bb == a]
            lb = [l for l, bb in BODY_OF.items() if bb == b]
            tree_link, other = (la[0], b) if len(la) == 1 and la[0] in self.trees else (lb[0], a)
            if other not in cache:
                cache[other] = self.body_points(tfs, other)
            T = np.linalg.inv(tfs[tree_link])
            P = (T[:3, :3] @ cache[other].T).T + T[:3, 3]
            tree = self.trees[tree_link]
            # A point outside the tree's box by more than cap is farther than cap from it.
            P = P[np.all((P >= tree.mins - cap) & (P <= tree.maxes + cap), axis=1)]
            if not len(P):
                out[(a, b)] = cap
                continue
            d, _ = tree.query(P, k=1, distance_upper_bound=cap)
            out[(a, b)] = min(float(d.min()), cap)
        return out

    def evaluate(self, q, cap=QUERY_CAP):
        """-> (list of problems, {name: clearance}) for one configuration."""
        problems = []
        for k, (lo, hi) in SOFT_LIMITS.items():
            if not lo <= q[k] <= hi:
                problems.append(("limit", k, min(q[k] - lo, hi - q[k])))
        tfs = self.link_tfs(q)
        clear = {}
        cache = {}
        for body in FLOOR_BODIES:
            cache[body] = self.body_points(tfs, body)
            zmin = float(cache[body][:, 2].min()) - self.floor_z
            clear[f"{body}-surface"] = zmin
            if zmin < FLOOR_MARGIN:
                problems.append(("surface", body, zmin - FLOOR_MARGIN))
        if self.pen_local is not None:
            T = tfs["Link_6_1"]
            pen = (T[:3, :3] @ self.pen_local.T).T + T[:3, 3]
            zmin = float(pen[:, 2].min()) - self.floor_z
            clear["pen-surface"] = zmin
            if zmin < PEN_MARGIN:
                problems.append(("surface", "pen", zmin - PEN_MARGIN))
        for (a, b), d in self._clearances(tfs, self.pairs, cache, cap).items():
            clear[f"{a}-{b}"] = d
            if d < SELF_MARGIN:
                problems.append(("self", f"{a}-{b}", d - SELF_MARGIN))
        return problems, clear

    def problems(self, q):
        """evaluate()'s problems, faster: distances between parts are not measured beyond
        SELF_MARGIN, which cannot change whether one is under it."""
        return self.evaluate(q, SELF_MARGIN)[0]

    def check_configs(self, raws):
        """Raise Unsafe if any configuration in the sequence raws[1:] is unsafe.

        Same rule as check_path: a problem present at raws[0] may stay but not get worse.
        """
        start = self.problems(raw_to_q(raws[0]))
        allowed = {(p[0], p[1]): p[2] for p in start}
        for i, raw in enumerate(raws[1:], 1):
            q = raw_to_q(raw)
            probs = self.problems(q)
            for kind, what, sev in probs:
                key = (kind, what)
                if key in allowed and sev >= allowed[key] - 1e-3:
                    allowed[key] = max(allowed[key], sev)
                    continue
                pose = "  ".join(f"{k} {v:+.1f}" for k, v in q.items())
                raise Unsafe(f"{kind} problem ({what}, {sev * 1000 if kind != 'limit' else sev:+.1f}) "
                             f"at step {i}/{len(raws) - 1}, pose: {pose}")

    def check_path(self, raw0, raw1):
        """Raise Unsafe if any configuration from raw0 to raw1 is unsafe.

        A problem already present at the start (e.g. a joint parked outside its
        limit) is allowed only if the move does not make it worse, so the arm can
        always be moved back out of trouble.
        """
        q0, q1 = raw_to_q(raw0), raw_to_q(raw1)
        n = max(1, int(math.ceil(max(abs(q1[k] - q0[k]) for k in q0) / STEP_DEG)))
        start = self.problems(q0)
        allowed = {(p[0], p[1]): p[2] for p in start}
        for i in range(1, n + 1):
            t = i / n
            raw = {m: raw0[m] + t * (raw1[m] - raw0[m]) for m in raw0}
            q = raw_to_q(raw)
            probs = self.problems(q)
            for kind, what, sev in probs:
                key = (kind, what)
                if key in allowed and sev >= allowed[key] - 1e-3:
                    allowed[key] = max(allowed[key], sev)   # not getting worse
                    continue
                pose = "  ".join(f"{k} {v:+.1f}" for k, v in q.items())
                if kind == "limit":
                    lo, hi = SOFT_LIMITS[what]
                    msg = f"{what} would reach {q[what]:+.1f} deg, outside its soft limit [{lo:+.0f}, {hi:+.0f}]"
                elif kind == "surface":
                    mg = PEN_MARGIN if what == "pen" else FLOOR_MARGIN
                    msg = f"the {what} would come within {(sev + mg) * 1000:.0f} mm of the surface (margin {mg * 1000:.0f} mm)"
                else:
                    msg = f"{what} would come within {(sev + SELF_MARGIN) * 1000:.0f} mm of each other (margin {SELF_MARGIN * 1000:.0f} mm)"
                raise Unsafe(f"{msg}, {100 * t:.0f}% of the way, at pose: {pose}")


_model = None


def model():
    global _model
    if _model is None:
        _model = Model()
    return _model


# --- trusted positions ------------------------------------------------------------
def read_all(bus, query):
    """query(bus, id, op) -> value; returns {motor: raw} or raises Unsafe."""
    load_roll_trim()             # another program may have zeroed the roll since
    raw = {}
    for m, i in IDS.items():
        v = None
        for _ in range(3):
            v = query(bus, i, 0x31)
            if v is not None:
                break
        if v is None:
            raise Unsafe(f"{m.upper()} (0x{i:02X}) did not answer a position query")
        raw[m] = v
    return raw


def load_state():
    try:
        return json.load(open(STATE))
    except (OSError, ValueError):
        return None


def record(raw, how):
    tmp = STATE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(dict(raw=raw, time=time.strftime("%Y-%m-%d %H:%M:%S"), how=how), f)
    os.replace(tmp, STATE)


def homed_since_record():
    """Motors homed with their sensors after the last recorded position: reading zero is
    expected of them, not a sign of a power loss."""
    try:
        since = time.mktime(time.strptime(load_state()["time"], "%Y-%m-%d %H:%M:%S"))
    except (TypeError, KeyError, ValueError):
        since = 0.0
    return {m for m, t in _homed().items() if t > since}


def trust_problem(raw):
    """None if the live counts match the record, else a reason."""
    st = load_state()
    if st is None:
        return "no recorded position (never homed, or the record was removed)"
    bad = []
    for m in IDS:
        d = abs(raw[m] - st["raw"].get(m, 1e18)) / cpd(m)
        if d > TRUST_TOL_DEG:
            bad.append(f"{m.upper()} off by {d:.1f} deg")
    if bad:
        return (f"live positions do not match the record from {st['time']} ({', '.join(bad)}). "
                "Power cycle, a hand move, or an unguarded script")
    return None


REMEDY = ("Re-home with home_all.py, or, if the RViz mirror shows the arm exactly where it "
          "really is, run:  python3 arm_safety.py accept")


def guard_move(bus, query, deltas, allow_untrusted=False):
    """Check a move before sending it. deltas: {motor: signed raw counts}.

    Returns (raw0, raw1). Raises Unsafe with a reason a person can act on.
    allow_untrusted skips every check (positions are meaningless before homing);
    it is for homing and calibration only, and the caller must say so loudly.
    """
    raw0 = read_all(bus, query)
    raw1 = {m: raw0[m] + deltas.get(m, 0) for m in raw0}
    if allow_untrusted:
        return raw0, raw1
    why = trust_problem(raw0)
    if why:
        raise Unsafe(f"positions not trusted: {why}.\n    {REMEDY}")
    model().check_path(raw0, raw1)
    return raw0, raw1


def live_limit_problem(raw, raw_start):
    """Cheap check during a move: has a joint gone over 1 deg past its soft limit,
    further out than it started? (A joint parked outside may still move back in.)"""
    q, q0 = raw_to_q(raw), raw_to_q(raw_start)

    def out(v, lo, hi):
        return max(lo - v, v - hi, 0.0)

    for k, (lo, hi) in SOFT_LIMITS.items():
        if out(q[k], lo, hi) > 1.0 and out(q[k], lo, hi) > out(q0[k], lo, hi) + 0.2:
            return f"{k} at {q[k]:+.1f} deg, past its soft limit [{lo:+.0f}, {hi:+.0f}]"
    return None


def after_move(bus, query, how, was_trusted):
    """Record where the arm ended up, if it was trusted before the move."""
    try:
        raw = read_all(bus, query)
    except Unsafe as e:
        print(f"arm_safety: could not record the end position ({e}); the next move will "
              "ask for a re-home or accept.", flush=True)
        return
    if was_trusted:
        record(raw, how)


# --- command line -----------------------------------------------------------------
def _cli():
    import can
    args = sys.argv[1:]
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
        return
    if args[0] == "build":
        print(f"cache: {CACHE}")
        build()
        m = Model()
        print(f"surface at z = {m.floor_z * 1000:.1f} mm (base underside)")
        print("checked pairs:", ", ".join(f"{a}-{b}" for a, b in m.pairs))
        print("excluded (already within the margin at zero):", ", ".join(f"{a}-{b}" for a, b in m.excluded) or "none")
        return
    bus = can.interface.Bus(channel="can0", interface="socketcan")

    def query(bus, i, op, timeout=0.25):
        while bus.recv(0.0) is not None:
            pass
        bus.send(can.Message(arbitration_id=i, data=[op, (i + op) & 0xFF], is_extended_id=False))
        end = time.time() + timeout
        while time.time() < end:
            r = bus.recv(max(0.0, end - time.time()))
            if r is not None and r.arbitration_id == i and r.data[0] == op and len(r.data) == 8:
                return int.from_bytes(r.data[1:7], "big", signed=True)
        return None

    try:
        raw = read_all(bus, query)
        if args[0] == "status":
            m = model()
            q = raw_to_q(raw)
            print("pose (URDF deg):  " + "  ".join(f"{k} {v:+.1f}" for k, v in q.items()))
            print("soft limits:      " + "  ".join(f"{k} [{lo:+.0f},{hi:+.0f}]" for k, (lo, hi) in SOFT_LIMITS.items()))
            probs, clear = m.evaluate(q)
            print("clearances (mm):  " + "  ".join(f"{k} {v * 1000:.0f}" for k, v in sorted(clear.items(), key=lambda kv: kv[1])))
            print("excluded pairs:   " + (", ".join(f"{a}-{b}" for a, b in m.excluded) or "none"))
            print("problems here:    " + ("; ".join(f"{p[0]} {p[1]}" for p in probs) or "none"))
            why = trust_problem(raw)
            print("positions:        " + ("TRUSTED" if why is None else f"NOT trusted -- {why}"))
        elif args[0] == "accept":
            q = raw_to_q(raw)
            print("Current pose (URDF deg): " + "  ".join(f"{k} {v:+.1f}" for k, v in q.items()))
            print("Only accept if the RViz mirror shows the arm exactly where it really is.")
            if input("Trust these positions? [y/N] ").strip().lower() == "y":
                record(raw, "accepted by hand")
                print("recorded.")
            else:
                print("not recorded.")
        elif args[0] == "check":
            if len(args) == 4:
                deltas = {args[1]: signed_counts(args[1], args[2], float(args[3]))}
            elif len(args) == 7:
                deltas = {args[1]: signed_counts(args[1], args[2], float(args[3])),
                          args[4]: signed_counts(args[4], args[5], float(args[6]))}
            else:
                sys.exit("usage: arm_safety.py check J DIR DEG [J2 DIR2 DEG2]")
            try:
                guard_move(bus, query, deltas)
                print("ALLOWED")
            except Unsafe as e:
                print(f"REFUSED: {e}")
        else:
            sys.exit(f"unknown command {args[0]!r}; see --help")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    _cli()
