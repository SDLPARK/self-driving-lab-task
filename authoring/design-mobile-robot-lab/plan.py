"""Plans the two arms for a finished layout and CAD on the state of the verifier's replay. All programs are collected in `Lab`."""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

TASK = Path(__file__).resolve().parents[2] / "tasks/cross-domain-workflows/design-mobile-robot-lab"
sys.path.insert(0, str(TASK / "tests"))
import verify as V  # noqa: E402

D, ARM = V.D, V.D.ARM
RANGES = np.array(ARM["ranges"], float) + [V.AXIS + 0.1, -V.AXIS - 0.1]
SHAKER = V.CLEAR + 0.6                      # margin to the shaker
REACH = np.radians([900, 900, 620, 300, 300, 60])
VOXEL = 5.0


def heading(x, y, z=0.0):
    """Tool frame turned so that the fingers point along (x, y, z) and close horizontally."""
    f = np.array([x, y, z], float)
    f /= np.linalg.norm(f)
    side = np.cross(f, [0, 0, 1]) if abs(f[2]) < 0.99 else np.array([1.0, 0, 0])
    side /= np.linalg.norm(side)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = side, np.cross(f, side), f
    return m


def turns(axis, degrees):
    a = np.radians(np.asarray(degrees, float))
    m = np.zeros((len(a), 3, 3))
    c, s = np.cos(a), np.sin(a)
    i, j = {"z": (0, 1), "y": (2, 0)}[axis]
    m[:, i, i], m[:, i, j], m[:, j, i], m[:, j, j], m[:, 3 - i - j, 3 - i - j] = c, -s, s, c, 1
    return m


def frames(q):
    """Rotation and origin of the moving bodies for many joint values at once, in the base frame."""
    r = turns("z", q[:, 0]) @ turns("y", q[:, 1])
    p = np.tile([0.0, 0, ARM["shoulder_height"]], (len(q), 1))
    out = {"upper_arm": (r, p)}
    p, r = p + ARM["upper_arm"] * r[:, :, 2], r @ turns("y", q[:, 2]) @ turns("z", q[:, 3])
    out["forearm"] = r, p
    p, r = p + ARM["forearm"] * r[:, :, 2], r @ turns("y", q[:, 4])
    out["wrist"] = r, p
    out["tool"] = r @ turns("z", q[:, 5]), p + ARM["wrist_to_grip"] * r[:, :, 2]
    return out


def follow(q, tools):
    """Joint values that keep the posture of q along many tool frames. None if a frame is out of reach or a joint jumps."""
    a, b, k2, k3 = ARM["upper_arm"], ARM["forearm"], math.radians(q[1]), math.radians(q[1] + q[2])
    side, elbow, flip = (1 if a * math.sin(k2) + b * math.sin(k3) >= 0 else -1), (1 if q[2] >= 0 else -1), (1 if q[4] >= 0 else -1)
    w = tools[:, :3, 3] - ARM["wrist_to_grip"] * tools[:, :3, 2] - [0, 0, ARM["shoulder_height"]]
    r = np.hypot(w[:, 0], w[:, 1])
    c = (r * r + w[:, 2] ** 2 - a * a - b * b) / (2 * a * b)
    if (np.abs(c) > 1).any():
        return None
    q1, k = np.arctan2(side * w[:, 1], side * w[:, 0]), elbow * np.arccos(c)
    q2 = np.arctan2(side * r, w[:, 2]) - np.arctan2(b * np.sin(k), a + b * np.cos(k))
    m = np.swapaxes(turns("z", np.degrees(q1)) @ turns("y", np.degrees(q2 + k)), 1, 2) @ tools[:, :3, :3]
    q5 = flip * np.arccos(np.clip(m[:, 2, 2], -1, 1))
    if (np.abs(np.sin(q5)) < 0.02).any():
        return None
    out = np.degrees(np.stack([q1, q2, k, np.arctan2(flip * m[:, 1, 2], flip * m[:, 0, 2]), q5, np.arctan2(flip * m[:, 2, 1], -flip * m[:, 2, 0])], 1))
    out = np.degrees(np.unwrap(np.radians(np.vstack([q, out])), axis=0))[1:]
    if (out < RANGES[:, 0]).any() or (out > RANGES[:, 1]).any() or np.abs(np.diff(np.vstack([q, out]), axis=0)).max() > 25:
        return None
    return out


def spread(triangles, gap):
    """Points on triangles, at most `gap` apart."""
    out = [triangles.reshape(-1, 3)]
    n = np.ceil(np.linalg.norm(triangles - np.roll(triangles, 1, 1), axis=2).max(1) / gap).astype(int)
    for k in np.unique(n[n > 1]):
        i, j = np.array([(i, j) for i in range(k + 1) for j in range(k + 1 - i)]).T
        w = np.stack([i, j, k - i - j], 1) / k
        out.append(np.einsum("pk,tkc->tpc", w, triangles[n == k]).reshape(-1, 3))
    p = np.concatenate(out)
    return p[np.unique(np.round(p / (gap / 2)).astype(int), axis=0, return_index=True)[1]]


def balls(shape):
    """Points and radii that cover a shape of the arm."""
    if "capsule" in shape:
        z0, z1, d = shape["capsule"]
        z = np.linspace(z0, z1, max(2, math.ceil((z1 - z0) / 12)))
        return np.stack([0 * z, 0 * z, z], 1), np.full(len(z), d / 2)
    p = spread(np.concatenate([m[0][m[1]] for m in [D.mesh(D.tube(*shape["tube"]) if "tube" in shape else D.box(*shape["box"]))]]), 14)
    return p, np.full(len(p), 4.0)


def posture(q):
    k2, k3 = math.radians(q[1]), math.radians(q[1] + q[2])
    return ARM["upper_arm"] * math.sin(k2) + ARM["forearm"] * math.sin(k3) >= 0, q[2] >= 0, q[4] >= 0


AHEAD = np.array([[0.0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]])   # tool frame with the fingers along x


class Merged:
    """Several placed meshes as one."""

    def __init__(self, bodies):
        t = np.concatenate([b.triangles @ f[:3, :3].T + f[:3, 3] for b, f in bodies])
        self.model = V.fcl.BVHModel()
        self.model.beginModel(3 * len(t), len(t))
        self.model.addSubModel(t.reshape(-1, 3), np.arange(3 * len(t)).reshape(-1, 3))
        self.model.endModel()


def unwound(tool, near):
    """Axis values close to `near`, and those with axis 4 less than one turn from zero."""
    return list({tuple(np.round(q, 6)): q for n in (near, [*near[:3], 0, *near[4:]]) for q in D.arm_solutions(tool, n)}.values())


class Lab:
    """The state of the laboratory while the programs are written. A step takes effect at once; signals put the programs in order later."""

    def __init__(self, folder, talk=True):
        self.c = c = V.Check(D.Design(folder))
        c.prepare()
        c.begin()
        self.programs, self.talk, self.told = {k: [] for k in D.PROGRAMS}, talk, 0
        self.arms = {k: Planner(self, k) for k in ("arm_a", "arm_b")}

    def do(self, name, step):
        """Adds a step to a program and changes the state."""
        c, (kind, v), steps = self.c, *step.items(), self.programs[name]
        steps.append(step)
        if kind in ("signal", "wait"):
            return
        q0 = q1 = c.q[name]
        if kind == "move":
            q1 = np.array(v, float) if name in self.arms else np.array([float(v.get(j, w)) for j, w in zip(c.d.stations[name].joints, q0)])
        elif name == "robot":
            a = math.radians(q0[2])
            q1 = q0 + ([v * math.cos(a), v * math.sin(a), 0] if kind == "drive" else [0, 0, v])
        s = D.Step(name, len(steps), "move" if name == "robot" else kind, v, q0, q1, 0)
        s.start = s.end = 0.0
        c.who, c.running, c.table = str(s), {name: s}, None
        c.start_of(s)
        c.q[name] = q1
        c.running = {}
        c.end_of(s)
        got = [t for k in ("handling", "docking", "powder_and_water", "dark") for t in c.problems[k]]
        for t in got[self.told:]:
            print("  !", t, flush=True)
        self.told = len(got)


class Planner:
    def __init__(self, lab, arm, margin=V.RESERVE + 0.8, seed=1):
        self.lab, self.arm, self.margin, self.rng, self.talk = lab, arm, margin, np.random.default_rng(seed), lab.talk
        self.c = c = lab.c
        self.cache, self.exact, self.also = {}, 0, []                         # also: (machine, axis values) of other places where a machine may be during the move
        self.inv = np.linalg.inv(c.host[arm[-1]])                             # from the room into the cell
        self.base, s = self.inv @ c.arm_at[arm], V.CELLS[arm[-1]]
        self.room = np.array([s["width"], s["depth"], s["height"]], float)
        self.shape = np.ceil(np.array([s["width"], s["depth"], min(480, s["height"])]) / VOXEL).astype(int)

    # -- program --
    def do(self, s):
        self.lab.do(self.arm, s)

    @property
    def q(self):
        return self.c.q[self.arm].copy()

    @property
    def opening(self):
        return self.c.opening[self.arm]

    def go(self, path):
        for p in path:
            self.do({"move": [round(float(v), 3) for v in p]})

    def pose_of(self, k):
        return self.inv @ self.c.pose_of(k)

    def seat_frame(self, seat):
        station, body, f = self.c.d.seats[seat]
        return self.inv @ self.c.state(self.c.q)[station, body] @ f

    def note(self, text):
        if self.talk:
            print("   ", text, flush=True)

    # -- collisions --
    def grown(self, name, m):
        """A body of the arm with every face `m` further out."""
        if (name, m) not in self.cache:
            def grow(p):
                if "box" in p:
                    b = p["box"]
                    return D.box(b[0] - m, b[1] - m, b[2] - m, b[3] + m, b[4] + m, b[5] + m)
                z0, z1, d = next(iter(p.values()))
                return D.tube(z0 - m, z1 + m, d + 2 * m) if "tube" in p else D.capsule(z0, z1, d + 2 * m)
            self.cache[name, m] = V.Body([D.mesh(grow(p), 0.3, 0.3) for p in self.shapes(name)])
        return self.cache[name, m]

    @staticmethod
    def shapes(name):
        if name[0] != "fingers":
            return ARM["bodies"][name[0]]["shapes"]
        f, w = ARM["gripper"]["finger"], name[1] / 2
        return [{"box": [f[0] + w, *f[1:3], f[3] + w, *f[4:]]}, {"box": [-f[3] - w, *f[1:3], -f[0] - w, *f[4:]]}]

    def points(self, mesh):
        if ("points", id(mesh)) not in self.cache:
            self.cache["points", id(mesh)] = spread(mesh.triangles, 4.0)
        return self.cache["points", id(mesh)]

    def look(self):
        """What a move of the arm can touch in the present state: exact meshes, and a grid with the distance to everything that stands still."""
        c, own, still, cloud, self.held = self.c, [], {}, {}, None
        states = [{k: self.inv @ f for k, f in c.state({**c.q, **more}).items()} for more in [{}, *self.also]]
        names = {id(c.arm[k]): (k,) for k in c.arm} | {id(c.fingers(self.opening)): ("fingers", self.opening)}
        for x, y, limit, _, check in c.pairs():
            arm = [t.body[0] == self.arm and t.body[1] != "base" for t in (x, y)]
            if not any(arm) or x.body == y.body or check not in ("clearance", "items"):
                continue
            x, y = (x, y) if arm[0] else (y, x)
            name = names.get(id(x.mesh)) if check == "clearance" and limit != 0 else None
            if all(arm) or y.body[0] == self.arm:
                own.append((x.body, name, x.mesh, x.f, y.body, y.mesh, y.f))
                continue
            margin = SHAKER if y.body[0] == "shaker" else self.margin
            for state in states[: 1 + len(self.also) * (y.body[0] not in ("room", "shaker"))]:
                t = state[y.body] @ y.f
                still.setdefault((x.body, id(x.mesh), bool(name), margin), (x.body, name, x.mesh, x.f, margin, {}))[5][id(y.mesh), t.tobytes()] = y.mesh, t
                if y.body[0] != "room":
                    cloud[id(y.mesh), t.tobytes()] = y.mesh, t
            if id(x.mesh) not in names:
                self.held = x.body[1], x.mesh, x.f
        self.own, self.still, made = own, [], {}
        for body, name, m, f, margin, others in still.values():
            key = tuple(sorted(others))
            if key not in made:
                made[key] = Merged(list(others.values()))
            self.still.append((body, name, m, f, margin, made[key]))
        key = tuple(sorted(cloud, key=str))
        if self.cache.get("grid key") != key:
            grid = np.ones(self.shape, bool)
            for n, t in cloud.values():
                p = np.floor((self.points(n) @ t[:3, :3].T + t[:3, 3]) / VOXEL).astype(int)
                p = p[((p >= 0) & (p < self.shape)).all(1)]
                grid[p[:, 0], p[:, 1], p[:, 2]] = False
            self.cache["grid key"], self.cache["grid"] = key, distance_transform_edt(grid).astype(np.float32) * VOXEL
        self.grid = self.cache["grid"]
        self.balls = []
        for name in [("upper_arm",), ("forearm",), ("wrist",), ("gripper",), ("fingers", self.opening)]:
            if ("balls", name) not in self.cache:
                self.cache["balls", name] = [np.concatenate(x) for x in zip(*(balls(s) for s in self.shapes(name)))]
            self.balls.append((name[0] if name[0] in ("upper_arm", "forearm", "wrist") else "tool", *self.cache["balls", name], self.margin))
        if self.held:
            p = spread(self.held[1].triangles, 9.0) @ self.held[2][:3, :3].T + self.held[2][:3, 3]
            self.balls.append((self.held[0], p, np.full(len(p), 2.0), 0.3))

    def room_at(self, x):
        """Rough distance of points in the cell to everything that stands still."""
        d = np.minimum(np.minimum(x[..., 0], self.room[0] - x[..., 0]), np.minimum(np.minimum(x[..., 1], self.room[1] - x[..., 1]), self.room[2] - x[..., 2])) + self.margin
        d = np.minimum(d, x[..., 2])
        i = np.floor(x / VOXEL).astype(int)
        near = self.grid[tuple(np.clip(i[..., k], 0, self.shape[k] - 1) for k in range(3))]
        return np.minimum(d, np.hypot(near, np.maximum(0, x[..., 2] - self.shape[2] * VOXEL)))

    def slack(self, q):
        """Rough room around the arm beyond what is needed, for many joint values."""
        out, all_frames = np.full(len(q), np.inf), frames(q)
        for body, p, r, need in self.balls:
            rot, at = all_frames[body]
            rot, at = self.base[:3, :3] @ rot, at @ self.base[:3, :3].T + self.base[:3, 3]
            rows = np.flatnonzero(out >= -5.2 - self.margin)
            if len(p) > 60:                                                   # one ball around everything first
                middle = (p.min(0) + p.max(0)) / 2
                around = self.room_at(rot[rows] @ middle + at[rows]) - np.linalg.norm(p - middle, axis=1).max() - r.max() - need
                out[rows] = np.minimum(out[rows], np.maximum(around, 5))
                rows = rows[around < 5]
            if len(rows):
                x = np.einsum("nij,pj->npi", rot[rows], p) + at[rows, None]
                out[rows] = np.minimum(out[rows], (self.room_at(x) - r - need).min(1))
        return out

    def touches(self, q, still=True, loose=True):
        t = {(self.arm, b): self.base @ f for b, f in {"base": np.eye(4), **D.arm_frames(q)}.items()}
        for body, name, m, f, margin, n in self.still if still else ():
            if V.collides(self.grown(name, margin) if name else m, t[body] @ f, n, V.I4) or loose and self.held and m is self.held[1] and V.distance(m, t[body] @ f, n, V.I4) < 2:
                return True
        return any(V.collides(self.grown(name, self.margin) if name else m, t[body] @ f, n, t[other] @ g) for body, name, m, f, other, n, g in self.own)

    def free(self, q, loose=True):
        """Whether all joint values in a list are free. Rough first, the exact meshes only where it is close. loose: with 2 mm around the held item."""
        q = np.atleast_2d(q)
        if (q < RANGES[:, 0]).any() or (q > RANGES[:, 1]).any():
            return False
        s = np.empty(len(q))
        for rows in (np.arange(len(q)) % 6 == 5, np.arange(len(q)) % 6 != 5):
            if rows.any():
                s[rows] = self.slack(q[rows])
                if (s[rows] < -5.2 - self.margin).any():
                    return False
        order = np.argsort(s)
        for i in order[s[order] < 5]:
            self.exact += 1
            if self.touches(q[i], loose=loose):
                return False
        return not any(self.touches(q[i], still=False) for i in order[s[order] >= 5][::3])

    def way(self, a, b, step=10.0):
        """Whether the joint move from a to b is free, looked at every `step` mm."""
        n = max(1, math.ceil((np.abs(b - a) * REACH).sum() / step))
        return self.free(a + (b - a) * np.arange(1, n + 1)[:, None] / n)

    # -- free space --
    def connect(self, a, b, seconds=15.0, step=14.0):
        """Joint path from a to b with an empty gripper."""
        self.look()
        if self.way(a, b):
            return [b]
        if posture(a) == posture(b) and (path := self.travel(a, b, seconds=seconds)) is not None:
            return path
        for x, y in self.folds(a, b):                                         # over a folded posture first
            if self.way(a, x) and self.way(b, y) and self.way(x, y):
                return self.shorten([a, x, y, b])[1:]
        trees, end, i = [[(a, None)], [(b, None)]], time.time() + seconds, 0
        nearest = lambda tree, x: min(range(len(tree)), key=lambda k: np.abs(tree[k][0] - x).max())  # noqa: E731
        low, high = np.maximum(RANGES[:, 0], np.minimum(a, b) - 70), np.minimum(RANGES[:, 1], np.maximum(a, b) + 70)
        while time.time() < end:
            i += 1
            one, two = trees if i % 2 == 0 else trees[::-1]
            goal = self.rng.uniform(low, high) if i % 5 else two[0][0]
            n = nearest(one, goal)
            d = goal - one[n][0]
            new = one[n][0] + d * min(1, 2 * step / max(np.abs(d).max(), 1e-9))
            if not self.way(one[n][0], new):
                continue
            one.append((new, n))
            m = nearest(two, new)
            while True:
                d = new - two[m][0]
                far = np.abs(d).max()
                nxt = two[m][0] + d * min(1, step / max(far, 1e-9))
                if not self.way(two[m][0], nxt):
                    break
                two.append((nxt, m))
                m = len(two) - 1
                if far <= step:
                    paths = []
                    for tree in trees:
                        k, p = len(tree) - 1, []
                        while k is not None:
                            p.append(tree[k][0])
                            k = tree[k][1]
                        paths.append(p)
                    return self.shorten(paths[0][::-1] + paths[1])[1:]
        return None

    def folds(self, a, b, count=40):
        """Pairs of postures over a and b with the same shoulder, elbow and wrist, between which the arm can turn freely. The nearest first."""
        g = np.array([(i, j, k) for i in range(-75, 76, 15) for j in range(-150, 151, 15) if abs(j) > 40 for k in range(-110, 111, 20)], float)
        u = np.linspace(0, 1, 2 + int(abs(b[0] - a[0]) // 12))
        q = np.repeat((a + (b - a) * u[:, None])[None], len(g), 0)
        q[:, :, [1, 2, 4]] = g[:, None]
        far = np.maximum(np.abs(g - a[[1, 2, 4]]).max(1), np.abs(g - b[[1, 2, 4]]).max(1))
        rows = np.argsort(far)[:600]
        for k in (0, len(u) // 2, len(u) - 1):                                # both ends and the middle first
            rows = rows[self.slack(q[rows, k]) > 2]
        good = self.slack(q[rows].reshape(-1, 6)).reshape(len(rows), len(u)).min(1) > 2 if len(rows) else []
        return [(q[i, 0], q[i, -1]) for i in rows[good][:count]]

    def shorten(self, path, rounds=60):
        for _ in range(rounds):
            if len(path) < 3:
                break
            i, j = sorted(self.rng.integers(0, len(path), 2))
            if j - i > 1 and self.way(path[i], path[j]):
                path = path[:i + 1] + path[j:]
        return path

    # -- free space around the arm: angle, radius, height, turn against the angle, pitch of the gripper (0 with an item in it) --
    def slide(self, q, x0, x1):
        """Joint values along a straight move from x0 to x1. None if it is not free."""
        d = x1 - x0
        n = max(1, math.ceil(max(math.radians(abs(d[0])) * 55, abs(d[1]) / 10, abs(d[2]) / 10, abs(d[3]) / 4, abs(d[4]) / 4)))
        x = x0 + d * np.arange(1, n + 1)[:, None] / n
        t = np.zeros((n, 4, 4))
        a, t[:, 3, 3] = np.radians(x[:, 0]), 1
        t[:, :3, :3] = turns("z", x[:, 0] + x[:, 3]) @ turns("y", x[:, 4])
        t[:, 0, 3], t[:, 1, 3], t[:, 2, 3] = x[:, 1] * np.cos(a), x[:, 1] * np.sin(a), x[:, 2]
        got = follow(q, t @ self.grip)
        return got if got is not None and self.free(got) else None

    def along(self, poses, a, b):
        q, out = a, []
        for x, y in zip(poses, poses[1:]):
            got = self.slide(q, x, y)
            if got is None:
                return None
            out += list(got)
            q = got[-1]
        return out if np.abs(q - b).max() < 0.5 else None

    def travel(self, a, b, held=None, seconds=10.0):
        """Joint path from a to b in the same posture (RRT-connect, then shortened). A held item never tilts."""
        self.look()
        self.grip = np.linalg.inv(self.c.offset[held]) if held else AHEAD
        ends = []
        for q in (a, b):
            m = D.arm_frames(q)["tool"] @ np.linalg.inv(self.grip)
            angle, turn = math.degrees(math.atan2(m[1, 3], m[0, 3])), math.degrees(math.atan2(-m[0, 1], m[1, 1]))
            pitch = 0.0 if held else math.degrees(math.atan2(-m[2, 0], m[2, 2]))
            ends.append(np.array([angle, math.hypot(*m[:2, 3]), m[2, 3], (turn - angle + 180) % 360 - 180, pitch]))
        ends[1][3] = ends[0][3] + (ends[1][3] - ends[0][3] + 180) % 360 - 180
        ends[1][0] += 360 * round((b[0] - a[0] - ends[1][0] + ends[0][0]) / 360)
        far = lambda x, y: (np.abs(x - y) / [30, 120, 100, 60, 45]).max()  # noqa: E731
        trees = [[(ends[0], a, None)], [(ends[1], b, None)]]

        def grow(tree, goal, step):
            n = min(range(len(tree)), key=lambda k: far(tree[k][0], goal))
            x = tree[n][0]
            new = x + (goal - x) * min(1, step / max(far(x, goal), 1e-9))
            got = self.slide(tree[n][1], x, new)
            if got is not None:
                tree.append((new, got[-1], n))
            return got is not None

        end, i = time.time() + seconds, 0
        low, high = np.minimum(*ends), np.maximum(*ends)
        while time.time() < end:
            one, two = trees if i % 2 == 0 else trees[::-1]
            goal = two[0][0] if i < 2 else self.rng.uniform([low[0] - 60, 180, 30, low[3] - 70, low[4] - 20 * (not held)], [high[0] + 60, 640, 450, high[3] + 70, high[4] + 20 * (not held)])
            i += 1
            if not grow(one, goal, 99 if i <= 2 else 1.5):
                continue
            while grow(two, one[-1][0], 1.0):
                if far(two[-1][0], one[-1][0]) < 1e-6:
                    if np.abs(two[-1][1] - one[-1][1]).max() > 0.5:
                        break
                    sides = []
                    for tree in trees:
                        k, p = len(tree) - 1, []
                        while k is not None:
                            p.append(tree[k][0])
                            k = tree[k][2]
                        sides.append(p)
                    poses = sides[0][::-1] + sides[1][1:]
                    for _ in range(30):
                        if len(poses) < 3:
                            break
                        i, j = sorted(self.rng.integers(0, len(poses), 2))
                        if j - i > 1 and self.along(poses[:i + 1] + poses[j:], a, b):
                            poses = poses[:i + 1] + poses[j:]
                    path = self.along(poses, a, b)
                    if path:
                        return self.thin([a] + path, bool(held))
                    break
        if self.talk:
            print("    trees", len(trees[0]), len(trees[1]), "tries", i, [e.round().tolist() for e in ends], a.round().tolist(), b.round().tolist())
        return None

    def thin(self, path, held):
        """Leaves out joint values as long as the straight joint move stays free and upright."""
        path, out, i = np.array(path), [], 0
        level = lambda q: np.swapaxes(frames(q)["tool"][0], 1, 2)[:, :, 2]  # noqa: E731
        while i < len(path) - 1:
            for k in sorted({len(path) - 1, *(min(i + n, len(path) - 1) for n in (32, 16, 8, 4, 2, 1))}, reverse=True):
                if k == i + 1 or (not held or (level(path[i] + (path[k] - path[i]) * np.linspace(0, 1, 15)[:, None]) @ level(path[i:i + 1])[0]).min() > math.cos(math.radians(6))) and self.way(path[i], path[k]):
                    break
            out.append(path[k])
            i = k
        return out

    # -- straight lines --
    def line(self, q, tools):
        """Joint values along straight lines through tool frames in the cell, starting at q. None if that is not free."""
        out, back = [], np.linalg.inv(self.base)
        for a, b in zip(tools, tools[1:]):
            n = max(1, math.ceil(np.linalg.norm(b[:3, 3] - a[:3, 3]) / 2))
            t = np.repeat((back @ b)[None], n, 0)
            t[:, :3, 3] = (back @ a)[:3, 3] + ((back @ b)[:3, 3] - (back @ a)[:3, 3]) * np.arange(1, n + 1)[:, None] / n
            got = follow(q, t)
            if got is None or not self.free(got, loose=False):
                return None
            i, got = 0, np.vstack([q, got])
            while i < n:                                                      # fewer points where the joint move stays close to the line
                for k in range(n, i, -1):
                    u = np.linspace(0, 1, k - i + 1)[:, None]
                    off = np.linalg.norm(frames(got[i] + (got[k] - got[i]) * u)["tool"][1] - frames(got[i:k + 1])["tool"][1], axis=1).max()
                    if off < (0.05 if np.linalg.norm(frames(got[i:i + 1])["tool"][1] - (back @ tools[0])[:3, 3]) < 70 else 0.6):
                        break
                out.append(got[k])
                i = k
            q = got[-1]
        return out

    def leave(self, q, tools, high=(150, 80, 40, 0)):
        """Like line, then straight up as far as it goes."""
        path = self.line(q, tools)
        if path:
            for h in high:
                up = self.line(path[-1], [tools[-1], D.shift(0, 0, h) @ tools[-1]]) if h else []
                if up is not None and self.free((up or path)[-1]):
                    return path + up
        return None

    def transfer(self, k, seat, tools_pick, tools_place, wide=40, lift=(12, 12), back=((60, 45, 32), (60, 45, 32)), tries=8):
        """Picks item k and sets it into a seat. tools_*: candidate tool frames relative to the item. lift and back: mm up, and distances backwards to try, at both ends."""
        dish, at, inv = k[:4] == "dish", self.pose_of(k), np.linalg.inv(self.base)
        if self.opening != wide:
            self.do({"open": wide})
        self.look()
        def away_from(q, t, d, frame, up=0):
            """Up by `up`, then backwards by one of the distances d (a dish always leaves over its handle), then up as far as it goes."""
            back = frame[:3, 0] if dish else t[:3, 2]
            for v in d:
                over = D.shift(0, 0, up) @ t
                if path := self.leave(q, [t, *([over] if up else []), D.shift(*(-v * back)) @ over]):
                    return path
            return None

        picks = []
        for r in tools_pick:
            t = at @ r
            for s in unwound(inv @ t, self.q):
                if self.free(np.array(s), loose=False) and (path := away_from(np.array(s), t, back[0], at)):
                    picks.append((r, np.array(s), path))
        self.note(f"{k}: {len(picks)} picks")
        goal = self.seat_frame(seat)
        picks.sort(key=lambda p: (posture(p[1]) != posture(self.q), abs(p[1][3]) > 185, np.abs(p[2][-1] - self.q).max()))
        saved = self.c.q, dict(self.c.where), dict(self.c.offset), dict(self.c.opening)
        rank, seen = [], {}
        for n, (r, q, _) in enumerate(picks):                                 # every way to hold it once before a second time
            key = r.tobytes() if dish else r[2, 3]
            seen[key] = seen.get(key, 0) + 1
            rank.append((seen[key], n))
        for r, q, path in [picks[n] for _, n in sorted(rank)][:max(tries, len(seen))]:
            t, t0 = at @ r, time.time()
            self.c.q = {**self.c.q, self.arm: q}
            self.c.where[k], self.c.opening[self.arm] = self.arm, 20.0 if dish else 28.0
            self.c.offset[k] = np.linalg.inv(self.c.state(self.c.q)[self.arm, "tool"]) @ self.c.host[self.arm[-1]] @ at
            self.look()
            away, places, mid = away_from(q, t, back[0], at, lift[0]), [], None
            if away:
                for r2 in ([r] if dish else [x for x in tools_place if abs(x[2, 3] - r[2, 3]) < 0.01 and abs(x[2, 2] - r[2, 2]) < 0.01]):
                    t2 = goal @ r2
                    for s in unwound(inv @ t2, away[-1]):
                        if self.free(np.array(s), loose=False) and (path2 := away_from(np.array(s), t2, back[1], goal, lift[1])):
                            places.append((t2, np.array(s), path2))
                places = [p for p in places if posture(p[2][-1]) == posture(away[-1])]
                places.sort(key=lambda p: (abs(p[1][3]) > 185, np.abs(p[2][-1] - away[-1]).max()))
                for t2, q2, path2 in places[:3]:
                    held = self.c.offset[k]
                    self.c.q = {**self.c.q, self.arm: q2}                     # the open hand has to come out again
                    self.c.where[k], self.c.opening[self.arm] = seat, wide
                    self.look()
                    out = away_from(q2, t2, back[1], goal) or away_from(q2, t2, back[1], goal, 25)
                    self.c.q = {**self.c.q, self.arm: q}
                    self.c.where[k], self.c.offset[k], self.c.opening[self.arm] = self.arm, held, 20.0 if dish else 28.0
                    self.look()
                    if out and (mid := self.travel(away[-1], path2[-1], k)) is not None:
                        break
            self.c.q, self.c.where, self.c.offset, self.c.opening = saved[0], dict(saved[1]), dict(saved[2]), dict(saved[3])
            self.note(f"{k}: lift {bool(away)}, {len(places)} places, carried {mid is not None}, {time.time() - t0:.1f} s")
            if mid is None:
                continue
            inn = self.connect(self.q, path[-1])
            if inn is None:
                self.note(f"{k}: no free way to the pick")
                continue
            self.go(inn + path[::-1][1:] + [q])
            self.do({"close": k})
            self.go(away + mid + path2[::-1][1:] + [q2])
            self.do({"open": wide})
            self.go(out)
            return True
        print("  no way to bring", k, "to", seat)
        return False

    def home(self):
        path = self.connect(self.q, np.array(self.c.d.start[self.arm], float))
        if path:
            self.go(path)
        return bool(path)


VIAL = [heading(math.cos(a), math.sin(a)) for a in np.radians(np.arange(0, 360, 7.5))]


def vial_tools(low=13, high=33, step=5):
    return [D.shift(0, 0, z) @ m for z in np.arange(low, high + 1, step) for m in VIAL]


def top_tools(z=33.9, step=15):
    return [D.shift(0, 0, z) @ heading(0, 0, -1) @ D.turn((0, 0, 1), a) for a in range(0, 360, step)]


def slant_tools(z=30.0, angles=(30, 45, 60)):
    return [D.shift(0, 0, z) @ heading(math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), -math.sin(e)) for e in np.radians(angles) for a in np.radians(np.arange(0, 360, 15))]


def dish_tools():
    return [D.shift(-35 + dx, 0, 11 + dz) @ heading(math.cos(a), 0, -math.sin(a)) for a in np.radians((0, 2, 3, 4, 5, 10, 15, 30, 45, 60, 75, 90)) for dx, dz in ((0, 0), (-4, 0), (0, 4), (-4, 4))]
