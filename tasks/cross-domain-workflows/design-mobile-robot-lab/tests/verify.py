"""Scores a design out of 30 points: 30 checks, 1 point each. Reward 1 for the full score, otherwise 0.
Everything is measured on the submitted solids. All programs are replayed together on one clock."""
import json
import math
import sys
import traceback
from pathlib import Path

import fcl
import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE
from OCP.TopTools import TopTools_ListOfShape
from scipy.spatial import ConvexHull, Delaunay

sys.path.insert(0, str(Path(__file__).resolve().parent / "tools"))
import lab as D  # noqa: E402

L, ARM, ROBOT, CELLS = D.LAB, D.ARM, D.ROBOT, D.CELLS
ROOM, PORT, SHELF, SHAKER, VIAL, CAP, DISH, LOADS, LIMITS = L["room"], L["cells"]["port"], ROBOT["shelf"], *(L[k] for k in ("shaker", "vial", "cap", "dish", "loads", "limits"))
CLEAR = LIMITS["clearance"]
THREAD = CAP["turns"] * CAP["pitch"]
MOUTH = VIAL["neck"]["to"]
SKIN = 0.2                                  # items are this much smaller in the collision checks
SLACK = 0.01                                # mm and degrees, for values exactly at a limit in files with rounded numbers
ONE = math.radians(1 + SLACK)
CENTRED = 0.3 + SLACK                       # chuck, clamp and cap on one axis
I4 = np.eye(4)
RESERVE = 5                                 # clearance for the full score, except to the shaker
DRIVE, ROUTE = 10, 50                       # distance of the moving mobile robot to the cells and what is in them, and to the rest of the room
ACCESS = 100                                # length of the screwdriver
JOINT = 200                                 # area of a joint in mm2
WALL, SPOTS = 2, 10                         # thinnest wall, area of thin spots that does not count
FACTOR = 2                                  # rating of a drive / load
NEAR = 40                                   # mm between the boxes of two things, from where on the real distance is measured
STEP = 0.25, 1                              # shortest step of the replay in mm, for things that may touch and for the others
STROKE, AXIS = 2, 5                         # distance to the end of a slide in mm and of an arm axis in degrees
POCKET = 15                                 # depth of the seats on the mobile robot
CRITERIA = {
    "layout": ("inside", "gaps", "docks", "front", "tool_access"),
    "agreement": ("envelopes", "screws", "seats", "pockets"),
    "cad": ("overlaps", "one_piece", "joint_area", "walls", "drives", "nozzle", "dark"),
    "simulation": ("prepared", "shaken", "photographed", "returned", "clearance", "reserve", "items", "powder_and_water", "handling", "end_stops"),
    "cooperation": ("route", "docking", "transport", "time"),
}
CHECKS = [k for v in CRITERIA.values() for k in v]
MOTION = ("envelopes", "drives", "dark") + CRITERIA["simulation"][3:] + CRITERIA["cooperation"]   # only count if all samples are prepared, shaken and photographed
ORDER = ["powder", "water", "cap", "shaken", "photo"]
VIALS = ("vial_1", "vial_2", "vial_3")
CAPS = ("cap_1", "cap_2", "cap_3")


# ---- exact solids ----
def common(a, b, fuzzy=0.0):
    op = BRepAlgoAPI_Common()
    la, lb = TopTools_ListOfShape(), TopTools_ListOfShape()
    la.Append(a)
    lb.Append(b)
    op.SetArguments(la)
    op.SetTools(lb)
    if fuzzy:
        op.SetFuzzyValue(fuzzy)
    op.Build()
    return op.Shape() if op.IsDone() else None


def near(a, b, gap=0.05):
    return all(a[i] <= b[i + 3] + gap and b[i] <= a[i + 3] + gap for i in range(3))


def overlap(a, b):
    c = common(a, b)
    return D.volume(c)[0] if c is not None and not c.IsNull() else 0.0


def contact_area(a, b, box_b):
    """Area of the faces of a that lie on b."""
    total = 0.0
    for f in D.explore(a, TopAbs_FACE):
        if near(D.bounds(f), box_b):
            c = common(f, b, 0.02)
            if c is not None and not c.IsNull():
                p = GProp_GProps()
                BRepGProp.SurfaceProperties_s(c, p)
                total += p.Mass()
    return total


# ---- meshes for the replay ----
class Body:
    """A mesh with the points of its convex hull. `at` places it in the frame of the body that carries it."""

    def __init__(self, meshes, at=I4):
        n, points, faces = 0, [], []
        for p, f in meshes:
            points.append(p)
            faces.append(f + n)
            n += len(p)
        points, faces = np.concatenate(points) @ at[:3, :3].T + at[:3, 3], np.concatenate(faces)
        self.model = fcl.BVHModel()
        self.model.beginModel(len(points), len(faces))
        self.model.addSubModel(points, faces)
        self.model.endModel()
        self.points, self.triangles = points[ConvexHull(points).vertices], points[faces]


def item(shapes):
    return Body([D.mesh(s) for s in shapes])


def vial_body():
    b, n = VIAL["body"], VIAL["neck"]
    return item([D.tube(b["from"] + SKIN, b["to"] - SKIN, b["diameter"] - 2 * SKIN), D.tube(n["from"] - SKIN, n["to"] - SKIN, n["diameter"] - 2 * SKIN)])


def cap_body():
    h = CAP["height"]
    return item([D.tube(SKIN, h - SKIN, CAP["diameter"] - 2 * SKIN, CAP["bore"] + 2 * SKIN), D.tube(h - CAP["roof"] + SKIN, h - SKIN, CAP["bore"] + 1)])


def rod(diameter, height):
    return item([D.tube(0, height, diameter)])


def place(m):
    return fcl.Transform(np.ascontiguousarray(m[:3, :3]), m[:3, 3].copy())


def distance(a, ta, b, tb):
    return max(0.0, fcl.distance(fcl.CollisionObject(a.model, place(ta)), fcl.CollisionObject(b.model, place(tb)), fcl.DistanceRequest(), fcl.DistanceResult()))


def extent(m, t):
    p = m.points @ t[:3, :3].T + t[:3, 3]
    return p.min(0), p.max(0)


def apart(a, ta, b, tb):
    """Distance of the bounding boxes, never more than the real distance."""
    (alo, ahi), (blo, bhi) = extent(a, ta), extent(b, tb)
    return np.linalg.norm(np.maximum(0, np.maximum(alo - bhi, blo - ahi)))


def collides(a, ta, b, tb):
    return fcl.collide(fcl.CollisionObject(a.model, place(ta)), fcl.CollisionObject(b.model, place(tb)), fcl.CollisionRequest(), fcl.CollisionResult()) > 0


def box_gap(a, b):
    return float(np.linalg.norm(np.maximum(0, np.maximum(a[:3] - b[3:], b[:3] - a[3:]))))


def moved_box(b, m):
    p = np.array([[b[i], b[j], b[k]] for i in (0, 3) for j in (1, 4) for k in (2, 5)]) @ m[:3, :3].T + m[:3, 3]
    return np.append(p.min(0), p.max(0))


def tilt(m):
    """Angle by which a dish points down with its lip."""
    return math.degrees(math.atan2(-m[2, 0], m[2, 2]))


def angle(a, b):
    """Angle between two directions."""
    return math.degrees(math.acos(min(1.0, max(-1.0, a @ b))))


class Thing:
    """A mesh that is fixed to a body of a machine with the frame f."""

    def __init__(self, name, body, mesh, f=I4):
        self.name, self.body, self.mesh, self.f = name, body, mesh, f
        self.rides = body[0] in ("robot", "carrier")


class Check:
    def __init__(self, design):
        self.d, self.problems, self.measures = design, {k: [] for k in CHECKS}, {}
        self.host = {c: D.BENCH[c] for c in CELLS}                            # frame of each cell in the room
        self.arm_at = {f"arm_{c}": self.host[c] @ D.shift(*v["arm"][:2]) @ D.turn(D.Z, v["arm"][2]) for c, v in CELLS.items()}

    def fail(self, check, text):
        if text not in self.problems[check]:
            self.problems[check].append(text)

    # ---- 1. layout ----
    def areas(self, cell):
        """Boxes in the frame of a cell: the machines, the foot of the arm and the place that the docked shelf with the carrier takes."""
        d, r = self.d, SHAKER["circle"] / 2
        out = {k: e for k, e in d.envelopes.items() if D.STATIONS[k] == cell}
        out["arm"] = moved_box(ARM["bodies"]["foot"]["shapes"][0]["box"], np.linalg.inv(self.host[cell]) @ self.arm_at[f"arm_{cell}"])
        if cell == "b":
            out["shaker"] = moved_box(np.array(SHAKER["area"]) + [-r, -r, 0, r, r, 0], d.at["shaker"])
        a, e = SHELF["area"], d.envelopes["carrier"]
        dock = moved_box([*a[:2], 0, *a[2:], e[5]], np.linalg.inv(self.host[cell]) @ D.robot_frame(d.docks[cell]) @ D.shift(0, 0, SHELF["top"]))
        out["dock"] = np.array([*dock[:2], 0, *dock[3:]])
        return out

    def layout(self):
        d, fail = self.d, self.fail
        a, e = SHELF["area"], d.envelopes["carrier"]
        if e[0] < a[0] - 1e-6 or e[1] < a[1] - 1e-6 or e[2] < -1e-6 or e[3] > a[2] + 1e-6 or e[4] > a[3] + 1e-6:
            fail("inside", f"the carrier leaves the area {a} of the shelf")
        for cell, c in CELLS.items():
            areas = self.areas(cell)
            room = np.array([0, 0, 0, c["width"], c["depth"], c["height"]], float)
            for k, b in areas.items():
                if (b[:3] < room[:3] - 1e-6).any() or (b[3:] > room[3:] + 1e-6).any():
                    fail("docks" if k == "dock" else "inside", f"{k} leaves the space of cell {cell}")
            x = d.layout["docks"][cell]
            if x < PORT["width"] / 2 or x > c["width"] - PORT["width"] / 2:
                fail("docks", f"the port of cell {cell} does not fit into its front wall")
            names = list(areas)
            for i, k in enumerate(names):
                for n in names[:i]:
                    if (gap := box_gap(areas[k], areas[n])) < LIMITS["layout_gap"] - 1e-6:
                        fail("docks" if "dock" in (k, n) else "gaps", f"{k} and {n} are {gap:.1f} mm apart in cell {cell}, need {LIMITS['layout_gap']}")
            if cell == "a":
                e = d.envelopes["rack"]
                front = np.array([e[0], 0, 0, e[3], e[1], c["height"]])
                for k, b in areas.items():
                    if k != "rack" and (np.minimum(b[3:], front[3:]) - np.maximum(b[:3], front[:3]) > 1e-6).all():
                        fail("front", f"{k} stands between the rack and the front wall")
                hand = Body([D.mesh(D.box(*front))], self.host[cell]) if e[1] > 0.1 else None
                state = self.state(d.start)
                if hand and any(collides(t.mesh, state[t.body] @ t.f, hand, I4) for t in self.arm_things("arm_a", d.opening["arm_a"])):
                    fail("front", "at the start arm_a is between the rack and the front wall")

    # ---- 2. agreement of layout and CAD ----
    def agreement(self):
        d, fail = self.d, lambda t: self.fail("envelopes", t)
        for name, e in d.envelopes.items():
            low, high = self.swept[name]
            over = np.append(e[:3] - low, high - e[3:])
            for side, v in zip(("left", "front", "bottom", "right", "back", "top"), over):
                if v > 0.1:
                    fail(f"{name}: the CAD reaches {v:.1f} mm out of its envelope ({side})")
                if v < -LIMITS["envelope_excess"] - SLACK:
                    fail(f"{name}: the envelope is {-v:.1f} mm larger than the CAD in motion ({side}), at most {LIMITS['envelope_excess']} is allowed")
        for name in d.stations:
            self.screws(name)
        for name, (station, body, frame) in d.seats.items():
            if station != "shaker":
                self.seat(name, station, body, frame)

    def screws(self, name):
        """Holes for M6 screws in parts that lie on the bench or the shelf, above its threaded holes."""
        d, m, found, reached = self.d, self.d.stations[name], [], []
        state, host = self.state(d.start), D.STATIONS[name]
        frame = self.host[host] if host in CELLS else self.on_shelf(d.start["robot"])
        world = [(t.mesh, state[t.body] @ t.f) for t in self.bodies() + self.arm_things("arm_a", d.opening["arm_a"]) + self.arm_things("arm_b", d.opening["arm_b"])]
        if name == "cap":
            for unit, body, solids in ((m.chuck, m.spin.child, m.fingers(True)), (m.clamp, m.raw["units"][m.clamp]["fixed"], m.jaws(True))):
                world.append((Body([D.mesh(x) for x in solids]), state["cap", body]))
        base = [(s, b) for s, b in zip(m.solids, self.boxes[name]) if s.body == "base"]
        flat = [(s, b) for s, b in base if abs(b[2]) < 0.05 and s.unit is None]
        inverse = np.linalg.inv(d.at[name])
        low, high = self.swept[name]
        if host in CELLS:
            grid = [np.arange(L["cells"]["first_hole"], CELLS[host][k], L["cells"]["hole_pitch"]) for k in ("width", "depth")]
        else:
            h = SHELF["holes"]
            grid = [h["first"][i] + h["pitch"] * np.arange(h["count"][i]) for i in (0, 1)]
        for x in grid[0][(grid[0] > low[0]) & (grid[0] < high[0])]:
            for y in grid[1][(grid[1] > low[1]) & (grid[1] < high[1])]:
                at = (inverse @ [x, y, 0, 1])[:2]
                ring = D.tube(0, 60, 10.5, 7.5, at=at)
                for s, b in flat:
                    if not near(b, D.bounds(ring)):
                        continue
                    c = common(ring, s.shape)
                    if c is None or c.IsNull() or D.volume(c)[0] < 1:
                        continue
                    top = D.bounds(c)[5]
                    if not 4 - SLACK <= top <= 40 + SLACK or D.volume(c)[0] < 0.97 * D.volume(ring)[0] * top / 60:
                        continue
                    shank, head = D.tube(0, top + 1, 6.2, at=at), D.tube(top + 0.1, top + 60, 11, at=at)
                    if all(overlap(p, o.shape) < 0.5 for p in (shank, head) for o, q in base if near(q, D.bounds(p))):
                        found.append((x, y))
                        if not any(collides(rod(11, ACCESS), frame @ D.shift(x, y, top + 0.3), b, t) for b, t in world):
                            reached.append((x, y))
                        break
        self.measures[f"screws of {name}"] = len(found)
        parts = m.masses().values()
        com = (d.at[name] @ np.append(sum(k * c for k, c in parts) / sum(k for k, _ in parts), 1))[:2]
        for check, holes, words in (("screws", found, "fit an M6 screw into the threads below"), ("tool_access", reached, f"can be reached from above with a screwdriver of {ACCESS} mm")):
            if len(holes) < 3 or np.linalg.matrix_rank(np.array(holes[1:]) - holes[0]) < 2:
                self.fail(check, f"{name}: {len(holes)} holes {words}, needs 3 that are not in one line")
            elif Delaunay(np.array(holes)).find_simplex(com) < 0:
                self.fail(check, f"{name}: the centre of mass is not between the holes that {words}")

    def seat(self, name, station, body, frame):
        """The place in the CAD where an item really stands: it fits, it is carried, and it cannot slip."""
        fail, solids = lambda t: self.fail("seats", f"seat {name}: {t}"), self.of(station, body)
        kind = "dish" if "dish" in name else "cap" if name.startswith("cap_seat") else "vial"
        if kind == "dish":
            if collides(self.items["dish"], frame, solids, I4):
                return fail("the dish does not fit into the CAD")
            ways = {"below": (0, 0, -1.5), "at the left": (0, 2.5, 0), "at the right": (0, -2.5, 0), "in front of the lip": (2.5, 0, 0)}
            ways.update({"above": (0, 0, 2.5)} if station == "pour" else {"behind the handle": (-2.5, 0, 0)})
            for word, v in ways.items():
                if not collides(self.items["dish"], frame @ D.shift(*v), solids, I4):
                    fail(f"nothing holds the dish {word}")
            return
        if abs(frame[2, 2] - 1) > 1e-6:
            return fail("it is not upright")
        diameter, height = (VIAL["body"]["diameter"], VIAL["body"]["to"]) if kind == "vial" else (CAP["diameter"], CAP["height"])
        at = frame[:3, 3]
        disc = D.tube(at[2] - 0.5, at[2], diameter - 0.5, 0 if kind == "vial" else CAP["bore"] + 0.5, at=at)
        m = self.d.stations[station]
        share = sum(overlap(disc, s.shape) for s, b in zip(m.solids, self.boxes[station]) if s.body == body and near(b, D.bounds(disc))) / D.volume(disc)[0]
        if share < 0.499:
            fail(f"the CAD carries {share:.0%} of the {kind}, needs 50 %")
        around = [np.array([math.cos(a), math.sin(a)]) for a in np.arange(24) * math.pi / 12]
        real = rod(diameter, height) if kind == "vial" else item([D.tube(0, height, diameter, CAP["bore"]), D.tube(height - CAP["roof"], height, CAP["bore"] + 1)])
        if any(collides(real, D.shift(*(at[:2] + 0.5 * v), at[2] + 0.05), solids, I4) for v in around):
            fail(f"a {kind} placed 0.5 mm off does not fit")
        if not all(collides(real, D.shift(*(at[:2] + 2.5 * v), at[2] + 0.05), solids, I4) for v in around):
            fail(f"the {kind} can slip sideways by more than 2.5 mm")
        if station == "carrier" and not all(collides(rod(diameter, 0.2), D.shift(*(at[:2] + 2.5 * v), at[2] + POCKET - 0.2), solids, I4) for v in around):
            self.fail("pockets", f"seat {name}: the wall around the vial is not {POCKET} mm high")

    # ---- 3. completeness of the CAD ----
    def cad(self):
        for name, m in self.d.stations.items():
            self.assembly(name, m)
            self.walls(name, m)
            self.loads(name, m)
        d, n = self.d, self.d.nozzle
        axis, frame = self.d.jet, I4.copy()
        side = np.cross(axis, [1, 0, 0] if abs(axis[0]) < 0.9 else [0, 1, 0])
        side /= np.linalg.norm(side)
        frame[:3, 0], frame[:3, 1], frame[:3, 2], frame[:3, 3] = side, np.cross(axis, side), axis, d.outlet
        bore, wall, front = (D.placed(D.tube(*t), frame) for t in ((-20, 0.5, 2), (-15, 0, 12), (0.1, 5, 12)))
        if overlap(bore, n.shape) > 0.1 or overlap(wall, n.shape) < 100 or overlap(front, n.shape) > 0.1:
            self.fail("nozzle", "the part has no straight open bore of 2 mm over 20 mm that ends at the outlet")

    def assembly(self, name, m):
        solids, boxes = m.solids, self.boxes[name]
        links = {i: {} for i in range(len(solids))}                           # area of the joint with every other solid
        shaft = [s.side == "moving" and m.kind(s.unit)["kind"] in ("stepper motor", "geared motor") for s in solids]
        for i, a in enumerate(solids):
            for j in range(i):
                b, area = solids[j], 0
                if a.unit and a.unit == b.unit:
                    area = math.inf if a.side == b.side else 0
                elif near(boxes[i], boxes[j]):
                    v = overlap(a.shape, b.shape)
                    if v > 1:
                        self.fail("overlaps", f"{name}: {a.name} and {b.name} overlap by {v:.0f} mm3")
                        area = math.inf if a.body == b.body else 0            # costs one check, not three
                    elif a.body == b.body:
                        area = max(contact_area(a.shape, b.shape, boxes[j]), contact_area(b.shape, a.shape, boxes[i]))
                        if (shaft[i] or shaft[j]) and area >= LIMITS["contact_area"]:
                            area = math.inf
                links[i][j] = links[j][i] = area
        for body in m.bodies:
            mine = [i for i, s in enumerate(solids) if s.body == body]
            if not mine:
                self.fail("one_piece", f"{name}: body {body} has no solid")
                continue
            start = next((i for i in mine if body == "base" and abs(boxes[i][2]) < 0.05 and solids[i].unit is None), mine[0])
            for check, least in (("one_piece", LIMITS["contact_area"]), ("joint_area", JOINT)):
                left, todo = set(mine) - {start}, [start]
                while todo:
                    i = todo.pop()
                    new = {j for j in left if links[i][j] >= least}
                    left -= new
                    todo += new
                for i in sorted(left):
                    self.fail(check, f"{name}: {solids[i].name} is not joined to the rest of body {body} with at least {least} mm2")
        if not any(s.body == "base" and s.unit is None and abs(b[2]) < 0.05 for s, b in zip(solids, boxes)):
            self.fail("one_piece", f"{name}: no part lies on the bench or the shelf")

    def walls(self, name, m):
        """Thickness of the made parts, straight through the material to an opposite face that is parallel within 25 degrees."""
        for s, (points, faces) in zip(m.solids, self.meshes[name]):
            if s.unit:
                continue
            a, b, c = np.moveaxis(points[faces], 1, 0)
            e1, e2 = b - a, c - a
            n = np.cross(e1, e2)
            size = np.linalg.norm(n, axis=1)
            keep = size > 1e-9
            a, e1, e2, n, size = a[keep], e1[keep], e2[keep], n[keep] / size[keep, None], size[keep] / 2
            thin, least = 0.0, math.inf
            for i in range(len(a)):
                k = min(400, max(1, math.ceil(max(np.linalg.norm(e1[i]), np.linalg.norm(e2[i]), np.linalg.norm(e2[i] - e1[i])) / 3)))
                u, v = (g.ravel() for g in np.meshgrid((np.arange(k) + 0.33) / k, (np.arange(k) + 0.33) / k))
                u, v = u[u + v < 1], v[u + v < 1]
                facing = np.flatnonzero(n @ n[i] < -math.cos(math.radians(25)))
                depth = ((a[facing] - a[i]) @ n[i])[:, None] + np.stack([np.zeros(len(facing)), e1[facing] @ n[i], e2[facing] @ n[i]], 1)
                facing = facing[(depth.max(1) > -WALL) & (depth.min(1) < 0)]
                if not len(facing):
                    continue
                p = a[i] + u[:, None] * e1[i] + v[:, None] * e2[i]
                h = np.cross(-n[i], e2[facing])
                det = (e1[facing] * h).sum(1)
                w = p[:, None] - a[facing]
                q = np.cross(w, e1[facing])
                s1, s2, t = (w * h).sum(2) / det, -(q @ n[i]) / det, (q * e2[facing]).sum(2) / det
                t = np.where((s1 >= -1e-9) & (s2 >= -1e-9) & (s1 + s2 <= 1 + 1e-9) & (t > 1e-3), t, math.inf).min(1)
                thin += size[i] * (t < WALL - 0.1).mean()                     # 0.1 mm for the flat triangles of round walls
                least = min(least, t.min())
            if thin > SPOTS:
                self.fail("walls", f"{name}: {s.name} has {thin:.0f} mm2 of wall thinner than {WALL} mm, down to {least:.1f} mm")

    def loads(self, name, d):
        masses, g, dish = d.masses(), LOADS["gravity"], self.d.seats["pour_dish"][1] if name == "pour" else None
        for j in d.joints.values():
            tree = [j.child]
            for b in tree:
                tree += [c for c, k in d.parent.items() if k.parent == b]
            loads = [masses[b] + (b,) for b in tree if b in masses]
            if dish in tree:
                loads.append((LOADS["dish_kg"], self.d.seats["pour_dish"][2][:3, 3], dish))
            mass = sum(m for m, _, _ in loads)
            worst = {u: [0.0, 0.0] for u in j.units}                          # force or torque along the axis, moment
            for t in self.poses[name]:
                frame = t[j.child]
                axis = frame[:3, :3] @ j.axis
                com = sum(m * (t[b][:3, :3] @ c + t[b][:3, 3]) for m, c, b in loads) / mass
                for u in j.units:
                    moving = [D.bounds(s.shape) for s in d.solids if s.unit == u and s.side == "moving"]
                    at = frame[:3, :3] @ np.mean([(b[:3] + b[3:]) / 2 for b in moving], 0) + frame[:3, 3]
                    parts = [np.cross(com - at, [0, 0, -mass * g / 1000])]
                    along = mass * g * abs(axis[2])
                    if d.spin and d.spin.child in tree:
                        chuck = t[d.spin.child] @ d.frames[d.chuck]
                        parts += [np.cross(chuck[:3, 3] - at, [0, 0, LOADS["closing_force_N"] / 1000]), chuck[:3, 2] * LOADS["closing_torque_Nm"]]
                        along += LOADS["closing_force_N"] * abs(axis[2])
                    if j.rotary:
                        along = sum(abs(p @ axis) for p in parts)
                        across = sum(np.linalg.norm(p - (p @ axis) * axis) for p in parts)
                    else:
                        across = sum(np.linalg.norm(p) for p in parts)
                    worst[u] = [max(worst[u][0], along), max(worst[u][1], across)]
            kinds, drive = {u: d.kind(u) for u in j.units}, "torque_Nm" if j.rotary else "force_N"
            self.measures[f"load of {name}.{j.name}"] = {"mass_kg": round(mass, 2), drive: round(max(w[0] for w in worst.values()), 2), "moment_Nm": round(max(w[1] for w in worst.values()), 2)}
            for need, rating, unit in ((lambda u: worst[u][0], drive, drive.split("_")[1]), (lambda u: worst[u][1], "moment_Nm", "Nm across the axis"), (lambda u: mass, "payload_kg", "kg")):
                if not any(k[rating] >= FACTOR * need(u) - 1e-6 for u, k in kinds.items()):
                    self.fail("drives", f"{name}: joint {j.name} carries {min(need(u) for u in j.units):.2f} {unit}, no unit is rated for {FACTOR} times that")

    # ---- the bodies ----
    def prepare(self):
        d = self.d
        self.boxes = {n: [D.bounds(s.shape) for s in m.solids] for n, m in d.stations.items()}
        self.meshes = {n: [D.mesh(s.shape) for s in m.solids] for n, m in d.stations.items()}
        dish = D.read_step(D.INPUT / "dish_core.step")                        # SKIN smaller on every face
        self.items = {"vial": vial_body(), "cap": cap_body(), "dish": item([dish])}
        self.cache, self.known = {}, {}
        self.arm = {k: Body([D.mesh(D.solid_of(p), 0.3, 0.3) for p in v["shapes"]]) for k, v in ARM["bodies"].items()}
        block = lambda *boxes: Body([D.mesh(D.box(*b)) for b in boxes])  # noqa: E731
        self.fixed, self.outside, t, slab = [], {}, L["cells"]["wall"], 100
        for k, c in CELLS.items():
            w, h, z, x, p = c["width"], c["depth"], c["height"], d.layout["docks"][k], PORT["width"] / 2
            self.outside[k] = Thing("the outside", ("room", k), block((-slab, -slab, -slab, 0, h + slab, z), (w, -slab, -slab, w + slab, h + slab, z), (0, -slab, -slab, w, 0, z), (0, h, -slab, w, h + slab, z), (-slab, -slab, z, w + slab, h + slab, z + slab)))
            x = min(max(x, p + 0.1), w - p - 0.1)
            self.fixed.append(Thing(f"the bench of cell {k}", ("room", k), block((-t, -t, -ROOM["bench_top"], w + t, h + t, 0))))
            self.fixed.append(Thing(f"the wall of cell {k}", ("room", k), block((-t, -t, 0, 0, h + t, z), (w, -t, 0, w + t, h + t, z), (0, h, 0, w, h + t, z), (-t, -t, z, w + t, h + t, z + t), (0, -t, 0, x - p, 0, z), (x + p, -t, 0, w, 0, z), (x - p, -t, PORT["height"], x + p, 0, z))))
        w, h, z = ROOM["width"], ROOM["depth"], ROOM["height"]
        self.around = [Thing("the wall of the room", ("room", "room"), block((-slab, -slab, 0, 0, h + slab, z), (w, -slab, 0, w + slab, h + slab, z), (0, -slab, 0, w, 0, z), (0, h, 0, w, h + slab, z))),
                       Thing("the column", ("room", "room"), block(ROOM["column"])), Thing("the area in front of the door", ("room", "room"), block(ROOM["door"]))]
        self.vehicle = Thing("the mobile robot", ("robot", "base"), Body([D.mesh(D.solid_of(p)) for p in ROBOT["shapes"]]))
        self.shaker = [Thing("shaker base", ("shaker", "base"), Body([D.mesh(D.solid_of(p)) for p in SHAKER["base"]])), Thing("shaker plate", ("shaker", "plate"), Body([D.mesh(D.read_step(D.INPUT / SHAKER["plate_file"]))]))]
        self.stations = {n: [Thing(f"{n} {b}", (n, b), self.of(n, b)) for b in m.bodies if self.of(n, b)] for n, m in d.stations.items()}
        self.swept = {n: (np.full(3, np.inf), np.full(3, -np.inf)) for n in d.stations}
        self.poses = {n: [] for n in d.stations}

    def of(self, station, body, keep=lambda s: True, key=None):
        """The mesh of a body, or of some of its solids."""
        if (station, body, key) not in self.cache:
            m = [self.meshes[station][i] for i, s in enumerate(self.d.stations[station].solids) if s.body == body and keep(s)]
            self.cache[station, body, key] = Body(m) if m else None
        return self.cache[station, body, key]

    def fingers(self, opening):
        if ("fingers", opening) not in self.cache:
            f, w = ARM["gripper"]["finger"], opening / 2
            self.cache["fingers", opening] = Body([D.mesh(D.box(f[0] + w, f[1], f[2], f[3] + w, f[4], f[5])), D.mesh(D.box(-f[3] - w, f[1], f[2], -f[0] - w, f[4], f[5]))])
        return self.cache["fingers", opening]

    def arm_things(self, arm, opening):
        return [Thing(f"{arm} {k}", (arm, v["frame"]), self.arm[k]) for k, v in ARM["bodies"].items()] + [Thing(f"{arm} fingers", (arm, "tool"), self.fingers(opening))]

    def bodies(self):
        """Everything but the arms and the items."""
        return self.fixed + self.shaker + [self.vehicle] + [t for v in self.stations.values() for t in v]

    @staticmethod
    def on_shelf(pose):
        return D.robot_frame(pose) @ D.shift(0, 0, SHELF["top"])

    def state(self, q):
        """Frames of all bodies in the room for the axis values of every program. Keys are (machine, body)."""
        out = {("room", k): f for k, f in self.host.items()}
        out["room", "room"] = I4
        out["shaker", "base"] = out["shaker", "plate"] = self.host["b"] @ self.d.at["shaker"]
        for name, v in q.items():
            key = name, v.tobytes()
            if key not in self.known:
                if len(self.known) > 4000:
                    self.known.clear()
                self.known[key] = self.frames(name, v)
            out.update(self.known[key])
        return out

    def frames(self, name, v):
        if name in self.arm_at:
            return {(name, b): self.arm_at[name] @ t for b, t in {"base": I4, **D.arm_frames(v)}.items()}
        if name == "robot":
            return {("robot", "base"): D.robot_frame(v), ("carrier", "base"): self.on_shelf(v) @ self.d.at["carrier"]}
        if name in self.d.stations and name != "carrier":
            m = self.d.stations[name]
            f = self.host[D.STATIONS[name]] @ self.d.at[name]
            return {(name, b): f @ t for b, t in m.pose(dict(zip(m.joints, v))).items()}
        return {}

    # ---- 4. the replay ----
    def replay(self):
        self.begin()
        steps = [s for p in self.d.programs.values() for s in p if s.end is not None and s.kind not in ("wait", "signal")]
        starts, ends = {}, {}
        for s in steps:
            if s.kind != "move" or (s.q0 != s.q1).any():
                starts.setdefault(s.start, []).append(s)
                ends.setdefault(s.end, []).append(s)
        times = sorted({*starts, *ends})
        for t, after in zip(times, times[1:] + [None]):
            self.play(t, ends.get(t, []), starts.get(t, []), after)
        self.finish()

    def begin(self):
        d = self.d
        self.q = {k: v.copy() for k, v in d.start.items() if k != "carrier"}
        self.opening, self.chuck_open, self.clamp_open, self.now, self.running, self.lowest = dict(d.opening), True, True, 0.0, {}, (math.inf, "")
        self.where = {**{v: f"rack_{v}" for v in VIALS}, **{f"dish_{i}": f"rack_dish_{i}" for i in (1, 2, 3)}, **{c: f"cap_seat_{c[-1]}" for c in CAPS}}
        self.offset = {}                                                      # item -> frame in the body that carries it, if not in a seat
        self.done = {v: [] for v in VIALS}
        self.full = {f"dish_{i}": True for i in (1, 2, 3)}
        self.threaded, self.screwed, self.table, self.doubt, self.who, self.shaking, self.seen = False, False, None, set(), "at the start", [], None
        self.reach = {k: [v.copy(), v.copy()] for k, v in self.q.items() if len(v)}
        for n in d.stations:
            self.record(n, d.start[n], d.start[n])
        if not (0 < self.q["robot"][0] < ROOM["width"] and 0 < self.q["robot"][1] < ROOM["depth"]):
            self.fail("route", "the mobile robot starts outside the room")
        self.sweep(0.0, 0.0)

    def play(self, t, ends, starts, after):
        """What happens at the time t, and the moves from then to the time `after`."""
        self.now = t
        for s in ends:
            self.running.pop(s.program, None)
            self.q[s.program] = s.q1
        for s in ends:
            self.who = f"{s} ({t:.1f} s)"
            self.end_of(s)
        for s in starts:
            self.running[s.program] = s
            self.who = f"{s} ({t:.1f} s)"
            self.start_of(s)
        if any(s.kind != "move" for s in ends + starts):
            self.table = None
            self.sweep(t, t)
        if after is not None:
            self.sweep(t, after)

    def values(self, t):
        out = dict(self.q)
        for k, s in self.running.items():
            if s.kind == "move":
                out[k] = s.q1 if t >= s.end else s.q0 + (s.q1 - s.q0) * (t - s.start) / (s.end - s.start)
        return out

    def say(self, text, check="handling"):
        self.fail(check, f"{self.who}: {text}")

    def start_of(self, s):
        if s.kind == "move":
            if s.program == "robot":
                for k, v in self.where.items():
                    if v in D.SEATS["carrier"] and "cap" not in self.done.get(k, []):
                        self.say(f"{k} rides on the mobile robot without a cap", "transport")
                return
            low, high = self.reach[s.program]
            self.reach[s.program] = [np.minimum(low, s.q1), np.maximum(high, s.q1)]
            if s.program == "cap":
                self.screwing(s)
            self.powder(s)
            if s.program in self.d.stations:
                self.record(s.program, s.q0, s.q1)
        elif s.kind == "dose":
            self.dose()
        elif s.kind == "shake":
            got = [v for v in VIALS if self.where[v].startswith("shaker")]
            if not got:
                self.say("the shaker runs empty")
            for v in got:
                if "cap" not in self.done[v]:
                    self.say(f"{v} is shaken without a cap")
            self.shaking = got
        elif s.kind == "photo":
            self.seen = self.vial_at("photo_vial")
            self.photo()

    def end_of(self, s):
        if s.kind == "move":
            if s.program == "cap":
                self.threaded = self.screwed
        elif s.kind == "open":
            self.open_gripper(s)
        elif s.kind == "close":
            self.close_gripper(s)
        elif s.kind == "chuck":
            (self.close_chuck if s.value == "close" else self.open_chuck)()
        elif s.kind == "clamp":
            self.clamp(s.value == "open")
        elif s.kind == "shake":
            for v in self.shaking:
                if self.where[v].startswith("shaker"):
                    self.done[v].append("shaken")
        elif s.kind == "photo" and self.seen and self.seen == self.vial_at("photo_vial"):
            self.done[self.seen].append("photo")

    def finish(self):
        d, start = self.d, self.d.start
        for text in d.stuck:
            self.fail("returned", text)
            self.fail("time", text)
        for v, got in self.done.items():
            prepared = got[:3] == ORDER[:3]
            shaken = prepared and "shaken" in got
            seen = shaken and "photo" in got[got.index("shaken"):]
            for check, ok in (("prepared", prepared), ("shaken", shaken), ("photographed", seen)):
                if not ok:
                    self.fail(check, f"{v} has gone through {', '.join(got) or 'nothing'}, needs {', '.join(ORDER)}")
        self.whole = not any(self.problems[k] for k in ("prepared", "shaken", "photographed"))
        for k, v in self.where.items():
            if k[:3] != "cap" and v != f"rack_{k}":
                self.fail("returned", f"at the end {k} is not in its place in the rack")
        for k, v in self.q.items():
            for i, (a, b) in enumerate(zip(v, start[k])):
                round_trip = k[:3] == "arm" or k == "robot" and i == 2 or k in d.stations and list(d.stations[k].joints.values())[i].rotary
                if abs(a - b) > 0.01 and not (round_trip and abs((a - b + 180) % 360 - 180) < 0.01):
                    self.fail("returned", f"at the end axis {i + 1} of {k} is at {a:g}, not at its start {b:g}")
        if not self.chuck_open or not self.clamp_open:
            self.fail("returned", "at the end the chuck or the clamp is closed")
        for k, (low, high) in self.reach.items():
            if k == "robot":
                continue
            for i, (a, b) in enumerate(zip(low, high)):
                joint = None if k[:3] == "arm" else list(d.stations[k].joints.values())[i]
                limits, least, name = (ARM["ranges"][i], AXIS, f"axis {i + 1} of {k}") if joint is None else (joint.range, STROKE, f"{k}.{joint.name}")
                if limits and min(a - limits[0], limits[1] - b) < least - 1e-6:
                    self.fail("end_stops", f"{name} moves from {a:g} to {b:g}, must stay {least} inside its range {limits}")
        kg = sum(m for m, _ in d.stations["carrier"].masses().values())
        if kg > SHELF["load_kg"]:
            self.fail("transport", f"the carrier weighs {kg:.2f} kg, the shelf takes {SHELF['load_kg']} kg")
        if d.seconds > LIMITS["time_s"] + SLACK:
            self.fail("time", f"the last step ends after {d.seconds:.1f} s, at most {LIMITS['time_s']} s are allowed")
        self.measures.update({"smallest_clearance_mm": [round(self.lowest[0], 2), self.lowest[1]], "seconds": round(d.seconds, 1), "carrier_kg": round(kg, 2)})

    # -- items --
    def carried(self, k):
        """(machine, body) that carries an item, and the frame of the item in it."""
        at = self.where[k]
        if at in self.arm_at:
            return (at, "tool"), self.offset[k]
        if at == "chuck":
            return ("cap", self.d.stations["cap"].spin.child), self.offset[k]
        if at in self.where:                                                  # a cap on a vial
            c, f = self.carried(at)
            return c, f @ D.shift(0, 0, CAP["seat_on_vial"])
        station, body, frame = self.d.seats[at]
        return (station, body), frame

    def pose_of(self, k, state=None):
        c, f = self.carried(k)
        return (state or self.state(self.q))[c] @ f

    def vial_at(self, seat):
        return next((k for k, v in self.where.items() if v == seat), None)

    def resting(self, seat, s):
        """An item is handed over at a seat: its machine has to stand still, the mobile robot also has to be docked."""
        station = self.d.seats[seat][0]
        program = "robot" if station == "carrier" else station
        for o in self.d.programs.get(program, []):
            if o.kind not in ("wait", "signal") and o.end is not None and o.start < s.end - 1e-9 and o.end > s.start + 1e-9:
                self.say(f"the gripper works at {seat} during {o}", "docking" if program == "robot" else "handling")
                break
        if program == "robot":
            pose = self.d.docks[s.program[-1]]
            off = self.q["robot"] - pose
            if np.linalg.norm(off[:2]) > 0.2 + SLACK or abs((off[2] + 180) % 360 - 180) > 0.05 + SLACK:
                self.say(f"the gripper works at {seat}, but the mobile robot stands at {np.round(self.q['robot'], 2).tolist()}, not at the dock {np.round(pose, 2).tolist()}", "docking")

    # -- the grippers --
    def close_gripper(self, s):
        k, arm = s.value, s.program
        if arm in self.where.values():
            return self.say("the gripper already holds something")
        if self.where[k] not in self.d.seats:
            return self.say(f"{k} cannot be gripped, it is held by {self.where[k]}")
        self.resting(self.where[k], s)
        tool, m = self.state(self.q)[arm, "tool"], self.pose_of(k)
        t = np.linalg.inv(m) @ tool
        p = t[:3, 3]
        if k[:4] == "vial":
            ok, width = abs(t[2, 0]) <= math.sin(ONE) and math.hypot(p[0], p[1]) <= 0.5 + SLACK and 11 - SLACK <= p[2] <= 34 + SLACK, VIAL["body"]["diameter"]
        else:
            h = DISH["handle"]
            ok, width = abs(t[1, 0]) >= math.cos(ONE) and abs(p[1]) <= 0.5 + SLACK and all(h[i] + 4 - SLACK <= p[i] <= h[i + 3] - 4 + SLACK for i in (0, 2)), h[4] - h[1]
        if not ok:
            self.say(f"the gripper closes, but {k} is not between its fingers as required (grip point at {np.round(p, 2).tolist()} in the frame of the item)")
            if np.linalg.norm(p) > 100:
                return
        if self.opening[arm] < width:
            self.say(f"the gripper closes on {k} from an opening of {self.opening[arm]:g} mm")
        if self.where[k] == "cap_vial" and not self.clamp_open:
            self.say(f"{k} is taken while the clamp is closed")
        self.where[k], self.offset[k], self.opening[arm] = arm, np.linalg.inv(tool) @ m, float(width)

    def open_gripper(self, s):
        arm, opening = s.program, s.value
        k = next((k for k, v in self.where.items() if v == arm), None)
        if k:
            if opening < self.opening[arm] + 1:
                self.say(f"the gripper has to open by at least 1 mm to release {k}")
            m, seat, state = self.pose_of(k), None, self.state(self.q)
            for name, (station, body, frame) in self.d.seats.items():
                if (k[:4] in name or station in ("shaker", "carrier") and k[:4] == "vial") and name not in self.where.values():
                    f = state[station, body] @ frame
                    straight = all(angle(m[:3, i], f[:3, i]) <= 1 + SLACK for i in ((2,) if k[:4] == "vial" else (0, 1, 2)))
                    if np.linalg.norm(m[:3, 3] - f[:3, 3]) <= 0.5 + SLACK and straight:
                        seat = name
            if seat:
                self.resting(seat, s)
            else:
                self.say(f"{k} is released at {np.round(m[:3, 3], 2).tolist()} in the room, where no free seat is")
                seat = f"rack_{k}"
            self.where[k] = seat
            self.offset.pop(k)
        self.opening[arm] = opening

    # -- the capping station --
    def chuck_frame(self, state):
        m = self.d.stations["cap"]
        return state["cap", m.spin.child] @ m.frames[m.chuck]

    def clamp(self, is_open):
        m, v = self.d.stations["cap"], self.vial_at("cap_vial")
        if is_open == self.clamp_open:
            return
        self.clamp_open = is_open
        if not is_open:
            f = self.state(self.q)["cap", m.raw["units"][m.clamp]["fixed"]] @ m.frames[m.clamp]
            if not v:
                self.say("the clamp closes on nothing")
            else:
                p, heights = np.linalg.inv(f) @ self.pose_of(v), m.kind(m.clamp)["jaws"]["heights"]
                if abs(p[2, 2] - 1) > 1e-6 or math.hypot(p[0, 3], p[1, 3]) > CENTRED or not heights[0] >= p[2, 3] - SLACK or not heights[1] <= p[2, 3] + VIAL["body"]["to"] + SLACK:
                    self.say("the jaws of the clamp do not meet the body of the vial")

    def in_clamp(self, state):
        """The vial in the capping station, seen from the clamp."""
        m = self.d.stations["cap"]
        return np.linalg.inv(state["cap", m.raw["units"][m.clamp]["fixed"]] @ m.frames[m.clamp]) @ self.pose_of(self.vial_at("cap_vial"), state)

    def close_chuck(self):
        if not self.chuck_open:
            return
        m, state = self.d.stations["cap"], self.state(self.q)
        f, fingers = self.chuck_frame(state), m.kind(m.chuck)["fingers"]["box"]
        if f[2, 2] < 0.999999:
            self.say("the chuck does not point down")
        for k in CAPS:
            c, up = self.pose_of(k)[:3, 3], self.pose_of(k)[2, 2]
            if self.where[k] in self.d.seats and up > math.cos(ONE) and np.linalg.norm((c - f[:3, 3])[:2]) <= CENTRED and min(c[2] + CAP["height"], f[2, 3] + fingers[5]) - max(c[2], f[2, 3]) >= 5 - SLACK:
                self.offset[k] = np.linalg.inv(state["cap", m.spin.child]) @ self.pose_of(k)
                self.where[k] = "chuck"
                break
        else:
            self.say("the chuck closes, but no parked cap stands on its axis within 0.3 mm with at least 5 mm of its height between the fingers")
        self.chuck_open = False

    def open_chuck(self):
        if self.chuck_open:
            return
        k = next((k for k in CAPS if self.where[k] == "chuck"), None)
        if k:
            v = self.vial_at("cap_vial")
            if self.threaded and v:
                self.where[k] = v
                self.done[v].append("cap")
                if self.clamp_open:
                    self.say("the cap is released while the vial is not clamped")
            else:
                self.say("the chuck drops the cap")
                self.where[k] = "cap_seat_" + k[-1]
            self.offset.pop(k)
        self.chuck_open, self.threaded = True, False

    def screwing(self, s):
        """Whether a move of the chuck screws its cap on, and complaints about a wrong way."""
        k, v, self.screwed = next((k for k in CAPS if self.where[k] == "chuck"), None), self.vial_at("cap_vial"), False
        if not k:
            if not self.chuck_open:
                self.say("the closed chuck is empty")
            return
        if self.threaded:
            return self.say("the cap is screwed on, the chuck has to open before it moves")
        if not v:
            return
        s0, s1 = self.state({**self.q, "cap": s.q0}), self.state({**self.q, "cap": s.q1})
        c0, c1 = self.pose_of(k, s0)[:3, 3], self.pose_of(k, s1)[:3, 3]
        start = self.pose_of(v)[:3, 3] + [0, 0, CAP["seat_on_vial"] + THREAD]
        m = self.d.stations["cap"]
        i = list(m.joints).index(m.spin.name)
        turned = (s.q1[i] - s.q0[i]) * self.chuck_frame(s0)[2, 2]
        still = all(abs(s.q1[n] - s.q0[n]) < 1e-6 for n, j in enumerate(m.joints.values()) if j.rotary and n != i) and np.abs(self.in_clamp(s1) - self.in_clamp(s0)).max() < 0.1
        if still and np.linalg.norm((c0 - start)[:2]) <= CENTRED and abs(c0[2] - start[2]) <= 0.2 + SLACK and abs(turned + 360 * CAP["turns"]) <= 1 + SLACK and abs(c0[2] - c1[2] - THREAD) <= 0.1 + SLACK and np.linalg.norm((c1 - c0)[:2]) <= 0.1 + SLACK:
            if self.clamp_open:
                self.say("the cap is screwed on while the vial is not clamped")
            if "cap" in self.done[v]:
                self.say(f"{v} already has a cap")
            self.screwed = True
            return
        for u in np.linspace(0, 1, 41):
            c = self.pose_of(k, self.state({**self.q, "cap": s.q0 + (s.q1 - s.q0) * u}))[:3, 3]
            if np.linalg.norm((c - start)[:2]) < 22.5 and c[2] < start[2] - 0.2:
                self.say("the cap is pushed onto the vial without being screwed on")
                break

    def record(self, n, q0, q1):
        """Poses of a station during a move, for the loads, and the box that it fills in its cell or on the shelf."""
        m = self.d.stations[n]
        for u in np.linspace(0, 1, min(1000, max([math.ceil(abs(b - a) / 5) for a, b in zip(q0, q1)], default=0)) + 1):
            self.poses[n].append(m.pose(dict(zip(m.joints, q0 + (q1 - q0) * u))))
        count = min(2000, max([math.ceil(abs(b - a) / 2) for a, b in zip(q0, q1)], default=0))
        low, high = self.swept[n]
        for u in np.linspace(0, 1, count + 1):
            for b, f in m.pose(dict(zip(m.joints, q0 + (q1 - q0) * u))).items():
                if self.of(n, b):
                    a, c = extent(self.of(n, b), self.d.at[n] @ f)
                    low, high = np.minimum(low, a), np.maximum(high, c)
        self.swept[n] = low, high

    # -- powder and water --
    def powder(self, s):
        """Watches every open vial with something in it and every dish that still holds powder during a move."""
        path = lambda k, n: [self.pose_of(k, self.state({**self.q, s.program: s.q0 + (s.q1 - s.q0) * u})) for u in np.linspace(0, 1, n)]  # noqa: E731
        mine = lambda k: self.carried(k)[0][0] == s.program  # noqa: E731
        for k, v in self.done.items():
            if v and "cap" not in v and mine(k) and min(m[2, 2] for m in path(k, 11)) < math.cos(math.radians(10 + SLACK)):
                self.say(f"{k} is open and tilted by more than 10 degrees", "powder_and_water")
        low, high = DISH["powder_leaves"][0], DISH["powder_leaves"][1] - 0.01   # room for rounding
        for k in [k for k, v in self.full.items() if v and mine(k)]:
            way = path(k, 91)
            base = np.linalg.inv(self.host["a"] @ self.d.at["pour"])
            angles = np.degrees(np.unwrap([math.radians(tilt(base @ m)) for m in way]))
            side = max(abs(m[2, 1]) for m in way)
            if self.where[k] != "pour_dish":
                if min(m[2, 2] for m in way) < math.cos(math.radians(10 + SLACK)):
                    self.say(f"{k} is tilted by more than 10 degrees with powder in it", "powder_and_water")
                continue
            if side > 0.02 or angles.min() < -2:
                self.say(f"the cradle tilts {k} to the side or back", "powder_and_water")
            v = self.vial_at("pour_vial")
            for i, (m, a) in enumerate(zip(way, angles)):
                if a < low or not self.full[k]:
                    continue
                if not v or self.done[v]:
                    self.say(f"{k} is poured, but no new open vial stands in the pouring station", "powder_and_water")
                    self.full[k] = False
                    break
                state = self.state({**self.q, "pour": s.q0 + (s.q1 - s.q0) * i / 90})
                for p in DISH["lip"]:
                    if (end := self.fall(m, np.array(p, float), v, state)) is not None:
                        self.say(f"powder leaves {k} at {a:.0f} degrees and ends at {np.round(end, 1).tolist()} in the room, not in {v}", "powder_and_water")
                        self.full[k] = False                                  # the process goes on, this costs one check
                        self.done[v].append("powder")
                        break
                if a >= high and self.full[k]:
                    self.full[k] = False
                    self.done[v].append("powder")

    def fall(self, dish, lip, vial, state):
        """Follows one grain from the lip: it falls straight down and slides on surfaces steeper than 45 degrees. None if it ends in the vial."""
        p = (dish @ np.append(lip, 1))[:3]
        mouth = self.pose_of(vial, state)[:3, 3] + [0, 0, MOUTH]
        tris = np.concatenate([self.of("pour", b).triangles @ state["pour", b][:3, :3].T + state["pour", b][:3, 3] for b in self.d.stations["pour"].bodies if self.of("pour", b)])
        a, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
        n = np.cross(e1, e2)
        n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        flat = e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]
        up = (np.abs(flat) > 1e-9) & (n[:, 2] > 1e-6)                          # a grain only lands on faces that look up
        a, e1, e2, n, flat = a[up], e1[up], e2[up], n[up], flat[up]
        lift = 0.0
        if p[2] < mouth[2]:
            return p
        for _ in range(2000):
            dx, dy = p[0] - a[:, 0], p[1] - a[:, 1]
            s, t = (dx * e2[:, 1] - dy * e2[:, 0]) / flat, (e1[:, 0] * dy - e1[:, 1] * dx) / flat
            z = a[:, 2] + s * e1[:, 2] + t * e2[:, 2]
            hit = np.flatnonzero((s >= -1e-9) & (t >= -1e-9) & (s + t <= 1 + 1e-9) & (z <= p[2] + lift))
            i = hit[np.argmax(z[hit])] if len(hit) else None
            if i is None or z[i] < mouth[2]:
                p = np.array([p[0], p[1], mouth[2]])
                return None if np.linalg.norm(p[:2] - mouth[:2]) <= VIAL["mouth"] / 2 + SLACK else p
            p = np.array([p[0], p[1], z[i]])
            if n[i, 2] > math.cos(math.radians(45)) + 1e-6:
                return p
            down = n[i, :2] / np.linalg.norm(n[i, :2])
            p[:2] += 0.4 * down
            lift = 2.0
        return p

    def dose(self):
        v = self.vial_at("pour_vial")
        if not v or self.done[v] != ["powder"]:
            return self.say("water is given, but no vial with powder and without water stands in the pouring station")
        self.done[v].append("water")
        t = self.state(self.q)["pour", self.d.nozzle.body]
        o, axis = (t @ np.append(self.d.outlet, 1))[:3], t[:3, :3] @ self.d.jet
        mouth = self.pose_of(v)[:3, 3] + [0, 0, MOUTH]
        if axis[2] > -0.7071:
            return self.say("the nozzle points down by less than 45 degrees", "powder_and_water")
        length = (mouth[2] - o[2]) / axis[2]
        end = o + length * axis
        low, high = LIMITS["nozzle_above_mouth"]
        if np.linalg.norm((end - mouth)[:2]) > 4 + SLACK or not low - SLACK <= o[2] - mouth[2] <= high + SLACK:
            return self.say(f"the water jet meets the plane of the mouth {np.linalg.norm((end - mouth)[:2]):.1f} mm off its axis from {o[2] - mouth[2]:.1f} mm above, "
                            f"needs at most 4 mm and {low} to {high} mm", "powder_and_water")
        frame = I4.copy()
        side = np.cross(axis, [1, 0, 0])
        side /= np.linalg.norm(side)
        frame[:3, 0], frame[:3, 1], frame[:3, 2], frame[:3, 3] = side, np.cross(axis, side), axis, o + 0.05 * axis
        self.jet = Thing("the water jet", ("room", "room"), rod(3, length - 0.1), frame)

    # -- the photo --
    def photo(self):
        """The camera has to see the vial, and no straight line may lead from the vial to the outside."""
        m, v, state = self.d.stations["photo"], self.vial_at("photo_vial"), self.state(self.q)
        if not v:
            return self.say("a photo is taken, but no vial stands in the photo station")
        key = tuple(np.round(self.q["photo"], 3))
        if key in self.doubt:
            return
        self.doubt.add(key)
        see, f = m.kind(m.camera)["view"], state["photo", m.raw["units"][m.camera]["fixed"]] @ m.frames[m.camera]
        p = np.linalg.inv(f) @ self.pose_of(v)                                # the vial seen from the camera
        up = p[:3, 2]
        height, far = -(p[:3, 3] @ up), p[2, 3] - see["from"]
        off = p[:3, 3] + height * up
        if abs(up[2]) > 0.0175 or abs(off[0]) > 1 + SLACK or abs(off[1]) > 1 + SLACK:
            self.say(f"the camera does not look level at the axis of the vial (axis {np.round(up, 3).tolist()}, off by {np.round(off[:2], 1).tolist()} mm)", "dark")
        elif not see["height"][0] - SLACK <= height <= see["height"][1] + SLACK or not see["distance"][0] - SLACK <= far <= see["distance"][1] + SLACK:
            self.say(f"the camera looks at the vial {height:.1f} mm above its bottom from {far:.1f} mm away, needs {see['height']} and {see['distance']}", "dark")
        else:
            cone = rod(see["diameter"], far - VIAL["body"]["diameter"] / 2 - 1)
            for t in self.stations["photo"]:
                if collides(cone, f @ D.shift(0, 0, see["from"] + 0.3), t.mesh, state[t.body]):
                    self.say(f"{t.name} stands between the camera and the vial", "dark")
        tris = np.concatenate([t.mesh.triangles @ state[t.body][:3, :3].T + state[t.body][:3, 3] for t in self.stations["photo"]])
        n = 12000
        z = 1 - (2 * np.arange(n) + 1) / n
        a = np.arange(n) * math.pi * (3 - math.sqrt(5))
        rays = np.stack([np.sqrt(1 - z * z) * np.cos(a), np.sqrt(1 - z * z) * np.sin(a), z], 1)
        at, lit = self.pose_of(v)[:3, 3], np.zeros(3)
        for h in (3, 24, 44, 58):
            for r, angle in [(0, 0)] + [(12, math.pi * i / 3) for i in range(6)]:
                a, b, c = np.moveaxis(tris - (at + [r * math.cos(angle), r * math.sin(angle), h]), 1, 0)
                sides = [np.cross(x, y) for x, y in ((a, b), (b, c), (c, a))]
                ahead = (a * sides[1]).sum(1)
                hit = np.zeros(n, bool)
                for i in range(0, len(a), 400):
                    s = [rays @ w[i:i + 400].T for w in sides]
                    u = ahead[i:i + 400]
                    hit |= ((s[0] >= 0) & (s[1] >= 0) & (s[2] >= 0) & (u > 0) | (s[0] <= 0) & (s[1] <= 0) & (s[2] <= 0) & (u < 0)).any(1)
                if not hit.all():
                    lit = rays[np.flatnonzero(~hit)[0]]
        if lit.any():
            self.say(f"light reaches {v} from the direction {np.round(np.linalg.inv(self.host['b'])[:3, :3] @ lit, 2).tolist()} of the cell", "dark")

    # -- clearance --
    def pairs(self):
        """Everything that is compared in the present state: (thing, thing, needed distance, distance for the full score, check).
        A distance of None stands for the rule of the mobile robot: more room while it moves."""
        d, out = self.d, []
        m = d.stations["cap"]
        for key, make, is_open in (("chuck", m.fingers, self.chuck_open), ("jaws", m.jaws, self.clamp_open)):
            if (key, is_open) not in self.cache:
                self.cache[key, is_open] = Body([D.mesh(s) for s in make(is_open)])
        chuck = Thing("chuck fingers", ("cap", m.spin.child), self.cache["chuck", self.chuck_open])
        jaws = Thing("clamp jaws", ("cap", m.raw["units"][m.clamp]["fixed"]), self.cache["jaws", self.clamp_open])
        ride = [self.vehicle, *self.stations["carrier"]]
        there = {"a": [*(t for k in ("pour", "cap", "rack") for t in self.stations[k]), chuck, jaws], "b": [*self.stations["photo"], *self.shaker]}
        things = {k: Thing(k, *(self.carried(k)[i] if i == 0 else self.items[k[:-2]] if i == 1 else self.carried(k)[1] for i in range(3))) for k in self.where}
        cell_of = {k: t.body[0][-1] if t.body[0] in self.arm_at else None if t.rides else "b" if t.body[0] in ("shaker", "photo") else "a" for k, t in things.items()}
        for c in CELLS:
            arm = self.arm_things(f"arm_{c}", self.opening[f"arm_{c}"])
            moving, bench = arm[1:], self.fixed[0 if c == "a" else 2]
            for t in moving:                                                  # the arm against everything else
                out += [(t, o, CLEAR, CLEAR if o.body[0] == "shaker" else RESERVE, "clearance") for o in [bench, *there[c]]]
                out += [(t, o, None, RESERVE, "clearance") for o in ride]
                out.append((t, self.outside[c], 0, 0, "clearance"))
            order = [t.name.split(" ", 1)[1] for t in arm]
            for i, a in enumerate(arm):                                       # the arm against itself
                for j, b in enumerate(arm[:i]):
                    if i - j > (2 if order[i] in ("gripper", "fingers") else 1) and {order[i], order[j]} not in ({"wrist", "fingers"}, {"forearm", "column"}):
                        out.append((a, b, CLEAR, RESERVE, "clearance"))
            held = f"arm_{c}"
            for k, t in things.items():                                       # items may touch, but not run into anything
                if cell_of[k] in (c, None):
                    on = self.where.get(self.where[k])                        # where the vial of a cap is
                    out += [(t, a, 0 if not t.rides else None, 0, "items") for a in moving if not (held in (self.where[k], on) and a.name == held + " fingers")]
                    out += [(t, o, 0 if not t.rides else None, 0, "items") for o in [bench, *there[c]] if not (self.where[k] == "chuck" and o is chuck)]
                    if held in (self.where[k], on):
                        out.append((t, self.outside[c], 0, 0, "items"))
            out += [(o, r, DRIVE, DRIVE, "docking") for o in there[c] for r in ride]
        for k, t in things.items():
            out += [(t, r, 0, 0, "items") if t.rides else (t, r, None, 0, "items") for r in ride]
        names = list(things)
        for i, k in enumerate(names):
            for n in names[:i]:
                if self.where[k] != n and self.where[n] != k and (cell_of[k] == cell_of[n] or None in (cell_of[k], cell_of[n])):
                    a, b = things[k], things[n]
                    out.append((a, b, None if a.rides != b.rides else 0, 0, "items"))
        for n, s in d.stations.items():                                       # bodies of one station
            for i, x in enumerate(s.bodies):
                for y in s.bodies[:i]:
                    joint = s.parent[x] if s.parent[x].parent == y else s.parent.get(y) if y != "base" and s.parent[y].parent == x else None
                    own = lambda s: joint is not None and s.unit in joint.units  # noqa: B023, E731
                    for ka, kb in ((False, False),) if joint is None else ((False, False), (False, True), (True, False)):
                        a, b = (self.of(n, z, (lambda s, k=k: own(s) == k), (joint and joint.name, k)) for z, k in ((x, ka), (y, kb)))
                        if a and b:
                            out.append((Thing(f"{n} {x}", (n, x), a), Thing(f"{n} {y}", (n, y), b), CLEAR, RESERVE, "clearance"))
        for e in (chuck, jaws):
            out += [(e, o, 0 if o.body == e.body else CLEAR, 0 if o.body == e.body else RESERVE, "clearance") for o in [self.fixed[0], *(t for k in ("pour", "cap", "rack") for t in self.stations[k])] if not (o.body == e.body and e is chuck)]
            out.append((e, self.outside["a"], 0, 0, "clearance"))
        out.append((chuck, jaws, CLEAR, RESERVE, "clearance"))
        for r in ride + [t for t in things.values() if t.rides]:              # the mobile robot in the room
            out += [(r, o, DRIVE, DRIVE, "route") for o in self.fixed if r.body[0] == "robot" or "bench" not in o.name]
            out += [(r, o, ROUTE, ROUTE, "route") for o in self.around]
        if (s := self.running.get("pour")) and s.kind == "dose" and self.jet:
            arm = self.arm_things("arm_a", self.opening["arm_a"])
            out += [(self.jet, o, 0, 0, "powder_and_water") for o in [*arm, *there["a"], *ride, *(t for k, t in things.items() if self.where[k] != "pour_vial")]]
        else:
            self.jet = None
        if "shaker" in self.running:                                          # the plate moves on a circle
            more = SHAKER["circle"] / 2
            plate = lambda t: t.body == ("shaker", "plate")  # noqa: E731
            out = [(a, b, n + more, g + more, c) if plate(a) != plate(b) and "shaker" not in (a.body[0] if plate(b) else b.body[0]) and n is not None else (a, b, n, g, c) for a, b, n, g, c in out]
        return out

    def compile(self):
        """The pairs as arrays: indices into the list of things, distances, checks."""
        pairs, index, things = self.pairs(), {}, []
        rows = []
        for a, b, n, g, c in pairs:
            for t in (a, b):
                key = t.body, id(t.mesh), t.f.tobytes()
                if key not in index:
                    index[key] = len(things)
                    things.append(t)
            rows.append([index[t.body, id(t.mesh), t.f.tobytes()] for t in (a, b)])
        self.table = things, pairs, np.array(rows)
        self.known_gap = np.full(len(pairs), -1.0)                            # what the distance of each pair is at least, from the last measurement

    jet = None

    def way(self, t, q0, q1, state):
        """Longest way of any point of a thing in the room during a move, never less than the real one."""
        machine, name = t.body
        if t.rides:
            v0, v1 = q0["robot"], q1["robot"]
            if (v0 == v1).all():
                return 0.0
            p = t.mesh.points @ (np.linalg.inv(state["robot", "base"]) @ state[t.body] @ t.f)[:2, :3].T + (np.linalg.inv(state["robot", "base"]) @ state[t.body] @ t.f)[:2, 3]
            return np.linalg.norm((v1 - v0)[:2]) + math.radians(abs(v1[2] - v0[2])) * np.linalg.norm(p, axis=1).max()
        v0, v1 = q0.get(machine), q1.get(machine)
        if v0 is None or (v0 == v1).all():
            return 0.0
        w = np.abs(v1 - v0)
        p = t.mesh.points @ t.f[:3, :3].T + t.f[:3, 3]
        if machine in self.arm_at:
            if name == "base":
                return 0.0
            if name == "tool":
                p = p + [0, 0, ARM["wrist_to_grip"]]
            r = np.linalg.norm(p, axis=1).max()
            before = {"column": 0, "upper_arm": 0, "forearm": ARM["upper_arm"], "wrist": ARM["upper_arm"] + ARM["forearm"], "tool": ARM["upper_arm"] + ARM["forearm"]}[name]
            round_z = np.linalg.norm(p[:, :2], axis=1).max()
            arms = [before + r, before + r, before - ARM["upper_arm"] + r, round_z if name == "forearm" else r, r, round_z]
            count = {"column": 1, "upper_arm": 2, "forearm": 4, "wrist": 5, "tool": 6}[name]
            return sum(math.radians(w[i]) * arms[i] for i in range(count))
        s, b, chain, total = self.d.stations[machine], name, [], 0.0
        place = {j: i for i, j in enumerate(s.joints)}
        while b != "base":
            chain.append(s.parent[b])
            b = s.parent[b].parent
        for j in chain:
            v = w[place[j.name]]
            if j.rotary and v:
                far = 0.0
                for q in (q0, q1):
                    pose = s.pose(dict(zip(s.joints, q[machine])))
                    up = np.linalg.inv(pose[j.parent]) @ pose[name]
                    x = p @ up[:3, :3].T + up[:3, 3] - j.origin
                    far = max(far, np.linalg.norm(x - np.outer(x @ j.axis, j.axis), axis=1).max())
                v = math.radians(v) * (far + total)                             # total: way of the joints further out
            total += v
        return total

    def sweep(self, t0, t1):
        """Clearance from the time t0 to t1. Skips ahead only as far as the measured distance allows. t0 = t1: everything as it stands."""
        if self.table is None:
            self.compile()
        things, pairs, rows = self.table
        standing = t0 == t1
        q0, q1 = self.values(t0), self.values(t1)
        moving = {k for k in q0 if (q0[k] != q1[k]).any()}
        if not standing and not moving:
            return
        drives = "robot" in moving or "robot" in self.running
        states = {0.0: self.state(q0)}
        ways = np.array([self.way(t, q0, q1, states[0.0]) if not standing and (t.body[0] in moving or t.rides and "robot" in moving) else 0.0 for t in things])
        both = [extent(t.mesh, states[0.0][t.body] @ t.f) for t in things]
        low, high = np.array([b[0] for b in both]) - ways[:, None], np.array([b[1] for b in both]) + ways[:, None]
        a, b = rows.T
        gaps = np.linalg.norm(np.maximum(0, np.maximum(low[a] - high[b], low[b] - high[a])), axis=1)
        need = np.array([DRIVE if n is None and drives else max(n or 0, g) for _, _, n, g, _ in pairs])
        relative = np.where([p[0].body == p[1].body or p[0].rides and p[1].rides for p in pairs], 0.0, ways[a] + ways[b])
        before = self.known_gap
        least = np.maximum(before - relative, gaps)
        self.known_gap = np.maximum(least, 0)
        for i in np.flatnonzero((least < need + 1e-6 + (need == 0) * 0.5) & (standing | (relative > 0))):
            x, y, limit, goal, check = pairs[i]
            if limit is None:
                limit, goal, check = (DRIVE, DRIVE, "docking") if drives else (0, 0, check) if check == "items" else (CLEAR, goal, check)
            r, u, gap = relative[i], 0.0, before[i]
            if not standing and gap > goal:                                   # known from the last move
                u = min(1.0, (gap - goal) / r)
            while True:
                if u not in states:
                    states[u] = self.state(self.values(t0 + (t1 - t0) * u))
                pa, pb = states[u][x.body] @ x.f, states[u][y.body] @ y.f
                gap = apart(x.mesh, pa, y.mesh, pb)
                if gap < goal + NEAR:                                         # the boxes are close, measure
                    gap = distance(x.mesh, pa, y.mesh, pb)
                if limit and check == "clearance" and gap < self.lowest[0]:
                    self.lowest = gap, f"{x.name} and {y.name} at {t0 + (t1 - t0) * u:.1f} s"
                if gap < goal - 0.05 and goal > limit:
                    self.note(x, y, f"are {gap:.2f} mm apart, need {goal}", "reserve", t0 + (t1 - t0) * u)
                    goal = limit                                              # reported once per move
                if gap < limit - 0.05 or (not limit and gap <= 0):
                    for c in (check, "reserve") if check == "clearance" and pairs[i][3] <= limit else (check,):
                        self.note(x, y, f"are {gap:.2f} mm apart, need {limit}" if limit else "collide", c, t0 + (t1 - t0) * u)
                    break
                if r == 0 or u >= 1 or gap - goal >= (1 - u) * r:
                    break
                u = min(1.0, u + max(gap - goal, STEP[goal > 0]) / r)
            self.known_gap[i] = max(gap - (1 - u) * r, 0.0)

    def note(self, x, y, text, check, t):
        by = ", ".join(str(s) for s in self.running.values()) or self.who
        self.fail(check, f"{t:.1f} s, {by}: {x.name} and {y.name} {text}")


def grade(folder):
    """Problems per check and measures of a design."""
    try:
        design = D.Design(folder)
    except D.FormatError as error:
        return {k: [f"format: {error}"] for k in CHECKS}, {}
    c = Check(design)
    c.prepare()
    c.layout()
    c.replay()
    c.agreement()
    c.cad()
    if not c.whole:
        for k in MOTION:
            c.fail(k, "does not count, because not all samples are prepared, shaken and photographed")
    c.measures["made_parts"] = {n: sum(s.unit is None for s in m.solids) for n, m in design.stations.items()}
    c.measures["steps"] = {k: len(v) for k, v in design.programs.items()}
    return c.problems, c.measures


def points(problems):
    """Points per criterion."""
    return {k: sum(not problems[c] for c in v) for k, v in CRITERIA.items()}


if __name__ == "__main__":
    try:
        problems, measures = grade(sys.argv[1] if len(sys.argv) > 1 else "/app/output")
    except Exception:                                                         # a design that cannot be read or replayed gets 0 points
        traceback.print_exc()
        problems, measures = {k: ["the design cannot be graded"] for k in CHECKS}, {}
    got = points(problems)
    score = sum(got.values())
    for k, v in CRITERIA.items():
        print(f"{k}: {got[k]} of {len(v)}")
        for c in v:
            print(f"  {c}: {0 if problems[c] else 1}" + "".join(f"\n      {t}" for t in problems[c][:20]))
    print(f"score: {score} of {len(CHECKS)}")
    print(json.dumps(measures, indent=1))
    if len(sys.argv) < 2:
        out = Path("/logs/verifier")
        out.mkdir(parents=True, exist_ok=True)
        (out / "report.json").write_text(json.dumps({"points": {c: int(not v) for c, v in problems.items()}, "problems": problems, "measures": measures}, indent=1))
        (out / "reward.json").write_text(json.dumps({"reward": int(score == len(CHECKS)), "score": score, **got}))
