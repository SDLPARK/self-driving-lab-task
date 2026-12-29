"""Reads a design of the laboratory, checks its format, places every solid and works out when every step runs.
Also the kinematics of the robot arms.

    python3 /app/tools/lab.py            prints machines, bodies, joints, masses and times, or the first format error
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

INPUT = Path(__file__).resolve().parents[1] / "input"
LAB = json.loads((INPUT / "lab.json").read_text(encoding="utf-8"))
CATALOGUE = json.loads((INPUT / "catalogue.json").read_text(encoding="utf-8"))
ARM, ROBOT, SPEEDS, TIMES = LAB["arm"], LAB["robot"], LAB["speeds"], LAB["times"]
CELLS = {"a": LAB["cells"]["a"], "b": LAB["cells"]["b"]}
STATIONS = {"pour": "a", "cap": "a", "rack": "a", "photo": "b", "carrier": "shelf"}   # designed machines and where they stand
SEATS = {"rack": [f"rack_{k}_{i}" for k in ("vial", "dish") for i in (1, 2, 3)], "pour": ["pour_vial", "pour_dish"],
         "cap": ["cap_vial", "cap_seat_1", "cap_seat_2", "cap_seat_3"], "photo": ["photo_vial"], "carrier": ["carrier_1", "carrier_2"]}
ITEMS = [f"{k}_{i}" for k in ("vial", "dish", "cap") for i in (1, 2, 3)]
PROGRAMS = ("arm_a", "arm_b", "robot", "pour", "cap", "photo", "shaker")


class FormatError(Exception):
    pass


def need(ok, message):
    if not ok:
        raise FormatError(message)


def number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and abs(v) < 1e5


def vector(v, n, what):
    need(isinstance(v, list) and len(v) == n and all(number(c) for c in v), f"{what} must be a list of {n} numbers")
    return np.array(v, float)


def read_json(path, keys):
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, RecursionError) as error:
        raise FormatError(f"{path.name} is unreadable: {type(error).__name__}: {error}") from None
    need(isinstance(raw, dict), f"{path.name} must be an object")
    for key, kind in keys.items():
        need(isinstance(raw.get(key), kind), f"{path.name}: {key} is missing or has the wrong type")
    return raw


# ---- transforms ----
def shift(x=0.0, y=0.0, z=0.0):
    m = np.eye(4)
    m[:3, 3] = x, y, z
    return m


def turn(axis, degrees):
    x, y, z = axis
    a = math.radians(degrees)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
    return m


X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)


# ---- shapes ----
def box(x0, y0, z0, x1, y1, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def tube(z0, z1, d, bore=0, at=(0, 0)):
    axis = gp_Ax2(gp_Pnt(at[0], at[1], z0), gp_Dir(0, 0, 1))
    shape = BRepPrimAPI_MakeCylinder(axis, d / 2, z1 - z0).Shape()
    if bore:
        shape = BRepAlgoAPI_Cut(shape, BRepPrimAPI_MakeCylinder(axis, bore / 2, z1 - z0).Shape()).Shape()
    return shape


def capsule(z0, z1, d):
    """Every point within d/2 of the line from z0 to z1 on the z axis."""
    shape = tube(z0, z1, d)
    for z in (z0, z1):
        shape = BRepAlgoAPI_Fuse(shape, BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, z), d / 2).Shape()).Shape()
    return shape


def solid_of(p):
    """A shape of lab.json or catalogue.json."""
    return box(*p["box"]) if "box" in p else tube(*p["tube"]) if "tube" in p else capsule(*p["capsule"])


def placed(shape, m):
    t = gp_Trsf()
    t.SetValues(*(float(v) for v in np.asarray(m)[:3].ravel()))
    return BRepBuilderAPI_Transform(shape, t, True).Shape()


def explore(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def volume(shape):
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, p)
    c = p.CentreOfMass()
    return p.Mass(), np.array([c.X(), c.Y(), c.Z()])


def bounds(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    b.SetGap(0.0)
    return np.array(b.Get())


def mesh(shape, linear=0.05, angular=0.5):
    """Triangles of a shape as (points, faces), outward."""
    BRepMesh_IncrementalMesh(shape, linear, False, angular, False)
    points, faces, n = [], [], 0
    for f in explore(shape, TopAbs_FACE):
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(TopoDS.Face_s(f), loc)
        if t is None:
            continue
        tr = loc.Transformation()
        points += [[p.X(), p.Y(), p.Z()] for p in (t.Node(i).Transformed(tr) for i in range(1, t.NbNodes() + 1))]
        flip = f.Orientation() == TopAbs_REVERSED
        for i in range(1, t.NbTriangles() + 1):
            a, b, c = t.Triangle(i).Get()
            faces.append([n + a - 1, n + (c if flip else b) - 1, n + (b if flip else c) - 1])
        n += t.NbNodes()
    return np.array(points, float), np.array(faces, int)


def read_step(path):
    need(path.is_file() and not path.is_symlink(), f"{path.parent.name}/{path.name} is missing")
    need(path.stat().st_size < 2e7, f"{path.name} is larger than 20 MB")
    reader = STEPControl_Reader()
    need(reader.ReadFile(str(path)) == IFSelect_RetDone, f"{path.name} is not a readable STEP file")
    reader.TransferRoots()
    solids = list(explore(reader.OneShape(), TopAbs_SOLID))
    need(len(solids) == 1, f"{path.name} contains {len(solids)} solids, must be exactly 1")
    need(BRepCheck_Analyzer(solids[0]).IsValid(), f"{path.name} is not a valid solid")
    need(volume(solids[0])[0] > 1, f"{path.name} has no positive volume")
    return solids[0]


# ---- robot arm ----
def arm_frames(q):
    """Frames of the arm in its base frame for the six axis values (degrees): column, upper arm, forearm, wrist, tool.
    The tool frame has its origin at the grip point, z along the fingers and x in the closing direction."""
    column = turn(Z, q[0])
    upper = column @ shift(0, 0, ARM["shoulder_height"]) @ turn(Y, q[1])
    fore = upper @ shift(0, 0, ARM["upper_arm"]) @ turn(Y, q[2]) @ turn(Z, q[3])
    wrist = fore @ shift(0, 0, ARM["forearm"]) @ turn(Y, q[4])
    return {"column": column, "upper_arm": upper, "forearm": fore, "wrist": wrist, "tool": wrist @ turn(Z, q[5]) @ shift(0, 0, ARM["wrist_to_grip"])}


def arm_solutions(tool, near=(0, 0, 0, 0, 0, 0)):
    """All axis values within the ranges that bring the tool frame to `tool` (4 x 4, in the base frame of the arm), the closest to `near` first."""
    tool, out = np.asarray(tool, float), []
    w = tool[:3, 3] - ARM["wrist_to_grip"] * tool[:3, 2] - [0, 0, ARM["shoulder_height"]]
    a, b, r = ARM["upper_arm"], ARM["forearm"], math.hypot(w[0], w[1])
    c = (r * r + w[2] ** 2 - a * a - b * b) / (2 * a * b)
    if abs(c) > 1:
        return []
    for side in (1, -1):
        q1 = math.degrees(math.atan2(side * w[1], side * w[0])) if r > 1e-9 else 0.0
        for elbow in (1, -1):
            q3 = elbow * math.degrees(math.acos(c))
            k = math.radians(q3)
            q2 = math.degrees(math.atan2(side * r, w[2]) - math.atan2(b * math.sin(k), a + b * math.cos(k)))
            m = (turn(Z, q1) @ turn(Y, q2 + q3))[:3, :3].T @ tool[:3, :3]
            for flip in (1, -1):
                q5 = flip * math.degrees(math.acos(max(-1.0, min(1.0, m[2, 2]))))
                if abs(m[2, 2]) > 1 - 1e-12:
                    q4, q6 = near[3], math.degrees(math.atan2(m[1, 0], m[0, 0])) * (1 if m[2, 2] > 0 else -1) - near[3] * (1 if m[2, 2] > 0 else -1)
                else:
                    q4, q6 = math.degrees(math.atan2(flip * m[1, 2], flip * m[0, 2])), math.degrees(math.atan2(flip * m[2, 1], -flip * m[2, 0]))
                q = []
                for v, n, (low, high) in zip((q1, q2, q3, q4, q5, q6), near, ARM["ranges"]):
                    turns = [v + 360 * i for i in (-2, -1, 0, 1, 2) if low <= v + 360 * i <= high]
                    if not turns:
                        break
                    q.append(min(turns, key=lambda t: abs(t - n)))
                if len(q) == 6 and np.abs(arm_frames(q)["tool"] - tool).max() < 1e-6:
                    out.append(q)
    return sorted(out, key=lambda q: max(abs(v - n) for v, n in zip(q, near)))


# ---- places ----
BENCH = {k: shift(*c["place"][:2], LAB["room"]["bench_top"]) @ turn(Z, c["place"][2]) for k, c in CELLS.items()}   # frame of each cell in the room


def robot_frame(pose):
    """Frame of the mobile robot in the room for (x, y, heading)."""
    return shift(pose[0], pose[1]) @ turn(Z, pose[2])


def docked(cell, x):
    """Pose (x, y, heading) of the mobile robot when it is docked at the port of a cell with its middle at x."""
    m = BENCH[cell] @ shift(x, -LAB["cells"]["wall"] - ROBOT["dock_gap"] - ROBOT["front"]) @ turn(Z, 90)
    return np.array([m[0, 3], m[1, 3], round(math.degrees(math.atan2(m[1, 0], m[0, 0])), 9)])


# ---- design ----
class Solid:
    """One solid in the frame of its machine at the home pose. unit and side are None for a made part."""

    def __init__(self, name, body, shape, unit=None, side=None, material=None):
        self.name, self.body, self.shape, self.unit, self.side, self.material = name, body, shape, unit, side, material


class Joint:
    def __init__(self, name, units, home, parent, child, origin, axis, rotary, limits):
        self.name, self.units, self.home, self.parent, self.child = name, units, home, parent, child
        self.origin, self.axis, self.rotary, self.range = origin, axis, rotary, limits

    def moved(self, value):
        """How the child moves against its parent when the joint goes from its home value to `value`."""
        d = value - self.home
        if self.rotary:
            return shift(*self.origin) @ turn(self.axis, d) @ shift(*-self.origin)
        return shift(*(self.axis * d))


class Machine:
    """A designed station: parts, bought units, joints. Everything in the frame of the station."""

    def __init__(self, name, folder):
        self.name = name
        self.raw = raw = read_json(folder / "machine.json", {"parts": dict, "units": dict, "joints": dict})
        self.solids, self.frames, self.joints = [], {}, {}
        self._parts(folder, raw["parts"])
        self._units(raw["units"])
        self._joints(raw["joints"])
        for key, word, station in (("fingers", "chuck", "cap"), ("jaws", "clamp", "cap"), ("view", "camera", "photo")):
            got = [u for u in raw["units"] if key in self.kind(u)]
            need(len(got) == (name == station), f"{name}: the {word} is used once, in the station {station}, and nowhere else")
            setattr(self, word, got[0] if got else None)
        self.spin = next((j for j in self.joints.values() if self.chuck in j.units), None)

    def kind(self, unit):
        return CATALOGUE[self.raw["units"][unit]["type"]]

    def _parts(self, folder, parts):
        need(0 < len(parts) <= 60, f"{self.name}: 1 to 60 parts are allowed")
        for name, p in parts.items():
            need(name.replace("_", "").replace("-", "").isalnum() and len(name) < 60, f"{self.name}: part name {name!r}: use letters, digits, - and _")
            need(isinstance(p, dict) and isinstance(p.get("body"), str), f"{self.name}: part {name}: body is missing")
            need(isinstance(p.get("material"), str) and p["material"] in LAB["materials"], f"{self.name}: part {name}: unknown material")
            self.solids.append(Solid(name, p["body"], read_step(folder / f"{name}.step"), material=p["material"]))

    def _units(self, units):
        need(len(units) <= 20, f"{self.name}: at most 20 units are allowed")
        need(not units or self.name not in ("rack", "carrier"), f"{self.name}: has no units")
        for name, u in units.items():
            where = f"{self.name}: unit {name}"
            need(isinstance(u, dict) and isinstance(u.get("type"), str) and u["type"] in CATALOGUE, f"{where}: unknown type")
            need(name not in self.raw["parts"], f"{where}: a part has the same name")
            for side in ("fixed", "moving"):
                need(isinstance(u.get(side), str) or side == "moving" and CATALOGUE[u["type"]]["motion"] in ("jaws", "none"), f"{where}: the body of its {side} side is missing")
            need(u["fixed"] != u.get("moving"), f"{where}: both sides belong to the same body")
            z, x = vector(u.get("z"), 3, f"{where}: z"), vector(u.get("x"), 3, f"{where}: x")
            need(abs(z @ z - 1) < 1e-6 and abs(x @ x - 1) < 1e-6 and abs(z @ x) < 1e-6, f"{where}: z and x must be perpendicular unit vectors")
            m = np.eye(4)
            m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, vector(u.get("origin"), 3, f"{where}: origin")
            self.frames[name] = m

    def _joints(self, joints):
        used = set()
        for name, j in joints.items():
            where = f"{self.name}: joint {name}"
            need(isinstance(j, dict) and isinstance(j.get("units"), list) and j["units"], f"{where}: units are missing")
            need(number(j.get("home")), f"{where}: home is missing")
            for u in j["units"]:
                need(isinstance(u, str) and u in self.frames, f"{where}: unknown unit {u!r}")
                need(u not in used and self.kind(u)["motion"] in ("linear", "rotary"), f"{self.name}: unit {u} is used by two joints or has no joint")
                used.add(u)
            units, kinds = [self.raw["units"][u] for u in j["units"]], [self.kind(u) for u in j["units"]]
            need(len({(u["fixed"], u["moving"], k["motion"]) for u, k in zip(units, kinds)}) == 1, f"{where}: its units connect different bodies or move differently")
            first = self.frames[j["units"][0]]
            origin, axis, rotary = first[:3, 3], first[:3, 2], kinds[0]["motion"] == "rotary"
            for u in j["units"]:
                f = self.frames[u]
                need(np.linalg.norm(f[:3, 2] - axis) < 1e-6, f"{where}: the units do not have the same direction")
                need(not rotary or np.linalg.norm(np.cross(f[:3, 3] - origin, axis)) < 0.01, f"{where}: the units are not on one axis")
            ranges = [k["range"] for k in kinds if k["range"]]
            limits = [max(r[0] for r in ranges), min(r[1] for r in ranges)] if ranges else None
            need(not limits or limits[0] <= j["home"] <= limits[1], f"{where}: home is outside the stroke")
            self.joints[name] = Joint(name, j["units"], float(j["home"]), units[0]["fixed"], units[0]["moving"], origin, axis, rotary, limits)
        fixed = {u for u in self.frames if self.kind(u)["motion"] in ("jaws", "none")}
        need(used == set(self.frames) - fixed, f"{self.name}: units without a joint: {sorted(set(self.frames) - used - fixed)}")
        self.parent = {}
        for j in self.joints.values():
            need(j.child not in self.parent, f"{self.name}: body {j.child} is moved by two joints")
            need(j.child != "base", f"{self.name}: the body base cannot move")
            self.parent[j.child] = j
        self.bodies = ["base"]
        for b in self.bodies:
            self.bodies += [c for c, j in self.parent.items() if j.parent == b]
        named = {s.body for s in self.solids} | set(self.parent) | {self.raw["units"][u]["fixed"] for u in fixed}
        need(named <= set(self.bodies), f"{self.name}: bodies without a chain of joints to base: {sorted(named - set(self.bodies))}")
        for j in self.joints.values():
            for u in j.units:
                for side, body in (("fixed", j.parent), ("moving", j.child)):
                    at = self.frames[u] if side == "fixed" or j.rotary else self.frames[u] @ shift(0, 0, j.home)
                    for i, p in enumerate(self.kind(u)[side]):
                        self.solids.append(Solid(f"{u}.{side}{i + 1}", body, placed(solid_of(p), at), u, side))
        for u in fixed:
            for i, p in enumerate(self.kind(u)["fixed"]):
                self.solids.append(Solid(f"{u}.fixed{i + 1}", self.raw["units"][u]["fixed"], placed(solid_of(p), self.frames[u]), u, "fixed"))

    def jaws(self, is_open):
        """Solids of the two clamp jaws at the home pose. The second one is the mirror image of the first."""
        jaws, f = self.kind(self.clamp)["jaws"], self.frames[self.clamp]
        out, (x0, y0, z0, x1, y1, z1) = jaws["open_by"] if is_open else 0, jaws["box"]
        return [placed(box(x0 + out, y0, z0, x1 + out, y1, z1), f), placed(box(-x1 - out, y0, z0, -x0 - out, y1, z1), f)]

    def fingers(self, is_open):
        """Solids of the chuck fingers at the home pose."""
        f = self.kind(self.chuck)["fingers"]
        out = f["open_by"] if is_open else 0
        return [placed(box(*f["box"]), self.frames[self.chuck] @ turn(Z, a) @ shift(out)) for a in f["angles"]]

    def pose(self, values):
        """Transform of every body from the home pose to the given joint values, in the frame of the station."""
        t = {"base": np.eye(4)}
        for b in self.bodies[1:]:
            j = self.parent[b]
            t[b] = t[j.parent] @ j.moved(values[j.name])
        return t

    def masses(self):
        """Mass (kg) and centre of mass (home pose) of every body."""
        got = {b: [] for b in self.bodies}
        for s in self.solids:
            v, c = volume(s.shape)
            if s.unit is None:
                got[s.body].append((v * 1e-9 * LAB["materials"][s.material]["density"], c))
            else:
                same = [volume(o.shape)[0] for o in self.solids if o.unit == s.unit and o.side == s.side]
                got[s.body].append((self.kind(s.unit)["mass_kg"][s.side == "moving"] * v / sum(same), c))
        return {b: (sum(m for m, _ in l), sum(m * c for m, c in l) / max(sum(m for m, _ in l), 1e-12)) for b, l in got.items() if l}


class Step:
    """One step of a program with its times. kind: move, open, close, chuck, clamp, dose, shake or photo. q0 and q1: values of the program's axes."""

    def __init__(self, program, number, kind, value, q0, q1, seconds):
        self.program, self.number, self.kind, self.value, self.q0, self.q1, self.seconds = program, number, kind, value, q0, q1, seconds
        self.start = self.end = None

    def __str__(self):
        return f"{self.program} step {self.number}"


class Design:
    """layout.json, the five stations and program.json. `at` holds the frame of every machine in its cell or on the shelf."""

    def __init__(self, folder):
        folder = Path(folder)
        self.layout = raw = read_json(folder / "layout.json", {"machines": dict, "docks": dict, "envelopes": dict, "seats": dict})
        need(set(raw["machines"]) == {"shaker", *STATIONS}, f"layout.json: machines must have the keys {', '.join(['shaker', *STATIONS])}")
        self.at = {}
        for name, v in raw["machines"].items():
            x, y, r = vector(v, 3, f"layout.json: machine {name}")
            need(r in (0, 90, 180, 270), f"layout.json: machine {name}: the rotation is 0, 90, 180 or 270")
            self.at[name] = np.round(shift(x, y) @ turn(Z, r), 12)
        need(set(raw["docks"]) == set(CELLS) and all(number(v) for v in raw["docks"].values()), "layout.json: docks must have the numbers a and b")
        self.docks = {k: docked(k, v) for k, v in raw["docks"].items()}
        need(set(raw["envelopes"]) == set(STATIONS), f"layout.json: envelopes must have the keys {', '.join(STATIONS)}")
        self.envelopes = {k: vector(v, 6, f"layout.json: envelope {k}") for k, v in raw["envelopes"].items()}
        for k, e in self.envelopes.items():
            need((e[3:] > e[:3]).all(), f"layout.json: envelope {k} is empty")
        self.stations = {name: Machine(name, folder / name) for name in STATIONS}
        names = [s for v in SEATS.values() for s in v]
        need(set(raw["seats"]) == set(names), f"layout.json: seats must have the keys {', '.join(names)}")
        self.seats = {}                                                       # name -> (machine, body, frame in the machine at the home pose)
        for station, seats in SEATS.items():
            for name in seats:
                s = raw["seats"][name]
                need(isinstance(s, dict) and s.get("body") in self.stations[station].bodies, f"layout.json: seat {name}: unknown body")
                heading = s.get("heading", 0)
                need(number(heading), f"layout.json: seat {name}: bad heading")
                self.seats[name] = station, s["body"], np.linalg.inv(self.at[station]) @ shift(*vector(s.get("at"), 3, f"layout.json: seat {name}: at")) @ turn(Z, heading)
        for i, p in enumerate(LAB["shaker"]["seats"], 1):
            self.seats[f"shaker_{i}"] = "shaker", "plate", shift(*p)
        self._program(read_json(folder / "program.json", {"start": dict, "nozzle": dict, "programs": dict}))

    def _program(self, raw):
        n = raw["nozzle"]
        need(isinstance(n.get("part"), str) and n["part"] in {s.name for s in self.stations["pour"].solids if s.unit is None}, "program.json: nozzle: unknown part")
        self.nozzle = next(s for s in self.stations["pour"].solids if s.name == n["part"])
        self.outlet = vector(n.get("outlet"), 3, "program.json: nozzle: outlet")
        self.jet = vector(n.get("axis"), 3, "program.json: nozzle: axis")
        need(abs(self.jet @ self.jet - 1) < 1e-6, "program.json: nozzle: axis must be a unit vector")
        need(set(raw["start"]) == {"arm_a", "arm_b", "robot"}, "program.json: start must have the keys arm_a, arm_b and robot")
        self.start, self.opening = {"robot": vector(raw["start"]["robot"], 3, "program.json: start: robot")}, {}
        for k in ("arm_a", "arm_b"):
            v = raw["start"][k]
            need(isinstance(v, dict), f"program.json: start: {k} must be an object")
            self.start[k], self.opening[k] = self._arm(v.get("axes"), f"program.json: start: {k}"), self._opening(v.get("opening"), f"program.json: start: {k}: opening")
        for k, m in self.stations.items():
            self.start[k] = np.array([j.home for j in m.joints.values()])
        self.start["shaker"] = np.zeros(0)
        need(set(raw["programs"]) == set(PROGRAMS), f"program.json: programs must have the keys {', '.join(PROGRAMS)}")
        need(sum(len(p) for p in raw["programs"].values() if isinstance(p, list)) <= 5000, "program.json: more than 5000 steps")
        self.programs = {k: self._steps(k, p) for k, p in raw["programs"].items()}
        self._times()

    def _steps(self, name, steps):
        need(isinstance(steps, list), f"program.json: {name} must be a list")
        q, out = self.start[name], []
        fixed = {"arm_a": ("open", "close"), "arm_b": ("open", "close"), "cap": ("chuck", "clamp"), "pour": ("dose",), "photo": ("photo",), "shaker": ("shake",)}.get(name, ())
        for i, s in enumerate(steps, 1):
            where = f"{name} step {i}"
            need(isinstance(s, dict) and len(s) == 1, f"{where}: a step is an object with one key")
            (key, v), = s.items()
            new, seconds, kind = q, 0.0, key
            if key in ("signal", "wait"):
                need(isinstance(v, str) and v, f"{where}: a signal needs a name")
            elif key == "move" and name in ("arm_a", "arm_b"):
                new = self._arm(v, where)
                seconds = float(np.abs(new - q).max()) / SPEEDS["arm_deg_s"]
            elif key == "move" and name in self.stations:
                joints = self.stations[name].joints
                need(isinstance(v, dict) and v and all(k in joints and number(w) for k, w in v.items()), f"{where}: unknown joint or bad value")
                new = np.array([float(v.get(k, w)) for k, w in zip(joints, q)])
                seconds = max(abs(b - a) / SPEEDS["rotary_deg_s" if j.rotary else "slide_mm_s"] for j, a, b in zip(joints.values(), q, new))
            elif key == "drive" and name == "robot":
                need(number(v), f"{where}: bad distance")
                a, kind = math.radians(q[2]), "move"
                new, seconds = q + [v * math.cos(a), v * math.sin(a), 0], abs(v) / SPEEDS["drive_mm_s"]
            elif key == "turn" and name == "robot":
                need(number(v) and abs(v) <= 360, f"{where}: bad angle")
                new, seconds, kind = q + [0, 0, v], abs(v) / SPEEDS["turn_deg_s"], "move"
            else:
                need(key in fixed, f"{where}: unknown step {key!r}")
                if key == "open":
                    v = self._opening(v, where)
                elif key == "close":
                    need(v in ITEMS and v[:3] != "cap", f"{where}: {v!r} cannot be gripped")
                else:
                    need(v in ("open", "close") if key in ("chuck", "clamp") else v is True, f"{where}: bad value")
                seconds = TIMES["gripper" if key in ("open", "close") else key]
            out.append(Step(name, i, kind, v, q, new, seconds))
            q = new
        return out

    def _times(self):
        """Start and end of every step in seconds. All programs start at 0; a wait ends when its signal has been given."""
        given, at, clock, self.stuck = {}, dict.fromkeys(self.programs, 0), dict.fromkeys(self.programs, 0.0), []
        moved = True
        while moved:
            moved = False
            for name, steps in self.programs.items():
                while at[name] < len(steps):
                    s = steps[at[name]]
                    if s.kind == "wait" and s.value not in given:
                        break
                    s.start = clock[name]
                    s.end = clock[name] = max(clock[name], given[s.value]) if s.kind == "wait" else clock[name] + s.seconds
                    if s.kind == "signal":
                        need(s.value not in given, f"{s}: the signal {s.value!r} is given twice")
                        given[s.value] = s.end
                    at[name] += 1
                    moved = True
        for name, steps in self.programs.items():
            if at[name] < len(steps):
                self.stuck.append(f"{steps[at[name]]} waits for the signal {steps[at[name]].value!r}, which is never given")
        self.seconds = max(clock.values())

    @staticmethod
    def _arm(v, what):
        q = vector(v, 6, what)
        for a, (low, high) in zip(q, ARM["ranges"]):
            need(low - 1e-6 <= a <= high + 1e-6, f"{what}: {a:g} is outside its range {low} to {high}")
        return q

    @staticmethod
    def _opening(v, what):
        need(number(v) and 0 <= v <= ARM["gripper"]["opening"], f"{what} must be 0 to {ARM['gripper']['opening']}")
        return float(v)


if __name__ == "__main__":
    try:
        d = Design(sys.argv[1] if len(sys.argv) > 1 else "/app/output")
    except FormatError as error:
        sys.exit(f"format error: {error}")
    for m in d.stations.values():
        print(f"{m.name}: {sum(s.unit is None for s in m.solids)} parts, {len(m.frames)} units")
        for b, (kg, c) in m.masses().items():
            print(f"  body {b}: {kg:.2f} kg, centre of mass {np.round(c, 1).tolist()} at home")
        for j in m.joints.values():
            print(f"  joint {j.name}: {j.parent} -> {j.child}, {'rotary' if j.rotary else 'linear'}, axis {np.round(j.axis, 3).tolist()}, home {j.home:g}, stroke {j.range}")
    for name, steps in d.programs.items():
        busy = sum(s.end - s.start for s in steps if s.kind != "wait" and s.end is not None)
        print(f"program {name}: {len(steps)} steps, busy for {busy:.1f} s")
    for text in d.stuck:
        print(f"  {text}")
    print(f"the last step ends after {d.seconds:.1f} s\nthe format is right")
