"""Plans program.json and envelopes.json of the reference design.

    python make_program.py <design folder> a [seed]     cell a: arm_a, pour, cap
    python make_program.py <design folder> b [seed]     cell b: arm_b, photo, shaker
    python make_program.py <design folder> join         puts both together with the way of the mobile robot
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

import plan as P

SOLUTION = P.TASK / "solution"
SIDE, TOP, DISH = P.vial_tools(), P.top_tools(), P.dish_tools()
CAPS = {1: 82, 2: 120, 3: 158}                                                # travel of the hand above each cap
POURING = [{"pour": np.array(v, float)} for v in ((62, 0), (122.5, 0), (122.5, 60), (122.5, 125))]
CAPPING = [{"cap": np.array([x, z, 0], float)} for x in (3, 60, 120, 158) for z in (5, 38)]
CLOSED = [{"photo": np.array([116.0])}]
START = {"arm_a": [15, 50, 138, 0, -113, -90], "arm_b": [15, 50, 138, 0, -113, -90]}


class Script:
    def __init__(self, folder, cell, seed):
        self.lab, self.t = P.Lab(folder), time.time()
        self.p = self.lab.arms[f"arm_{cell}"]
        self.p.rng = np.random.default_rng(seed)
        self.file = folder / f"legs_{cell}.json"                              # ways that were found before. Delete it after a change of the design
        self.legs, self.count = json.loads(self.file.read_text()) if self.file.exists() else [], 0

    def signal(self, program, name):
        self.lab.do(program, {"signal": name})

    def wait(self, program, name):
        self.lab.do(program, {"wait": name})

    def carry(self, k, seat, tools, also=(), lift=(8, 8), back=((60, 45, 32), (60, 45, 32)), wide=40):
        self.p.also = list(also)
        self.count += 1
        if self.count <= len(self.legs):
            for step in self.legs[self.count - 1]:
                self.p.do(step)
            return
        first = len(self.lab.programs[self.p.arm])
        good = any(self.p.transfer(k, seat, tools, tools, lift=lift, back=back, wide=wide) for _ in range(3))   # the search is random
        print(f"{time.time() - self.t:6.1f} s, {len(self.lab.programs[self.p.arm])} steps: {k} to {seat} {good}", flush=True)
        if not good:
            raise SystemExit(f"no way for {k} to {seat}")
        self.legs.append(self.lab.programs[self.p.arm][first:])
        self.file.write_text(json.dumps(self.legs))


def cell_a(folder, seed):
    s = Script(folder, "a", seed)
    do, c = s.lab.do, s.lab.c
    c.q["robot"] = c.d.docks["a"]
    fore = (75, 68, 60, 52)

    def load(i, also=()):
        s.carry(f"vial_{i}", "pour_vial", SIDE, also)
        s.carry(f"dish_{i}", "pour_dish", DISH, also, lift=(12, 0), back=((75, 55, 40, 25), fore))
        s.signal("arm_a", f"loaded_{i}")

    def pour(i):
        s.wait("pour", f"loaded_{i}")
        for name, v in (("swing", 122.5), ("tilt", 125), ("tilt", 0), ("swing", 62)):
            do("pour", {"move": {name: v}})
        do("pour", {"dose": True})
        do("pour", {"move": {"swing": 0}})
        s.signal("pour", f"poured_{i}")

    def clear(i):
        s.wait("arm_a", f"poured_{i}")
        s.carry(f"dish_{i}", f"rack_dish_{i}", DISH, lift=(0, 12), back=(fore, (75, 55, 40, 25)))
        s.carry(f"vial_{i}", "cap_vial", SIDE)
        s.signal("arm_a", f"in_cap_{i}")

    def cap(i):
        move = lambda **k: do("cap", {"move": k})  # noqa: E731
        s.wait("cap", f"in_cap_{i}")
        do("cap", {"clamp": "close"})
        move(travel=CAPS[i])
        move(lift=5)
        do("cap", {"chuck": "close"})
        move(lift=38)
        move(travel=3)
        move(lift=14.5)
        move(lift=5.5, turn=float(c.q["cap"][2]) - 1080)
        do("cap", {"chuck": "open"})
        move(lift=38)
        move(travel=120)
        do("cap", {"clamp": "open"})
        s.signal("cap", f"capped_{i}")

    def to_carrier(i, seat, also=()):
        s.wait("arm_a", f"capped_{i}")
        s.carry(f"vial_{i}", seat, TOP, also, lift=(20, 30), back=((25, 15, 5), (60, 45, 32, 20)))

    load(1)
    pour(1)
    clear(1)
    load(2, CAPPING)
    cap(1)
    to_carrier(1, "carrier_2", POURING)                                       # the far one, so that the next dishes pass
    pour(2)
    clear(2)
    load(3, CAPPING)
    cap(2)
    to_carrier(2, "carrier_1", POURING)
    s.signal("arm_a", "to_b_1")
    c.q["robot"], c.where["vial_1"], c.where["vial_2"] = c.d.docks["b"], "shaker_1", "shaker_2"
    pour(3)
    clear(3)
    s.wait("arm_a", "at_a_1")
    c.q["robot"], c.where["vial_1"], c.where["vial_2"] = c.d.docks["a"], "carrier_2", "carrier_1"
    for i in (1, 2):
        s.carry(f"vial_{i}", f"rack_vial_{i}", TOP, CAPPING, lift=(30, 12))
    cap(3)
    to_carrier(3, "carrier_1")
    s.signal("arm_a", "to_b_2")
    s.wait("arm_a", "at_a_2")
    s.carry("vial_3", "rack_vial_3", TOP, lift=(30, 12))
    return s


def cell_b(folder, seed):
    s = Script(folder, "b", seed)
    do, c = s.lab.do, s.lab.c
    for i in (1, 2, 3):
        c.where[f"cap_{i}"], c.done[f"vial_{i}"] = f"vial_{i}", P.V.ORDER[:3]
    c.q["photo"], c.q["robot"] = np.array([116.0]), c.d.docks["b"]
    turn = 0
    for trip, vials in ((1, (2, 1)), (2, (3,))):
        for k, i in enumerate(vials, 1):
            c.where[f"vial_{i}"] = f"carrier_{k}"
        s.wait("arm_b", f"at_b_{trip}")
        for k, i in enumerate(vials, 1):
            s.carry(f"vial_{i}", f"shaker_{k}", TOP, CLOSED, lift=(30, 30))
        s.signal("arm_b", f"on_shaker_{trip}")
        s.wait("shaker", f"on_shaker_{trip}")
        do("shaker", {"shake": True})
        s.signal("shaker", f"shaken_{trip}")
        s.wait("photo", f"on_shaker_{trip}")
        s.wait("arm_b", f"shaken_{trip}")
        for k, i in enumerate(vials, 1):
            turn += 1
            do("photo", {"move": {"slide": 6}})
            s.signal("photo", f"open_{turn}")
            s.wait("arm_b", f"open_{turn}")
            s.carry(f"vial_{i}", "photo_vial", TOP, CLOSED, lift=(30, 30))
            s.signal("arm_b", f"in_photo_{turn}")
            s.wait("photo", f"in_photo_{turn}")
            do("photo", {"move": {"slide": 116}})
            do("photo", {"photo": True})
            do("photo", {"move": {"slide": 6}})
            s.signal("photo", f"seen_{turn}")
            s.wait("arm_b", f"seen_{turn}")
            s.carry(f"vial_{i}", f"carrier_{k}", TOP, CLOSED, lift=(30, 30))
            s.signal("arm_b", f"out_{turn}")
            s.wait("photo", f"out_{turn}")
        do("photo", {"move": {"slide": 116}})
        s.signal("arm_b", f"to_a_{trip}")
        for i in vials:
            c.where[f"vial_{i}"] = f"rack_vial_{i}"
    return s


def ride(a, b, back, corner):
    """Steps from dock a to dock b: backwards out of the port, one straight way to a point `corner` in front of the other port, then in."""
    out = a[:2] - back * np.array([math.cos(math.radians(a[2])), math.sin(math.radians(a[2]))])
    goal = b[:2] - corner * np.array([math.cos(math.radians(b[2])), math.sin(math.radians(b[2]))])
    way = goal - out
    heading = math.degrees(math.atan2(way[1], way[0]))
    first, last = (round(float((v + 180) % 360 - 180), 4) for v in (heading - a[2], b[2] - heading))
    return [{"drive": -back}, {"turn": first}, {"drive": round(float(np.linalg.norm(way)), 3)}, {"turn": last}, {"drive": corner}]


def join(folder):
    d = P.D.Design(folder)
    a, b = d.docks["a"], d.docks["b"]
    there = ride(a, b, 330, 330)
    home = [{k: -v for k, v in step.items()} for step in reversed(there)]     # the same way backwards
    robot = []
    for n in (1, 2):
        robot += [{"wait": f"to_b_{n}"}, *there, {"signal": f"at_b_{n}"}, {"wait": f"to_a_{n}"}, *home, {"signal": f"at_a_{n}"}]
    parts = [json.loads((folder / f"cell_{k}.json").read_text()) for k in "ab"]
    programs = {k: next((p[k] for p in parts if p[k]), []) for k in P.D.PROGRAMS} | {"robot": robot}
    start = {**{k: {"axes": v, "opening": 40} for k, v in START.items()}, "robot": [round(float(v), 4) for v in a]}
    text = json.dumps({"start": start, "programs": programs})
    (SOLUTION / "program.json").write_text(text + "\n", newline="\n")
    (folder / "program.json").write_text(json.dumps({**json.loads(text), "nozzle": json.loads((folder / "program.json").read_text())["nozzle"]}))
    c = P.V.Check(P.D.Design(folder))
    c.prepare()
    for name in c.d.stations:
        c.record(name, c.d.start[name], c.d.start[name])
        for step in c.d.programs.get(name, []):
            c.record(name, step.q0, step.q1)
    (SOLUTION / "envelopes.json").write_text(json.dumps({n: [round(float(v), 1) for v in np.append(low - [0.05, 0.05, 0], high + 0.05)] for n, (low, high) in c.swept.items()}) + "\n", newline="\n")


if __name__ == "__main__":
    folder, what = Path(sys.argv[1]), sys.argv[2]
    if what == "join":
        join(folder)
    else:
        s = {"a": cell_a, "b": cell_b}[what](folder, int(sys.argv[3]) if len(sys.argv) > 3 else 1)
        s.p.also = []
        print("home", s.p.home(), f"{time.time() - s.t:.1f} s")
        (folder / f"cell_{what}.json").write_text(json.dumps(s.lab.programs))
