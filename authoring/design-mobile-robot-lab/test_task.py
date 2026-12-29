"""Checks of the task without Docker: the reference design, and designs that break one rule each and lose the points of that check."""
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
TASK = HERE.parents[1] / "tasks/cross-domain-workflows/design-mobile-robot-lab"
sys.path[:0] = [str(TASK / "tests"), str(TASK / "tests/tools")]

import cadquery as cq  # noqa: E402
import verify  # noqa: E402

WORK = Path(tempfile.mkdtemp())
REFERENCE = WORK / "reference"
REFERENCE.mkdir()
subprocess.run([sys.executable, str(TASK / "solution/design.py"), str(REFERENCE)], check=True)


def box(x0, y0, z0, x1, y1, z1):
    return cq.Workplane(origin=((x0 + x1) / 2, (y0 + y1) / 2, z0)).box(x1 - x0, y1 - y0, z1 - z0, centered=(True, True, False))


def change(layout=None, machine=None, program=None, shapes=None):
    """A copy of the reference with edited files. machine: {station: edit}, shapes: {station/part: function of the old shape}."""
    folder = Path(tempfile.mkdtemp(dir=WORK))
    shutil.copytree(REFERENCE, folder, dirs_exist_ok=True)
    for name, edit in {"layout": layout, "program": program, **{f"{k}/machine": v for k, v in (machine or {}).items()}}.items():
        if edit:
            data = json.loads((folder / f"{name}.json").read_text())
            edit(data)
            (folder / f"{name}.json").write_text(json.dumps(data))
    for name, edit in (shapes or {}).items():
        path = folder / f"{name}.step"
        cq.exporters.export(edit(cq.importers.importStep(str(path)) if path.exists() else None), str(path))
    return folder


def pocket(bore):
    """The first pocket of the carrier with another diameter."""
    return {"carrier/nest_1": lambda s: s.cut(cq.Workplane(origin=(0, -30, 20)).circle(bore / 2).extrude(20))}


def find(steps, key, value=None):
    """Places of the steps with this key and value. A joint of a station: key move, value (joint, value)."""
    return [i for i, s in enumerate(steps) if key in s and (value is None or s[key] == value or isinstance(value, tuple) and s[key].get(value[0]) == value[1])]


def earlier(steps, name, after=1):
    """Gives a signal as soon as the gripper has opened, before the arm moves away. after = 0: when it starts to open."""
    i = find(steps, "signal", name)[0]
    step = steps.pop(i)
    steps.insert([k for k in find(steps, "open") if k < i][-1] + after, step)


class Files(unittest.TestCase):
    def test_copies_are_equal(self):
        for a in ("input/lab.json", "input/catalogue.json", "input/dish.step", "input/shaker_plate.step", "tools/lab.py"):
            self.assertEqual((TASK / "environment" / a).read_bytes(), (TASK / "tests" / a).read_bytes(), a)


class Accepted(unittest.TestCase):
    def test_reference(self):
        problems, _ = verify.grade(REFERENCE)
        self.assertEqual(problems, {k: [] for k in verify.CHECKS})
        self.assertEqual(verify.points(problems), {"layout": 5, "agreement": 4, "cad": 7, "simulation": 10, "cooperation": 4})

    def test_alternative(self):
        problems, _ = verify.grade(HERE / "alternative")
        self.assertEqual(problems, {k: [] for k in verify.CHECKS})

    def test_wide_pocket(self):
        problems, _ = verify.grade(change(shapes=pocket(32.4), program=lambda d: d.update(programs={k: [] for k in d["programs"]})))
        self.assertEqual((problems["seats"], problems["pockets"]), ([], []))

    def test_step_too_short_to_measure(self):
        def edit(d):
            d["programs"] = {k: [] for k in d["programs"]}
            d["programs"]["cap"] = [{"clamp": "open"}, {"move": {"turn": 1e-13}}]
        self.assertFalse(verify.grade(change(program=edit))[0]["prepared"] == [])


class Rejected(unittest.TestCase):
    def reject(self, checks, words, short=True, **edits):
        """Only the named checks may fail. short: all programs are empty, which saves the replay and the points for motion."""
        folder = change(**edits)
        if short:
            data = json.loads((folder / "program.json").read_text())
            data["programs"] = {k: [] for k in data["programs"]}
            (folder / "program.json").write_text(json.dumps(data))
        problems, _ = verify.grade(folder)
        checks = checks.split()
        self.assertTrue(any(words in p for p in problems[checks[0]]), problems[checks[0]] or problems)
        failed = {k for k, v in problems.items() if v}
        off = {*verify.MOTION, "prepared", "shaken", "photographed"} if short else set()
        self.assertEqual(failed - off, set(checks) - off, {k: v[:3] for k, v in problems.items()})

    # 1. layout
    def test_machines_too_close(self):
        self.reject("gaps", "mm apart in cell b, need 10", layout=lambda d: d["machines"].update(shaker=[665, 281, 0]))

    def test_outside_the_space(self):
        self.reject("inside", "leaves the space", layout=lambda d: d["envelopes"]["pour"].__setitem__(5, 651))

    def test_carrier_outside_the_shelf(self):
        self.reject("inside", "leaves the area", layout=lambda d: d["envelopes"]["carrier"].__setitem__(4, 121))

    def test_dock_at_the_rack(self):
        self.reject("docks front", "dock and rack", layout=lambda d: d["docks"].update(a=500))

    def test_dock_beside_the_front_wall(self):
        self.reject("docks", "does not fit into its front wall", layout=lambda d: d["docks"].update(b=900))

    def test_arm_in_front_of_the_rack(self):
        self.reject("front", "at the start arm_a", program=lambda d: d["start"]["arm_a"].update(axes=[-29, 60, 60, 0, 0, 0]))

    # 2. agreement
    def test_envelope_too_small(self):
        self.reject("envelopes", "out of its envelope", layout=lambda d: d["envelopes"]["rack"].__setitem__(5, d["envelopes"]["rack"][5] - 5))

    def test_envelope_too_large(self):
        self.reject("envelopes", "larger than the CAD", layout=lambda d: d["envelopes"]["rack"].__setitem__(5, d["envelopes"]["rack"][5] + 20))

    def test_seat_in_the_air(self):
        self.reject("seats", "seat rack_vial_1", layout=lambda d: d["seats"]["rack_vial_1"]["at"].__setitem__(2, 90))

    def test_seat_moved(self):
        self.reject("seats", "seat cap_vial", layout=lambda d: d["seats"]["cap_vial"]["at"].__setitem__(0, d["seats"]["cap_vial"]["at"][0] + 3))

    def test_no_screws(self):
        self.reject("screws tool_access", "holes fit an M6 screw", shapes={"rack/base_plate": lambda s: s.cut(box(8, -105, 0, 17, -95, 10)).cut(box(8, 95, 0, 17, 105, 10))})

    def test_carrier_between_the_holes_of_the_shelf(self):
        def edit(d):
            d["machines"]["carrier"][0] -= 10
            d["envelopes"]["carrier"][0] -= 10
            d["envelopes"]["carrier"][3] -= 10
            for k in ("carrier_1", "carrier_2"):
                d["seats"][k]["at"][0] -= 10
        self.reject("screws tool_access", "carrier: 0 holes fit", layout=edit)

    def test_flat_pocket(self):
        self.reject("pockets", "15 mm high", shapes={"carrier/nest_1": lambda s: s.cut(box(-30, -80, 32, 30, -10, 60))})

    def test_loose_vial(self):
        self.reject("seats pockets", "the vial can slip sideways", shapes=pocket(34))

    # 3. CAD
    def test_overlap(self):
        self.reject("overlaps", "overlap", shapes={"rack/vial_block_1": lambda s: s.union(box(50, -85, 5, 60, -75, 12))})

    def test_floating_part(self):
        self.reject("one_piece joint_area", "not joined", shapes={"pour/nozzle_post": lambda s: s.translate((0, -0.5, 0))})

    def test_missing_part(self):
        self.reject("one_piece joint_area", "not joined", machine={"cap": lambda d: d["parts"].pop("carriage_plate")})

    def test_weak_motor(self):
        def edit(d):
            d["parts"]["cradle"]["material"] = "steel"
        self.reject("drives", "no unit is rated", machine={"pour": edit}, shapes={"pour/cradle": lambda s: s.union(box(-140, -29, 273.5, -20, 29, 279))})

    def test_blocked_nozzle(self):
        self.reject("nozzle", "bore", shapes={"pour/nozzle": lambda s: s.union(cq.Workplane(obj=s.val().BoundingBox().center).box(8, 8, 2))})

    def test_small_joint(self):
        def edit(s):
            b = s.val().BoundingBox()
            low = box(b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmin + 5)
            return s.cut(low.cut(box(b.center.x - 6, b.center.y - 6, b.zmin, b.center.x + 6, b.center.y + 6, b.zmin + 5)))
        self.reject("joint_area", "at least 200 mm2", shapes={"pour/nozzle_post": edit})

    def test_thin_wall(self):
        self.reject("walls", "thinner than 2 mm", shapes={"rack/base_plate": lambda s: s.cut(box(0, -30, 0, 12, -10, 8.5))})

    def test_light_in_the_photo_station(self):
        self.reject("dark", "light reaches vial_", False, shapes={"photo/dark_box": lambda s: s.cut(box(0, -46, 100, 6, -39, 106))})

    def test_camera_too_high(self):
        def edit(d):
            d["units"]["camera"]["origin"][2] += 11
        hole = cq.Workplane("YZ", origin=(40, 0, 117)).circle(10).extrude(20)
        self.reject("dark", "36.0 mm above its bottom", False, machine={"photo": edit}, shapes={"photo/dark_box": lambda s: s.cut(hole)})

    # 4. simulation
    def test_vial_not_under_the_funnel(self):
        def edit(d):
            for i in find(d["programs"]["pour"], "move", ("swing", 122.5)):
                d["programs"]["pour"][i]["move"]["swing"] = 119
        self.reject("powder_and_water", "powder leaves", False, program=edit)

    def test_no_water(self):
        self.reject("prepared shaken photographed " + " ".join(verify.MOTION), "gone through", False, program=lambda d: d["programs"]["pour"].pop(find(d["programs"]["pour"], "dose")[1]))

    def test_not_shaken(self):
        self.reject("shaken photographed " + " ".join(verify.MOTION), "gone through", False, program=lambda d: d["programs"]["shaker"].pop(find(d["programs"]["shaker"], "shake")[1]))

    def test_no_photo(self):
        self.reject("photographed " + " ".join(verify.MOTION), "gone through", False, program=lambda d: d["programs"]["photo"].pop(find(d["programs"]["photo"], "photo")[2]))

    def test_cap_not_turned(self):
        def edit(d):
            steps = d["programs"]["cap"]
            steps[next(i for i in find(steps, "move") if "turn" in steps[i]["move"])]["move"].pop("turn")
        self.reject("handling " + " ".join(["prepared", "shaken", "photographed", *verify.MOTION]), "without being screwed on", False, program=edit)

    def test_cap_on_a_loose_vial(self):
        self.reject("handling", "is not clamped", False, program=lambda d: d["programs"]["cap"].pop(find(d["programs"]["cap"], "clamp", "close")[0]))

    def test_photo_of_an_empty_station(self):
        def edit(d):
            steps = d["programs"]["photo"]
            steps.insert(find(steps, "wait", "in_photo_2")[0], steps.pop(find(steps, "photo")[1]))
        self.reject("handling photographed " + " ".join(verify.MOTION), "no vial stands in the photo station", False, program=edit)

    def test_station_moves_too_early(self):
        self.reject("handling", "the gripper works at pour_dish during", False, program=lambda d: earlier(d["programs"]["arm_a"], "loaded_2", 0))

    def test_little_reserve(self):
        self.reject("reserve", "need 5", False, shapes={"pour/upright": lambda s: s.union(box(17, -36, 270, 28, -33, 290))})

    def test_slide_at_its_end(self):
        def edit(d):
            d["programs"]["cap"][:0] = [{"move": {"lift": 39}}, {"move": {"lift": 38}}]
        self.reject("end_stops", "cap.lift moves", False, program=edit, layout=lambda d: d["envelopes"]["cap"].__setitem__(5, d["envelopes"]["cap"][5] + 1))

    # 5. cooperation
    def test_short_cut_through_the_column(self):
        def edit(d):
            steps = d["programs"]["robot"]
            steps[:0] = [{"drive": -330}, {"turn": -90}, {"drive": 700}, {"drive": -700}, {"turn": 90}, {"drive": 330}]
        self.reject("route", "the column", False, program=edit)

    def test_robot_leaves_too_early(self):
        self.reject("docking", "mm apart, need 10", False, program=lambda d: earlier(d["programs"]["arm_a"], "to_b_1"))

    def test_robot_beside_its_dock(self):
        def edit(d):
            steps = d["programs"]["robot"]
            i = find(steps, "signal", "at_b_1")[0]
            j = find(steps, "wait", "to_a_1")[0]
            steps[i - 1]["drive"] -= 0.4
            steps[j + 1]["drive"] += 0.4
        self.reject("docking", "not at the dock", False, program=edit)

    def test_too_slow(self):
        def edit(d):
            steps = d["programs"]["robot"]
            i = max(range(find(steps, "signal", "at_b_1")[0]), key=lambda i: abs(steps[i].get("drive", 0)))
            steps[i + 1:i + 1] = [{"turn": 360}] * 7
        self.reject("time", "the last step ends", False, program=edit)

    # files
    def test_broken_files(self):
        def missing(f):
            (f / "pour/cradle.step").unlink()

        def two_solids(f):
            cq.exporters.export(box(0, 0, 0, 1, 1, 1).add(box(5, 0, 0, 6, 1, 1)), str(f / "pour/nozzle.step"))

        def not_step(f):
            (f / "pour/nozzle.step").write_text("solid")

        def not_json(f):
            (f / "layout.json").write_text("{")

        def gone(f):
            shutil.rmtree(f)
        for broken in (missing, two_solids, not_step, not_json, gone):
            with self.subTest(broken.__name__):
                folder = change()
                broken(folder)
                self.assertTrue(verify.grade(folder)[0]["inside"][0].startswith("format"))

    def test_broken_entries(self):
        edits = {
            "unknown unit": dict(machine={"cap": lambda d: d["units"]["level_slide"].update(type="LS-41")}),
            "camera in the capping station": dict(machine={"cap": lambda d: d["units"].update(eye={**d["units"]["vial_clamp"], "type": "CM-40"})}),
            "nozzle that is no name": dict(program=lambda d: d["nozzle"].update(part=[])),
            "value with 400 digits": dict(program=lambda d: d["nozzle"]["outlet"].__setitem__(0, 10 ** 400)),
            "infinite value": dict(program=lambda d: d["programs"]["arm_a"][2].update(move=[float("inf")] * 6)),
            "tilted unit": dict(machine={"cap": lambda d: d["units"]["level_slide"].update(x=[1, 0, 0.1])}),
            "unknown joint": dict(program=lambda d: d["programs"]["cap"].append({"move": {"slide": 1}})),
            "unknown item": dict(program=lambda d: d["programs"]["arm_b"].append({"close": "vial_4"})),
            "step of another machine": dict(program=lambda d: d["programs"]["arm_b"].append({"shake": True})),
            "signal given twice": dict(program=lambda d: d["programs"]["arm_b"].append({"signal": "to_a_1"})),
            "missing program": dict(program=lambda d: d["programs"].pop("shaker")),
            "missing dock": dict(layout=lambda d: d["docks"].pop("b")),
            "missing seat": dict(layout=lambda d: d["seats"].pop("pour_dish")),
            "turned by 45": dict(layout=lambda d: d["machines"]["cap"].__setitem__(2, 45)),
        }
        for name, edit in edits.items():
            with self.subTest(name):
                self.assertTrue(verify.grade(change(**edit))[0]["inside"][0].startswith("format"))


if __name__ == "__main__":
    unittest.main()
