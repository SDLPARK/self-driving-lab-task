"""Reference design. The pouring station, the capping station and the rack follow a cell that SHAPE generated;
the photo station, the carrier and the arrangement were drawn for this task. All parts are drawn with CadQuery. The moves were planned with authoring/design-mobile-robot-lab/make_program.py."""
import json
import math
import sys
from pathlib import Path

import cadquery as cq

HERE, OUT = Path(__file__).resolve().parent, Path(sys.argv[1] if len(sys.argv) > 1 else "/app/output")
AT = {"pour": [900, 100, 0], "cap": [700, 425, 0], "rack": [650, 162.5, 0], "shaker": [585, 385, 0], "photo": [775, 125, 0], "carrier": [500, 0, 0]}
DOCKS = {"a": 400, "b": 425}


def box(x0, y0, z0, x1, y1, z1):
    return cq.Workplane(origin=((x0 + x1) / 2, (y0 + y1) / 2, z0)).box(x1 - x0, y1 - y0, z1 - z0, centered=(True, True, False))


def rod(x, y, z0, z1, d):
    return cq.Workplane(origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def rod_y(x, z, y0, y1, d):
    return cq.Workplane("XZ", origin=(x, y1, z)).circle(d / 2).extrude(y1 - y0)


def cup(x, y, z0, seat, rim, outer=40, bore=29.6):
    """A round nest; the item stands on z = seat."""
    return rod(x, y, z0, seat + rim, outer).cut(rod(x, y, seat, seat + rim + 1, bore))


def screws(plate, points):
    """Through holes for M6 screws."""
    for x, y in points:
        plate = plate.cut(rod(x, y, -1, 50, 6.6))
    return plate


class Station:
    def __init__(self, name):
        self.name, self.parts, self.units, self.joints = name, {}, {}, {}

    def part(self, name, shape, body="base", material="aluminium"):
        assert shape.solids().size() == 1, name
        self.parts[name] = {"body": body, "material": material}
        (OUT / self.name).mkdir(parents=True, exist_ok=True)
        cq.exporters.export(shape, str(OUT / self.name / f"{name}.step"))

    def unit(self, name, kind, fixed, moving, origin, z, x):
        self.units[name] = {"type": kind, "fixed": fixed, "origin": origin, "z": z, "x": x, **({"moving": moving} if moving else {})}

    def joint(self, name, unit, home):
        self.joints[name] = {"units": [unit], "home": home}

    def write(self):
        (OUT / self.name / "machine.json").write_text(json.dumps({"parts": self.parts, "units": self.units, "joints": self.joints}, indent=1))


# ---- pouring station. Origin below the place where the powder falls ----
HUB, RADIUS, NEST, LIP = (-42.0, 66.0), 78.2, 148.0, 282.5                   # axis and radius of the swing arm, height of the vial, height of the lip
SPOUT, WATER = 122.5, 62.0                                                    # swing angles: loading place at 0


def on_circle(angle):
    a = math.radians(180 + angle)
    return HUB[0] + RADIUS * math.cos(a), HUB[1] + RADIUS * math.sin(a)


def pour():
    s = Station("pour")
    s.part("base_plate", screws(box(-142, -95, 0, 72, 100, 10), [(-112.5, -62.5), (62.5, -62.5), (37.5, 87.5), (-112.5, 62.5)]))
    # swing arm with the nest of the vial
    motor = NEST - 21
    stand = rod(*HUB, 10, motor - 40, 60)
    s.part("motor_stand", stand)
    s.unit("swing_motor", "SM-42", "base", "swing", [*HUB, motor], [0, 0, 1], [1, 0, 0])
    s.joint("swing", "swing_motor", 0)
    load = on_circle(0)
    arm = box(load[0], HUB[1] - 12, motor + 7, HUB[0], HUB[1] + 12, motor + 15).union(rod(*HUB, motor + 7, motor + 22, 24)).union(rod(*load, motor + 7, motor + 15, 40))
    s.part("swing_arm", arm.cut(rod(*HUB, motor, motor + 40, 5)), "swing")
    s.part("vial_nest", cup(*load, motor + 15, NEST, 6), "swing", "plastic")
    # funnel, its spout ends 3 mm above the vial
    z = NEST + 57 + 3
    profile = [(5, z), (8, z), (8, z + 12), (22, z + 37), (22, z + 56), (18.5, z + 56), (18.5, z + 36), (5, z + 12)]
    funnel = cq.Workplane("XZ").polyline(profile).close().revolve(360, (0, 0, 0), (0, 1, 0))
    s.part("funnel", funnel, material="plastic")
    plate = box(-24, -36, z + 40, 30, 26, z + 46).cut(rod(0, 0, z, z + 80, 44))
    s.part("funnel_plate", plate)
    # upright with the cradle motor
    upright = box(-24, -52, 10, 30, -36, LIP + 21).cut(rod_y(0, LIP, -60, 0, 28))
    s.part("upright", upright)
    s.unit("cradle_motor", "SM-42", "base", "cradle", [0, -52, LIP], [0, 1, 0], [1, 0, 0])
    s.joint("tilt", "cradle_motor", 0)
    s.part("cradle", cradle(), "cradle", "plastic")
    # water nozzle
    x, y = on_circle(WATER)
    outlet = [x, y, NEST + 57 + 8]
    s.part("nozzle_post", box(x - 10, y - 52, 10, x + 10, y - 32, outlet[2] + 24))
    s.part("nozzle_holder", box(x - 10, y - 32, outlet[2] + 6, x + 10, y + 10, outlet[2] + 20).cut(rod(x, y, 0, 400, 12)))
    s.part("nozzle", rod(x, y, outlet[2], outlet[2] + 26, 12).cut(rod(x, y, 0, 400, 2.4)), material="steel")
    s.write()
    return {"pour_vial": ("swing", (*load, NEST)), "pour_dish": ("cradle", (-41, 0, LIP - 2))}, {"part": "nozzle", "outlet": outlet, "axis": [0, 0, -1]}


def cradle():
    """Two slots carry the flanges of the dish. It is pushed in from the left up to the stop. Drawn in the frame of the dish."""
    c = box(-22, -29, 5, 28, 29, 16).union(box(-22, -29, -6, 18, 29, 5))
    c = c.cut(box(-60, -19.6, -7, 60, 19.6, 30)).cut(box(-60, -23.5, 9.8, 25.4, 23.5, 12.4))
    c = c.union(box(-22, -29, -6, 10, 29, -0.1)).translate((-41, 0, LIP - 2))
    c = c.union(box(-40, -29, LIP - 3, 0, -24, LIP + 9)).union(rod_y(0, LIP, -38, -24, 18))
    return c.cut(rod_y(0, LIP, -60, -20, 5))


# ---- capping station. Origin below the vial ----
VIAL, CAPS, RAIL = 150.0, (79.0, 117.0, 155.0), 305.0                               # heights of the vial and of the level slide, places of the caps


def cap():
    s = Station("cap")
    s.part("base_plate", screws(box(-48, -46, 0, 232, 142, 10), [(-37.5, -37.5), (212.5, -37.5), (212.5, 87.5), (-37.5, 87.5)]))
    s.part("pedestal", cup(0, 0, 10, VIAL, 3, 38), material="plastic")
    s.unit("vial_clamp", "VC-28", "base", None, [0, 0, VIAL + 4], [0, 0, 1], [0, -1, 0])
    s.part("clamp_stand", box(34, -30, 10, 110, 30, VIAL - 16))
    s.part("back_plate", box(-46, 128, 10, 230, 140, RAIL + 22))
    seat = VIAL + 45
    plate = box(62, -20, seat - 8, 173, 128, seat + 2)
    for x in CAPS:
        plate = plate.cut(rod(x, 0, seat, seat + 5, 26.6))
    s.part("cap_plate", plate.cut(box(50, 40, seat - 20, 74, 200, seat + 20)), material="plastic")
    s.unit("level_slide", "LS-40-160", "base", "carriage", [-36, 88, RAIL], [1, 0, 0], [0, 0, -1])
    x, chuck = CAPS[1], VIAL + 85                                             # drawn at home: above the second cap, lifted by 38
    s.part("carriage_plate", box(x - 26, 65, RAIL - 50, x + 26, 82, RAIL + 30), "carriage")
    s.unit("upright_slide", "LS-28-40", "carriage", "head", [x, 37, RAIL - 50], [0, 0, 1], [1, 0, 0])
    s.part("hand_bracket", box(x - 26, 28, chuck + 54, x + 26, 31, RAIL + 34), "head")
    s.unit("cap_hand", "CC-25", "head", "hand", [x, 0, chuck], [0, 0, 1], [1, 0, 0])
    s.joint("travel", "level_slide", x + 3)                                   # 3 mm before the end of the slide above the vial
    s.joint("lift", "upright_slide", 38)
    s.joint("turn", "cap_hand", 0)
    s.write()
    return {"cap_vial": ("base", (0, 0, VIAL)), **{f"cap_seat_{i}": ("base", (x, 0, seat)) for i, x in enumerate(CAPS, 1)}}


# ---- rack. The vials stand higher, so that the level hand reaches them over the dishes ----
def rack():
    s, vial, dish = Station("rack"), 80.0, 46.0
    s.part("base_plate", screws(box(-95, -112, 0, 86, 112, 10), [(12.5, -100), (12.5, 100), (-87.5, 0)]))
    out = {}
    x = -40
    for n, y in ((1, -80.0), (2, 0.0), (3, 80.0)):
        s.part(f"vial_block_{n}", cup(55, y, 10, vial, 6), material="plastic")
        bridge = box(x - 22, y - 26, 10, x + 24, y + 26, dish + 5).cut(box(x - 60, y - 19.6, dish, x + 60, y + 19.6, dish + 40))
        front = box(x + 24, y - 22, dish - 14, x + 34, y + 22, dish + 5)
        nose = cq.Workplane(origin=(x, y, dish)).polyline([(20, -19.6), (25.8, -19.6), (42, -8.8), (42, 8.8), (25.8, 19.6), (20, 19.6)]).close().extrude(20)
        bridge = bridge.union(front.cut(nose))
        for k in (-1, 1):
            bridge = bridge.union(box(x - 28.5, min(y + 13 * k, y + 26 * k), 10, x - 25.6, max(y + 13 * k, y + 26 * k), dish + 5)).union(box(x - 28.5, min(y + 13 * k, y + 26 * k), 10, x - 21, max(y + 13 * k, y + 26 * k), dish - 1))
        s.part(f"dish_bridge_{n}", bridge, material="plastic")
        out[f"rack_vial_{n}"], out[f"rack_dish_{n}"] = ("base", (55, y, vial)), ("base", (x, y, dish))
    s.write()
    return out


# ---- photo station. A drawer carries the vial into a dark box. Origin below the vial in the closed drawer ----
def photo():
    s, floor, seat, top = Station("photo"), 62.0, 81.0, 143.0                 # floor and ceiling of the box, height of the vial
    s.part("base_plate", screws(box(-182, -55, 0, 76, 55, 10), [(-162.5, -37.5), (-162.5, 37.5), (62.5, -37.5), (62.5, 37.5)]))
    s.unit("drawer_slide", "LS-40-120", "base", "drawer", [-179.5, 0, 50], [1, 0, 0], [0, -1, 0])
    case = box(-42, -45, 10, 50, 45, top + 5).cut(box(-43, -40, floor + 5, 45, 40, top)).cut(box(-43, -40, 9, 45, 40, floor))
    s.part("dark_box", case.cut(rod(0, 0, 0, 200, 20).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, seat + 25)).intersect(box(44, -20, 0, 60, 20, 200))), material="plastic")
    s.unit("camera", "CM-40", "base", None, [50, 0, seat + 25], [-1, 0, 0], [0, 1, 0])
    drawer = box(-61.5, -24, 56, -47.5, 24, 70).union(box(-55.5, -55, 60, -47.5, 55, top + 15))
    drawer = drawer.union(box(-47.5, -34.5, floor + 10.5, -21, 34.5, top - 5.5)).union(box(-21, -20, floor + 10.5, 20, 20, seat))
    s.part("drawer", drawer.union(cup(0, 0, seat - 1, seat, 6)), "drawer", "plastic")
    s.joint("slide", "drawer_slide", 116)
    s.write()
    return {"photo_vial": ("drawer", (0, 0, seat))}


# ---- carrier on the shelf of the mobile robot ----
def carrier():
    s, seat = Station("carrier"), 20.0
    s.part("base_plate", screws(box(-32, -85, 0, 32, 85, 8), [(-25, 0), (25, 0), (0, -75), (0, 75)]))
    for i, y in ((1, -30), (2, 30)):
        s.part(f"nest_{i}", cup(0, y, 8, seat, 16), material="plastic")
    s.write()
    return {"carrier_1": ("base", (0, -30, seat)), "carrier_2": ("base", (0, 30, seat))}


if __name__ == "__main__":
    seats, nozzle = pour()
    places = {"pour": seats, "cap": cap(), "rack": rack(), "photo": photo(), "carrier": carrier()}
    layout = {"machines": AT, "docks": DOCKS, "envelopes": json.loads((HERE / "envelopes.json").read_text()), "seats": {}}
    for name, got in places.items():
        for seat, (body, p) in got.items():
            layout["seats"][seat] = {"body": body, "at": [round(p[0] + AT[name][0], 4), round(p[1] + AT[name][1], 4), p[2]], "heading": 0}
    (OUT / "layout.json").write_text(json.dumps(layout, indent=1))
    program = json.loads((HERE / "program.json").read_text())
    (OUT / "program.json").write_text(json.dumps({**program, "nozzle": nozzle}))
