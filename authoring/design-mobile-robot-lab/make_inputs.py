"""Draws the given items: dish.step, shaker_plate.step and, for the verifier, dish_core.step (the dish 0.2 mm smaller on every face)."""
import sys
from pathlib import Path

import cadquery as cq

TASK = Path(__file__).resolve().parents[2] / "tasks/cross-domain-workflows/design-mobile-robot-lab"


def prism(points, z0, z1):
    return cq.Workplane(origin=(0, 0, z0)).polyline(points).close().extrude(z1 - z0)


def box(x0, y0, z0, x1, y1, z1):
    return prism([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1)


def dish():
    """Origin under the middle of the tray, lip towards +x, handle at -x."""
    room = box(-23, -17, 2, 23, 17, 22)
    tray = box(-25, -19, 0, 25, 19, 12).cut(room).union(box(-25, -23, 10, 25, 23, 12).cut(room))
    lip = prism([(25, -19), (41, -8), (41, 8), (25, 19)], 0, 12)
    way = prism([(22.9, -17), (41.1, -6), (41.1, 6), (22.9, 17)], 2, 22)
    return tray.union(lip).union(box(-45, -10, 0, -25, 10, 22)).cut(way).cut(room)


def dish_core(s=0.2):
    tray = box(-25 + s, -19 + s, s, 25, 19 - s, 12 - s).union(box(-25 + s, -23 + s, 10 + s, 25 - s, 23 - s, 12 - s))
    lip = prism([(24.9, -19 + s), (25, -19 + s), (41 - s, -8 + 1.3 * s), (41 - s, 8 - 1.3 * s), (25, 19 - s), (24.9, 19 - s)], s, 12 - s)
    room = box(-23 - s, -17 - s, 2 - s, 23, 17 + s, 30)
    way = prism([(22.9, -17 - s), (41.5, -6 - s), (41.5, 6 + s), (22.9, 17 + s)], 2 - s, 30)
    return tray.union(lip).union(box(-45 + s, -10 + s, s, -25 + s + 0.1, 10 - s, 22 - s)).cut(room.union(way))


def shaker_plate():
    holes = cq.Workplane(origin=(0, 0, 96)).pushPoints([(-30, 0), (30, 0)]).circle(14.75).extrude(40)
    return box(-75, -55, 88, 75, 55, 94).union(box(-60, -30, 94, 60, 30, 122)).cut(holes)


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    for name, shape, folders in (("dish", dish(), ("environment", "tests")), ("shaker_plate", shaker_plate(), ("environment", "tests")), ("dish_core", dish_core(), ("tests",))):
        for folder in [out] if out else [TASK / f / "input" for f in folders]:
            cq.exporters.export(shape, str(folder / f"{name}.step"))
