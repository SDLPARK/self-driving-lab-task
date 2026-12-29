# Rules of the laboratory

Lengths are in mm, angles in degrees, masses in kg, times in s, forces in N and torques in Nm. All dimensions are in `lab.json` and `catalogue.json`. Boxes are `[x min, y min, z min, x max, y max, z max]`, tubes `[z from, z to, outer diameter, inner diameter]` and capsules `[z from, z to, diameter]` along the z axis of their frame.

## Space

The origin of the room is its front left corner on the floor. x points to the right, y to the back and z up. The room has a column of the building and an area in front of the door that stays free (`column`, `door`).

There are two cells, `a` and `b`. A cell is a closed box above a bench, `width` x `depth` x `height`. Its frame has its origin in the front left corner of the bench top; x runs along the front wall and y to the back wall. `place` is `[x, y, rotation]` of this frame in the room, with z = `bench_top`. Around the box is a wall 10 mm thick (`wall`). The bench fills the space under the box and its walls down to the floor. The bench has M6 threaded holes every 25 mm in x and y, the first one at (12.5, 12.5).

- Cell `a`, the preparation cell: `arm_a`, the pouring station, the capping station and the rack.
- Cell `b`, the analysis cell: `arm_b`, the shaker and the photo station.

Each cell has one port in its front wall, `port` wide and high, from the bench top upwards. You choose where: `docks` in `layout.json` gives the x of the middle of the port in the frame of each cell. The shelf of the mobile robot enters through it.

The mobile robot has its frame on the floor in the middle of its base, x forward. It docks at a port facing the cell, in the middle of the port and 20 mm (`dock_gap`) in front of the wall. The function `docked` in `lab.py` gives its position `(x, y, heading)` in the room. The frame of the shelf is the frame of the robot moved up to the top of the shelf (`top`). The carrier stands in the `area` of the shelf and is screwed to its M6 threaded holes (`holes`).

Every machine has its own frame with z = 0 on the bench, the carrier on the shelf. A place in `layout.json` is `[x, y, rotation]` in the frame of its cell, for the carrier in the frame of the shelf; the rotation about z is 0, 90, 180 or 270. The arms are already mounted at `arm` and stay there.

## Items

| Item | Its frame |
| --- | --- |
| vial | on its axis, z = 0 at the bottom. Body, neck and the diameter of the open mouth are in `lab.json` |
| cap | on its axis, z = 0 at the lower rim. A closed cap sits at z = `seat_on_vial` of the vial |
| dish | see `dish.step`: the lip points to +x, the handle to -x, z = 0 is its lower face |

The items are `vial_1` to `vial_3`, `dish_1` to `dish_3` and `cap_1` to `cap_3`.

## Process

At the start the vials and the dishes stand in the rack and the caps lie in the capping station. The grippers are empty, the chuck and the clamp are open. Every vial goes through these steps in this order:

1. Powder. The vial stands in seat `pour_vial` and a full dish in seat `pour_dish`. The pouring station tilts the dish about a horizontal axis, lip down, from below 35 to 120 degrees or more. Powder leaves the dish at the lip at every angle from 35 degrees on, and all of it has to end up in the vial.
2. Water. With `{"dose": true}` the nozzle of the pouring station gives water into the vial.
3. Cap. The vial stands in seat `cap_vial`. The clamp holds it, the chuck takes a cap and screws it on. The chuck may take the cap earlier.
4. Shaking. The vial stands on the shaker in cell `b` (seat `shaker_1` or `shaker_2`) for `{"shake": true}`.
5. Photo. The vial stands in seat `photo_vial` for `{"photo": true}`. The camera sees it, and no light from outside reaches it.

The mobile robot carries the vials between the cells in the carrier (seats `carrier_1` and `carrier_2`). At the end all vials and dishes are back in the seats they started from. The arms, the mobile robot and all joints are where they were at the start (the angles of the arms, of the heading of the mobile robot and of rotary joints may differ by whole turns), and the chuck and the clamp are open. The openings of the grippers do not matter. The arms carry vials and dishes. They cannot grip caps.

## Files

The numbers in the examples only show the format.

### layout.json

```json
{
  "machines": {"pour": [280, 150, 180], "cap": [600, 350, 90], "rack": [1075, 225, 0], "shaker": [760, 330, 90], "photo": [300, 400, 0], "carrier": [400, 0, 0]},
  "docks": {"a": 850, "b": 500},
  "envelopes": {"pour": [210, 40, 0, 310, 230, 260], "cap": [...], "rack": [...], "photo": [...], "carrier": [...]},
  "seats": {
    "rack_vial_1": {"body": "base", "at": [1075, 110, 30], "heading": 0},
    "pour_dish": {"body": "cradle", "at": [350, 150, 130], "heading": 180}
  }
}
```

`envelopes`: the box that each of your stations needs, with all its motions, in the frame of its cell (the carrier: of the shelf). `seats`: the frame of each item in the same frame with all joints at home. `heading` is its rotation about z, and `body` is the body of the station that carries it. This may be a moving body, and the seat moves with it. The seats are `rack_vial_1` to `rack_vial_3`, `rack_dish_1` to `rack_dish_3`, `pour_vial`, `pour_dish`, `cap_vial`, `cap_seat_1` to `cap_seat_3`, `photo_vial`, `carrier_1` and `carrier_2`. The two seats of the shaker are given.

### machine.json

```json
{
  "parts": {"base_plate": {"body": "base", "material": "aluminium"}, "cradle": {"body": "cradle", "material": "plastic"}},
  "units": {"tilt_motor": {"type": "GM-42", "fixed": "base", "moving": "cradle", "origin": [0, 60, 130], "z": [0, -1, 0], "x": [1, 0, 0]}},
  "joints": {"tilt": {"units": ["tilt_motor"], "home": 0}}
}
```

- `parts`: every custom part, one valid solid each in `<part>.step`, in the frame of the station, with all joints at home. A body is everything that moves together. The body `base` stands on the bench or the shelf.
- `units`: bought units. `origin`, `z` and `x` place the frame of the unit in the frame of the station. `fixed` and `moving` are the bodies that carry its two sides. The shapes of both sides are in `catalogue.json`. A linear unit moves along its z axis; its moving side is drawn at 0 and is offset by the joint's home value at home. A rotary unit turns about its z axis.
- `joints`: one or more units that move the same body. The `moving` body moves relative to the `fixed` body. Each body except `base` is moved by one joint. Each unit belongs to one joint, except the clamp and the camera, which have no moving side and are fixed to one body. Home of a linear joint is inside `range`, and its moves have to stay inside as well (`end_stops`).
- The capping station has exactly one cap chuck (`CC-25`) and one vial clamp (`VC-28`), the photo station exactly one camera (`CM-40`). No other station has them. The `jaws` box of the clamp is one jaw when closed; it opens by `open_by` along x, and the other jaw is its mirror image in the plane x = 0. The chuck and the clamp each hold their item on the unit's z axis, which points up. The camera looks along its z axis.
- The rack and the carrier have no units.

### program.json

```json
{
  "start": {"arm_a": {"axes": [0, -30, 110, 0, 60, 0], "opening": 40}, "arm_b": {"axes": [0, -30, 110, 0, 60, 0], "opening": 40}, "robot": [1200, 1300, 0]},
  "nozzle": {"part": "nozzle", "outlet": [0, -42, 170], "axis": [0, 0.4472135955, -0.894427191]},
  "programs": {
    "arm_a": [{"move": [10, -30, 110, 0, 60, 0]}, {"close": "vial_1"}, {"open": 40}, {"signal": "vial_1 is in"}],
    "arm_b": [],
    "robot": [{"wait": "vial_1 is in"}, {"drive": -300}, {"turn": 90}],
    "pour": [{"move": {"tilt": -125}}, {"dose": true}],
    "cap": [{"clamp": "close"}, {"chuck": "close"}, {"move": {"x": 68, "lift": 5}}],
    "photo": [{"move": {"lid": 2}}, {"photo": true}],
    "shaker": [{"shake": true}]
  }
}
```

`start` gives the axes and the opening of each arm and `[x, y, heading]` of the mobile robot in the room. It may start at a dock. All joints start at home. `outlet` and `axis` describe the water jet in the frame of the pouring station at home.

There is one program per machine. All programs start at time 0 and run side by side. The steps of one program run one after the other, without pauses. There are at most 5000 steps in total.

| Step | Program | What it does | Time |
| --- | --- | --- | --- |
| `{"move": [6 values]}` | `arm_a`, `arm_b` | moves the six axes together | largest change / 60 degrees per s |
| `{"open": mm}` | `arm_a`, `arm_b` | opens the gripper to this distance between its fingers and releases what it holds | 0.5 |
| `{"close": "vial_1"}` | `arm_a`, `arm_b` | grips a vial or a dish | 0.5 |
| `{"drive": mm}` | `robot` | drives straight ahead, negative values backwards | distance / 300 mm per s |
| `{"turn": degrees}` | `robot` | turns on the spot, positive values to the left | angle / 45 degrees per s |
| `{"move": {"joint": value}}` | `pour`, `cap`, `photo` | moves joints of the station together | the longest of: change / 50 mm per s, change / 90 degrees per s |
| `{"dose": true}` | `pour` | gives the water | 5 |
| `{"clamp": "close"}`, `{"clamp": "open"}` | `cap` | holds or releases the vial | 0.5 |
| `{"chuck": "close"}`, `{"chuck": "open"}` | `cap` | takes or releases a cap | 0.5 |
| `{"photo": true}` | `photo` | takes the photo | 10 |
| `{"shake": true}` | `shaker` | shakes | 60 |
| `{"signal": "name"}` | all | gives a signal. Each name is given only once | 0 |
| `{"wait": "name"}` | all | waits until the signal has been given. Several programs may wait for one signal | |

During a move all axes or joints of the step go through the same fraction of their changes at any time, at constant speed. What a step does to the items happens at its end, and there the fingers and jaws are at their new opening. What lies between the two openings is not checked. For `dose`, `photo` and `shake` the rules hold from its start to its end. All speeds and times are in `lab.json`.

## Arms and grippers

The functions `arm_frames` and `arm_solutions` in `lab.py` are the kinematics. The origin of the tool frame is the grip point. Its z axis points along the fingers and the fingers close along its x axis. `finger` is one finger when the gripper is closed; at an opening w both fingers move out by w / 2.

- A vial is gripped at its body: the closing direction is horizontal within 1 degree, the vial axis goes through the grip point within 0.5 mm, and the grip point is 11 to 34 mm above the bottom of the vial.
- A dish is gripped at its handle: the closing direction is parallel to the dish's y axis within 1 degree, either way round. The grip point is within 0.5 mm of the handle's centre along y and at least 4 mm inside the handle in x and z.
- Before it closes, the opening is at least the width of the item (vial 28, handle 20). To release an item, the gripper opens to at least 1 mm more than the item's width, but it must not touch anything when it opens.
- An item is released in a free seat, within 0.5 mm and 1 degree of the frame of the seat. The turn of a vial about its axis does not matter.
- While a gripper closes or opens at a seat, the station with this seat makes no other step (waits and signals do not count).

## What is checked

There are 30 checks of 1 point each. Every check is all or nothing. The task is solved with 30 points. Limits may be missed by 0.05 mm, walls and envelopes by 0.1 mm, which allows for rounding and for round surfaces that are measured as flat triangles.

| Criterion | Checks | Points |
| --- | --- | --- |
| Layout | `inside`, `gaps`, `docks`, `front`, `tool_access` | 5 |
| Agreement of layout and CAD | `envelopes`, `screws`, `seats`, `pockets` | 4 |
| Complete CAD | `overlaps`, `one_piece`, `joint_area`, `walls`, `drives`, `nozzle`, `dark` | 7 |
| Simulation | `prepared`, `shaken`, `photographed`, `returned`, `clearance`, `reserve`, `items`, `powder_and_water`, `handling`, `end_stops` | 10 |
| Cooperation | `route`, `docking`, `transport`, `time` | 4 |

`envelopes`, `drives`, `dark`, the checks of the simulation from `returned` on and the four checks of the cooperation only count if all three vials are prepared, shaken and photographed. A design with a format error gets 0 points.

### 1. Layout

- `inside`: In each cell, the envelopes of the stations, the foot of the arm and the area of the shaker (`area`, plus 5 mm to all sides for its circular motion) lie inside the space of the cell. They may touch its walls. The envelope of the carrier lies inside the `area` of the shelf.
- `gaps`: In each cell they are at least 10 mm apart from each other.
- `docks`: The port fits into the front wall. The place of the docked shelf (its `area` from the bench up to the top of the envelope of the carrier) lies inside the cell and is at least 10 mm away from everything listed under `inside`.
- `front`: People load the rack through the front wall. Nothing stands between the rack and the front wall over the whole width of the rack and the whole height of the cell, not even the docked shelf, and `arm_a` does not reach into this space at the start.
- `tool_access`: With the stations and the arms in their start position, a screwdriver 11 mm wide and 100 mm long can stand upright on at least three screw holes of each station (see `screws`) without touching any of them. Vials, dishes and caps do not count. These holes alone are not collinear and have the centre of mass between them.

The shaker is not screwed down, so it does not have to fit the holes of the bench.

### 2. Agreement of layout and CAD

- `envelopes`: Over the whole program, no part or unit of a station leaves its envelope, and each face of the envelope is at most 5 mm beyond the station's furthest extent in that direction. The items, the chuck fingers and the clamp jaws do not count.
- `screws`: Each station has at least three through holes for M6 screws that fit the threaded holes below it, those of the bench or, for the carrier, those of the shelf. The hole centres are not collinear, and the vertical projection of the station's centre of mass at home lies within their convex hull. Such a hole must be in a part that rests on the bench or the shelf. The hole must be 6.2 to 7.5 mm in diameter. Solid material must surround the hole to an outer diameter of 10.5 mm throughout the full part thickness of 4 to 40 mm. An 11 mm wide screwdriver must be able to reach the hole from above (nothing of the body `base` within 60 mm above the part around the hole).
- `seats`: Every seat exists in the CAD of the body that carries it, without the chuck fingers and the clamp jaws. A vial or cap placed there stands on at least half of its bottom face, still fits when it is 0.5 mm off, and touches the CAD when it is moved 2.5 mm to any side. A dish that is 0.2 mm smaller on all sides fits in its place, and this smaller dish touches the CAD when it is moved 1.5 mm down or 2.5 mm to the left, to the right or in front of the lip. In the rack, the dish also touches the CAD when moved 2.5 mm towards the handle. In the pouring station, it also touches the CAD when moved 2.5 mm upwards.
- `pockets`: The vials do not tip over during the ride. In the carrier the vial touches the CAD on all sides, when it is moved 2.5 mm, up to a height of at least 15 mm above its bottom.

### 3. Complete CAD

- `overlaps`: Parts and units do not overlap by more than 1 mm3.
- `one_piece`: Within each body, all parts and units are joined into a single piece by flat or cylindrical contact of at least 50 mm2 per joint. Contact means a gap of less than 0.02 mm. `base` has a part that lies on the bench or the shelf.
- `joint_area`: The same with at least 200 mm2 per joint. Only the shaft of a stepper motor or geared motor may stay at 50 mm2.
- `walls`: The walls of your own parts are at least 2 mm thick. The thickness is measured from every point of the surface straight through the material to an opposite face that is parallel within 25 degrees. Up to 10 mm2 of thinner surface per part do not count.
- `drives`: Every joint is rated for at least twice its load. The mass on the moving side, the force or torque along its axis and the moment across it, each times 2, are at most `payload_kg`, `force_N` or `torque_Nm` and `moment_Nm`. All poses of the program count. The moment is taken about the middle of the moving side of the unit (the mean of the centres of the boxes around its shapes in the catalogue). For a slide, it is calculated about all three axes together. For a rotary unit, it is calculated perpendicular to its axis. The loads are the weight, the dish in the cradle (0.05 kg, in every pose), and for joints that carry the chuck also 20 N upwards at the chuck and 1 Nm about its axis. The vials do not count. All weights act together at their common centre of mass. The weight, the 20 N and the 1 Nm are considered separately, and the magnitudes of the resulting forces, torques and moments are added regardless of direction. If a joint has several units, each demand must be met by at least one unit on its own.
- `nozzle`: The part with the nozzle has a straight open bore of at least 2 mm in diameter and 20 mm in length that ends at the outlet, with at least 100 mm3 of the part within a diameter of 12 mm around its last 15 mm and nothing of this part in front of it (12 mm in diameter, 5 mm long).
- `dark`: While the photo is taken,
  - the camera looks horizontally at the axis of the vial (within 1 degree and 1 mm), at a point `height` above the bottom of the vial and from a `distance` between the front of the lens (`from` on its z axis) and the axis of the vial. Nothing of the photo station is in its view, a cylinder of `diameter` from the lens to the vial.
  - no straight line leads from the vial to the outside past the parts and units of the photo station. This is tested with 12000 evenly spread directions from the axis of the vial and from six points on a circle of 24 mm in diameter around it, at 3, 24, 44 and 58 mm above its bottom. The walls of the cell do not help.

### 4. Simulation

All programs are replayed together with the shapes of the CAD, the catalogue and `lab.json`. Clearance is checked at every time, over the whole length of every move.

- `prepared`: All three vials go through powder, water and cap in this order. Powder or water that misses the vial costs `powder_and_water`, not this check.
- `shaken`: Each vial is shaken after its own preparation. It may be shaken again and may wait on the shaker.
- `photographed`: A photo of each vial is taken after it has been shaken.
- `returned`: Every program runs to its end, and at the end everything is back where it started.
- `clearance`: At least 3 mm between: an arm with its gripper and everything else except the items, the walls and the ceiling (the bench and the shelf with the carrier count); two bodies of a station; the stations, the chuck fingers and the clamp jaws; the parts of an arm. Not checked against each other are neighbouring parts of an arm, its column and forearm, its forearm and gripper, the two sides of the units of one joint (your own parts on them do count), and the machines as they stand on the bench. The clamp jaws may come closer to the body that carries the clamp, but not run into it, and the chuck fingers are not checked against the body that carries them. Both also hold for `reserve`. The arms, the chuck fingers and the clamp jaws stay inside the space of their cell, also at the port.
- `reserve`: The same with at least 5 mm. To the shaker, 3 mm are enough. While the shaker runs, all distances to its plate and to the vials on it are 5 mm larger, because the plate moves on a circle of 10 mm in diameter.
- `items`: The items may touch what holds them and slide along it, but nothing may run through them. The fingers and jaws that hold an item are not checked against it. In this check they are 0.2 mm smaller on all sides (every face is moved inwards by 0.2 mm). What an arm carries stays inside the space of its cell.
- `powder_and_water`: The rules for carrying, pouring and water:
  - Open vials with something in them are never tilted by more than 10 degrees, dishes with powder not by an arm.
  - Pouring: at each angle from 35 degrees on, a grain falls straight down from each of the three points in `lip`. On surfaces of the pouring station of 45 degrees or more it slides downhill, on flatter ones it stays. The dish does not catch it. It has to reach the mouth of a vial that stands in `pour_vial` and is still empty. At 120 degrees the dish is empty. The cradle does not tilt the dish to the side or back.
  - Water: the outlet is 5 to 120 mm above the mouth, the jet is at most 45 degrees from vertical and meets the plane of the mouth at most 4 mm from its middle. Nothing is in its way (3 mm in diameter) above the mouth during the 5 s. The dish may be in its seat or not.
- `handling`: The rules under "Arms and grippers", and these:
  - Capping: the clamp closes on a vial whose axis is within 0.3 mm of the axis of the clamp, with the jaws at its body. The open chuck has its fingers at the bottom, so that the z axis of its unit points up, and closes on a cap in its seat, within 0.3 mm of its axis, with at least 5 mm of the cap between the fingers. The chuck then brings the cap onto the vial so that it is on the axis of the vial within 0.3 mm and 9 mm (`turns` x `pitch`) above its final height, within 0.2 mm. One single step screws it on: three turns clockwise seen from above within 1 degree and 9 mm down within 0.1 mm, while the vial is clamped and rests in the clamp. No other rotary joint of the station turns in this step. Then the chuck opens before anything of the capping station moves.
  - Shaking: all vials on the shaker have their caps, and there is at least one. The arm does not take or place a vial there meanwhile.
  - Photo: a vial stands in the photo station.
- `end_stops`: Every slide stays at least 2 mm and every axis of the arms at least 5 degrees inside its range, from the start to the end of the program.

### 5. Cooperation

- `route`: The mobile robot stays in the room. With the carrier and the vials on it, it stays at least 10 mm away from the walls, the ports and the benches of the cells, and at least 50 mm away from the walls of the room, the column and the area in front of the door.
- `docking`: A gripper takes a vial from the carrier or places it there only while the mobile robot stands still at the dock of this cell, within 0.2 mm and 0.05 degrees. While the mobile robot moves, it stays at least 10 mm away from the arms with what they carry, the stations and the shaker.
- `transport`: Only vials with a cap ride. The carrier weighs at most `load_kg`.
- `time`: The last step of all programs ends at most `time_s` after the start.
