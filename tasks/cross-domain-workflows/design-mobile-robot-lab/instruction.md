Design a small automated laboratory with two cells and a mobile robot. It prepares three samples and examines them. In the preparation cell, powder is poured from a dish into a vial, water is added and a cap is screwed on. The mobile robot carries the vials to the analysis cell, where they are shaken and photographed in the dark, and brings them back. Each cell has its own robot arm. The two arms, the mobile robot and an orbital shaker are given. You design everything else: where the machines stand and where the mobile robot docks, the CAD models of a pouring station, a capping station, a rack, a photo station and the carrier on the mobile robot, and the programs that run all machines side by side.

The files are in `/app/input` and `/app/tools`:

- `rules.md`: coordinates, the process, the file formats and everything that is checked
- `lab.json`: the room, the two cells, the arms, the mobile robot, the shaker, the items, the loads, the speeds and the limits
- `catalogue.json`: motors, slides, bearings, the cap chuck, the vial clamp and the camera you can use
- `dish.step`, `shaker_plate.step`: the powder dish and the plate of the shaker
- `/app/tools/lab.py`: reads a design, checks its format, works out when each step runs and has the kinematics of the arms

Write the design to `/app/output`:

```
layout.json                              where every machine stands and docks, the space it needs, where the items stand
pour/machine.json, pour/*.step           the pouring station, one STEP file per custom part
cap/machine.json, cap/*.step             the capping station
rack/machine.json, rack/*.step           the rack
photo/machine.json, photo/*.step         the photo station
carrier/machine.json, carrier/*.step     the carrier on the mobile robot
program.json                             one program for each arm, the mobile robot and each station
```

The design is scored out of 30 points with 30 checks of 1 point each, on five criteria. Only a design with 30 points solves the task:

1. **Layout, 5 points.** All machines fit into their cells with gaps between them, the mobile robot can dock, the rack can be loaded from the front, and a screwdriver reaches the screws of every station.
2. **Agreement of layout and CAD, 4 points.** Each station stays inside the space the layout gives it, can be screwed down where it stands, and really holds the items where the layout says.
3. **Complete CAD, 7 points.** All parts are present and firmly joined within each body, no parts overlap, no wall is too thin, the motors and slides carry twice their loads, and no light gets into the photo station.
4. **Simulation, 10 points.** All programs are replayed together with the CAD. All three samples go through the whole process, and at no time may the arms, the stations, the shaker, the items or the surroundings run into each other. Full points need more clearance than the minimum and moves that stop before the end of the slides and of the arms' axes.
5. **Cooperation, 4 points.** The mobile robot finds its way through the room, the arms reach to it only while it is docked, only closed vials ride, and everything is done within the time limit. The time is too short to do one thing after the other.

`rules.md` lists the 30 checks and how each one is measured. Every design that meets the rules is accepted; there is no required shape, mechanism or schedule. `python3 /app/tools/lab.py` shows format errors and the times of the programs. It does not judge the design.

You may run any code and create any working files in the container, but do not change the files in `/app/input` and `/app/tools`. Python 3.12 with CadQuery, NumPy, SciPy and python-fcl is installed. You have 30 minutes, 4 CPUs and 8 GB of memory. There is no network access.
