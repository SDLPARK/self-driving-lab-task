# design-mobile-robot-lab

The agent designs an automated laboratory with two cells. In the preparation cell, powder is poured from a dish into a vial, water is added and a cap is screwed on. A mobile robot carries the vials to the analysis cell, where they are shaken and photographed in the dark, and brings them back. Each cell has its own robot arm. The agent decides where the machines stand and where the mobile robot docks, draws five stations in CAD, and writes one program for each arm, the mobile robot and each station. All programs run side by side. The pouring station, the capping station and the rack of the reference design follow a cell designed by [SHAPE](https://github.com/SDLPARK/shape) and were redrawn in simpler form. The photo station, the carrier and the arrangement of the two cells were drawn for this task.

| | |
| --- | --- |
| Task family | Cross-domain workflows |
| Asset classes | laboratory automation, robot cells, mobile robots |
| MCP servers | None. The inputs are static files in `/app/input`, and `/app/tools/lab.py` checks the format, works out the times and has the kinematics of the arms. |
| Limits | 30 minutes, 4 CPUs, 8 GB RAM, no network, no GPU |

[instruction.md](instruction.md) contains the task exactly as the agent receives it. [rules.md](environment/input/rules.md) lists the 30 checks and how each one is measured.

## Who does this work?

Engineers who build self-driving laboratories. They connect several robot cells with a mobile robot, design the machines that cannot be bought, and find out in simulation whether everything fits together. A change in one place shows up in another. A dock that moves by 25 mm may bring the vials on the mobile robot below the elbow of the arm. A rack that stands too close to the dock leaves no room for the hand that puts back a dish. An arm that waits for the mobile robot at the wrong moment delays the other cell.

## What is evaluated

A design gets up to 30 points for 30 checks of 1 point each. The reward is 1 only for 30 points. The verifier writes the reward, the score and the points of each criterion to `reward.json`, and every problem and the measured values to `report.json`.

| Criterion | Points | Checks |
| --- | --- | --- |
| 1. Layout under space limits | 5 | everything inside the two cells, at least 10 mm between machines, room for the docked mobile robot, clear access to the front of the rack, room for a screwdriver above the screws |
| 2. Agreement of layout and CAD | 4 | envelope of each station against the space its CAD fills in motion, screw holes above threaded holes, support and side walls at every seat, deep pockets on the mobile robot |
| 3. Completeness of the CAD | 7 | no overlaps, every body in one piece, joints of at least 200 mm2, walls of at least 2 mm, drives rated for twice their load in every pose, open nozzle, no light in the closed photo station |
| 4. Interference in simulation | 10 | the five process steps of all three samples, clearance of at least 3 mm and, for the full score, 5 mm at every time, items that pass through nothing, path of the powder and the water, gripping and capping, distance to the end of every slide and arm axis |
| 5. Cooperation of the machines | 4 | way of the mobile robot through the room, arms reach to it only while it is docked, only closed vials ride, time limit |

A design whose programs do not take all three samples through the whole process gets no points for the checks on motion. A design with a format error gets 0 points.
