# Self-driving laboratory design task

A [Harbor](https://www.harborframework.com/) task for [AssetOpsBench](https://github.com/ibm-foundation/AssetOpsBench/issues/816). The agent designs a laboratory with two robot cells and a mobile robot. It plans the layout, models five stations in CAD and programs seven machines.

**[Report (PDF)](docs/report.pdf)** | **[Task](tasks/cross-domain-workflows/design-mobile-robot-lab/README.md)** | **[The 30 checks](tasks/cross-domain-workflows/design-mobile-robot-lab/environment/input/rules.md)**

## What the agent designs

![The given room with two robot arms, a mobile robot and a shaker, and the layout, preparation cell and analysis cell of the reference design](docs/images/task.jpg)

## The reference design at work

![Eight moments of the process, from pouring powder to returning the last vial, and the schedule of all seven machines](docs/images/process.jpg)

## Different designs can earn all 30 points

![The reference design next to designs by Claude Opus 5.6 and gpt-6.3-astra, with their schedules and the 7-minute limit](docs/images/designs.jpg)

## Each of these errors costs one point

![A light leak, a mobile robot that leaves too early, too little clearance, and a mobile robot too close to the column](docs/images/faults.jpg)

## Results

| Model | Agent | Attempts | Passed | Scores out of 30 | Setup failures |
| --- | --- | --- | --- | --- | --- |
| gpt-6.3-astra | Codex CLI | 4 | 4 | 30, 30, 30, 30 | 0 |
| Claude Sonnet 5.6 | Claude Code | 3 | 2 | 30, 28, 30 | 0 |
| Claude Opus 5.6 | Claude Code | 4 | 2 | 30, 29, 11, 30 | 0 |
| gpt-6.2-sol | Codex CLI | 3 | 1 | 11, 30, 24 | 0 |

A pass requires all 30 points. Each attempt ran outside Harbor with a 30-minute limit. One additional Sonnet attempt ended after 12 minutes when its terminal closed. We excluded it and repeated the attempt. In Harbor 0.25.0, the reference design passed all three runs, and an empty submission failed.

## Run it

```sh
git clone https://github.com/SDLPARK/self-driving-lab-task
cd self-driving-lab-task
T=tasks/cross-domain-workflows/design-mobile-robot-lab
harbor run -p $T --agent oracle
harbor run -p $T --agent terminus-2 --model "<provider>/<model-id>"
```

The [authoring folder](authoring/design-mobile-robot-lab/README.md) contains tests for the verifier and a second design that earns 30 points.

## Report

[![All six pages of the report](docs/images/report.jpg)](docs/report.pdf)

## License

Apache-2.0. Made at KAIST by the developers of [SHAPE](https://github.com/SDLPARK/shape). The task does not require SHAPE.
