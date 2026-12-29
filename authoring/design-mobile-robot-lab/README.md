# Program and checks for design-mobile-robot-lab

Nothing in this folder is copied into a container.

| File | Purpose |
| --- | --- |
| `make_inputs.py` | draws the given dish and shaker plate |
| `plan.py` | finds collision-free ways for the arms |
| `make_program.py` | plans all moves of the reference design and writes `program.json` and `envelopes.json` into `solution/` |
| `test_task.py` | checks the inputs, the reference design and the verifier without Docker |
| `alternative/` | a design with another layout, other mechanisms and another schedule that also gets 30 points, made by Claude Opus 5.6 in a trial run |
| `requirements.txt` | CadQuery and the libraries of the verifier, Harbor for the container runs |

The planner uses the clearance measurement of the verifier. The verifier then replays the finished programs from the files alone.

## Run the checks

```sh
cd authoring/design-mobile-robot-lab
pip install -r requirements.txt
python -m unittest -v test_task
```

All checks together take about 30 minutes.

## Plan the programs again

```sh
python ../../tasks/cross-domain-workflows/design-mobile-robot-lab/solution/design.py /tmp/design
python make_program.py /tmp/design a
python make_program.py /tmp/design b
python make_program.py /tmp/design join
python ../../tasks/cross-domain-workflows/design-mobile-robot-lab/solution/design.py /tmp/design
```

The first two plans can run side by side and take about 20 minutes together.

## Run the task in Harbor

```sh
harbor run -p ../../tasks/cross-domain-workflows/design-mobile-robot-lab --agent oracle --n-attempts 3
harbor run -p ../../tasks/cross-domain-workflows/design-mobile-robot-lab --agent nop
```

The reference solution should get reward 1 and a score of 30. The empty run should get 0 for both.
