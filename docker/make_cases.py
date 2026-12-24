"""Write the case lists of the lockstep benchmark: make_cases.py <out dir> <quick|full> [1: add pushes to quick]."""
import csv
import itertools
import pathlib
import sys

VARIANTS = ("FWD", "CFWD", "ID", "CID")
HEADER = "id variant vx vy wz T push_fx push_fy push_fz push_t push_dur latency".split()


def nominal(commands, latency):
    return [[f"cmd{i}", v, *cmd, 8, 0, 0, 0, 0, 0, latency] for i, cmd in enumerate(commands) for v in VARIANTS]


def pushes(forces, phases, latency):
    rows = []
    for force, (dx, dy), phase in itertools.product(forces, ((1, 0), (-1, 0), (0, 1), (0, -1)), phases):
        start = round(3 + phase, 4)
        for v in VARIANTS:
            rows.append([f"push{force}_{dx}_{dy}_{phase}", v, 0.5, 0, 0, start + 3, force * dx, force * dy, 0,
                         start, 0.1, latency])
    return rows


def vertical(forces, phases):
    return [[f"vert{fz}_{p}", v, 0.5, 0, 0, round(6 + p, 4), 0, 0, fz, round(3 + p, 4), 0.1, 0]
            for fz, p in itertools.product(forces, phases) for v in VARIANTS]


def write(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows(rows)


def main():
    out, mode = pathlib.Path(sys.argv[1]), sys.argv[2]
    if mode == "quick":
        write(out / "nominal.csv", nominal([(0.6, 0, 0), (1.2, 0, 0)], 0))
        if sys.argv[3:] == ["1"]:
            write(out / "push.csv", pushes((200, 300, 400), (0,), 0))
        return
    commands = [(0.3, 0, 0), (0.6, 0, 0), (0.9, 0, 0), (1.2, 0, 0), (1.5, 0, 0), (0, 0.3, 0), (0, 0, 0.5)]
    phases = (0, 0.1667, 0.3333)
    write(out / "nominal.csv", nominal(commands, 0))
    write(out / "nominal_lat10.csv", nominal(commands, 0.01))
    write(out / "push.csv", pushes(range(100, 501, 50), phases, 0))
    write(out / "push_lat10.csv", pushes(range(100, 501, 50), (0,), 0.01))
    # exploratory: impacts from above and short flights
    write(out / "vertical.csv", vertical((300, 450, 600, -300, -600, -900, -1200), phases))
    # the authors' scene has a step of 8 cm between x = 1.25 m and x = 1.75 m
    write(out / "step.csv", nominal([(0.3, 0, 0), (0.5, 0, 0), (0.8, 0, 0)], 0))


if __name__ == "__main__":
    main()
