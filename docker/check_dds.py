"""Verdict of one DDS run from the true base pose: check_dds.py <pose csv> <controller log> <vx>."""
import csv
import pathlib
import statistics
import sys


def main():
    with open(sys.argv[1], newline="") as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    for line in pathlib.Path(sys.argv[2]).read_text(errors="replace").splitlines():
        if line.startswith(("[mpc.", "Selected", "[UserCommand]", "[Save")):
            print(" ", line.strip())
    if not rows:
        print("[dds] no pose received")
        sys.exit(1)
    end = rows[-1]["t"]
    trot = [r for r in rows if 7.5 < r["t"] < end - 1.2]
    steady = [r for r in trot if r["t"] > end - 5]
    z = min(r["z"] for r in trot)
    v = statistics.mean(r["vx"] for r in steady)
    print(f"[dds] trot: lowest base {z:.3f} m, travelled x {trot[-1]['x'] - trot[0]['x']:.2f} m, "
          f"mean world vx in the last seconds {v:.3f} m/s (command {sys.argv[3]})")
    print("[dds] RESULT:", "WALKS" if z > 0.2 and v > 0.5 * float(sys.argv[3]) else "FALLS OR STALLS")


if __name__ == "__main__":
    main()
