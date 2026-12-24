"""Tables of the four formulations: analyze.py <out dir> <quick|full>.

Only the full set of cases is compared with the three relative claims of the paper's abstract.
Commands, pushes and metrics are our own; the protocol of the paper is not known to us."""
import collections
import csv
import pathlib
import statistics
import sys

VARIANTS = ("FWD", "CFWD", "ID", "CID")
FORWARD, INVERSE = VARIANTS[:2], VARIANTS[2:]


def rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def results(out, name):
    return {v: rows(out / f"res_{name}_{v}.csv") for v in VARIANTS}


def group_mean(values, group):
    return statistics.mean(values[v] for v in group)


def replay(path):
    data = collections.defaultdict(lambda: collections.defaultdict(list))
    for r in rows(path):
        for key in ("wall_ms", "shift_ms", "cpu_ms", "prim", "dual"):
            data[r["variant"]][key].append(float(r[key]))
        data[r["variant"]]["solver_ms"].append(float(r["wall_ms"]) - float(r["shift_ms"]))
    med = {v: {k: statistics.median(x) for k, x in data[v].items()} for v in VARIANTS}
    print(f"\n{path.name}: medians over {len(data['FWD']['wall_ms'])} solves per formulation")
    for v in VARIANTS:
        m = med[v]
        print(f"  {v:5s} wall {m['wall_ms']:7.3f} ms (without the horizon shift {m['solver_ms']:7.3f})  cpu {m['cpu_ms']:7.3f} ms  wall/CFWD "
              f"{m['wall_ms'] / med['CFWD']['wall_ms']:5.2f}  prim.res {m['prim']:.2e}  dual.res {m['dual']:.2e}")
    return med


def nominal(out, name):
    res = results(out, name)
    print(f"\n{name}: RMSE of the planar base velocity (m/s), true state of the simulator; F = fell")
    for i, r in enumerate(res["FWD"]):
        cells = []
        for v in VARIANTS:
            c = res[v][i]
            cells.append(f"{v} {'F' if c['fell'] == '1' else ' '}{float(c['rmse_lin']):.4f} (vx {float(c['mean_vx']):+.2f})")
        print(f"  cmd ({r['vx']}, {r['vy']}, {r['wz']}):  " + "  ".join(cells))
    falls = {v: sum(c["fell"] == "1" for c in res[v]) for v in VARIANTS}
    means = {}
    for key in ("rmse_lin", "rmse_wz", "rmse_z", "rms_rollpitch", "tau_rms", "cpu_ms"):
        means[key] = {v: statistics.mean(float(c[key]) for c in res[v]) for v in VARIANTS}
        print(f"  mean {key:14s}" + "  ".join(f"{v} {means[key][v]:8.4f}" for v in VARIANTS))
    print(f"  falls {falls}")
    return means["rmse_lin"], falls


def size(row):
    """Size of the push; vertical ones keep their sign (up is positive)."""
    return abs(float(row["push_fx"])) + abs(float(row["push_fy"])) + float(row.get("push_fz") or 0)


def push(out, name):
    res = results(out, name)
    forces = sorted({size(r) for r in res["FWD"]})
    ok = {v: collections.Counter() for v in VARIANTS}
    total = collections.Counter()
    for v in VARIANTS:
        for r in res[v]:
            f = size(r)
            side = "x" if float(r["push_fx"]) else "y" if float(r["push_fy"]) else "z"
            total[f] += v == "FWD"
            ok[v][f] += r["fell"] == "0"
            ok[v][side] += r["fell"] == "0"
    print(f"\n{name}: pushes survived (0.1 s each)")
    for f in forces:
        print(f"  {f:5.0f} N: " + "  ".join(f"{v} {ok[v][f]:3d}/{total[f]}" for v in VARIANTS))
    surv = {v: sum(ok[v][f] for f in forces) for v in VARIANTS}
    for side in "xyz":
        if any(side in ok[v] for v in VARIANTS):
            print(f"  along {side}:", {v: ok[v][side] for v in VARIANTS})
    print(f"  all: {surv} of {len(res['FWD'])}")
    return surv


def compare_with_abstract(med, rmse, falls, surv):
    wall = {v: med[v]["wall_ms"] for v in VARIANTS}
    c1 = max(wall[v] for v in FORWARD) < min(wall[v] for v in INVERSE)
    c2 = not any(falls.values()) and group_mean(rmse, FORWARD) < group_mean(rmse, INVERSE)
    c3 = group_mean(surv, INVERSE) > group_mean(surv, FORWARD)
    answer = {True: "seen", False: "not seen"}
    print("\nRelative claims of the abstract, in our own tests:")
    print(f"  C1 both forward formulations faster than both inverse ones: {answer[c1]}")
    print(f"  C2 forward pair tracks better in nominal walking: {answer[c2]} "
          f"(mean {group_mean(rmse, FORWARD):.4f} against {group_mean(rmse, INVERSE):.4f} m/s)")
    print(f"  C3 inverse pair survives more pushes: {answer[c3]} "
          f"(mean {group_mean(surv, INVERSE):.1f} against {group_mean(surv, FORWARD):.1f})")
    print(f"[full] {c1 + c2 + c3} of 3 claims seen; our criterion (all three) is {'met' if c1 and c2 and c3 else 'NOT met'}")


def main():
    out, mode = pathlib.Path(sys.argv[1]), sys.argv[2]
    med = [replay(p) for p in sorted(out.glob("replay_t*.csv"))][0]
    rmse, falls = nominal(out, "nominal")
    surv = None
    for name in ("push", "nominal_lat10", "step", "push_lat10", "vertical"):
        if (out / f"res_{name}_FWD.csv").exists():
            if name in ("nominal_lat10", "step"):
                nominal(out, name)
            else:
                counts = push(out, name)
                surv = counts if name == "push" else surv
    if mode == "full":
        compare_with_abstract(med, rmse, falls, surv)
    walks = sum(len(r) for r in results(out, "nominal").values())
    fell = sum(falls.values())
    print(f"\n[demo] RESULT: {walks - fell} of {walks} walks without a fall"
          + ("" if mode == "full" else " (the claims of the paper are not tested by this short demo)"))
    sys.exit(1 if fell else 0)


if __name__ == "__main__":
    main()
