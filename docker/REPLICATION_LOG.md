---
venue: IROS
year: 2026
repo: Zionshang__legged-wb-mpc
url: https://github.com/Zionshang/legged-wb-mpc
commit: 5a872d0
paper: "Revisiting Whole-Body NMPC for Legged Robots: Benchmarking Dynamics Formulations for Real-Time Locomotion"
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/bench/ (lockstep.cpp, check_jacobians.cpp, record_pose.cpp, CMakeLists.txt), docker/run_demo.sh, docker/run_full.sh, docker/run_dds.sh, docker/make_cases.py, docker/analyze.py, docker/drive_keys.py, docker/check_dds.py, docker/conda-explicit.txt
base_image: mambaorg/micromamba:1.5.10-jammy
gpu_required: "no"
data: none (Go2 model and scene bundled)
demo: "the authors' four MPC formulations solve the same recorded inputs (time) and walk in MuJoCo on one simulated clock; optional pushes; the full run compares with the three relative claims of the abstract"
run_command: "docker build -t legged-wb-mpc . && docker run --rm legged-wb-mpc"
result: partial
result_detail: "paper closed access, only the abstract's relative claims tested, 1 of 3 holds: forward pair tracks better (velocity RMSE 0.125 vs 0.134 m/s, due to CFWD alone); NOT both forward faster (2 threads: FWD 18.0, CID 20.8, CFWD 21.7, ID 24.2 ms; paper setup 8 threads); NOT inverse more robust in our own push test (survived of 108: CFWD 69, FWD 28, ID 27, CID 21); all four walk in lockstep simulation; robot tests not run"
fixes: "Release build type (with the readme's cmake line the assertions stay on and the controller aborts when the MPC mode starts); aligator build pinned to 0.19.0=*_2, unitree_sdk2 to e02dc70, MuJoCo 3.3.6; own lockstep harness instead of three real-time threads; flat copy of the scene without the 8 cm step; Xvfb and a pseudo-terminal for the readme pipeline; num_threads 2-3 instead of 8 on 3 CPUs"
image_size: 3.2 GB
build_minutes: 12
work_minutes: 170
date: "2026-12-24"
---

## Summary

The four formulations of the repository build and run, and all four walk in simulation. The paper is not public (only its
abstract is), so its numbers could not be compared; the test was whether the relative claims of the abstract appear with the
authors' configuration. **One of three does.** Nominal tracking: the forward pair has the lower velocity error (0.125 against
0.134 m/s), but only because of `CFWD` (0.114); `FWD`, `ID` and `CID` are equal within 0.001 m/s. Speed: with 2 solver threads
`FWD` is fastest (18.0 ms) and `ID` slowest (24.2 ms), but `CFWD` (21.7 ms) is slower than `CID` (20.8 ms); with 3 threads
these two are level (18.1 and 18.0 ms). The authors use 8 threads, which was not possible here. Robustness: in our push test `CFWD`
survives most (69 of 108), against 28 for `FWD`, 27 for `ID` and 21 for `CID`, so the advantage of the inverse pair did not appear
here; the paper's own disturbance test is unknown to us and not in the repository, so this does not contradict the paper. The
original criterion (all three claims) **failed**. Result: **partial**. The default demo was changed after these results, for the
upstream pull request: it now shows the solve times and two walks per formulation and gives no verdict on the paper.

## Repository

C++ whole-body MPC for the Unitree Go2 on aligator 0.19 (ProxDDP), one commit (`5a872d0`, 30 June 2026), no issues, one
branch. `ocp_variant` in `config/parm.yaml` selects forward dynamics (`FWD`, contact forces are inputs), constrained forward
dynamics (`CFWD`, the paper's CFD), inverse dynamics (`ID`) or condensed inverse dynamics (`CID`, the default is `CFWD`).
Costs, horizon (50 steps of 12.5 ms), one solver iteration per MPC step and the trot are the same for all. The simulator is
the Unitree MuJoCo bridge; controller and simulator are separate programs that talk over DDS. The repository has no benchmark
script, no push or terrain experiment script, no result files and no number of the paper.

**The paper.** No public copy was found (arXiv title, author and abstract searches, OpenAlex and Semantic Scholar: closed
access, no repository copy; web search; the authors' GitHub pages). Only the abstract is public. It claims: "forward
formulations excel in computational speed and nominal tracking accuracy, whereas inverse formulations maximize dynamic
robustness under extreme impacts", with CFD preferred for nominal tracking under tight budgets and CID as the strongest
default. The paper's tables and figures could therefore not be compared, and its robot experiments were not run.

## Steps

1. Read the code. `config/parm.yaml` is used unchanged, except `ocp_variant` and `num_threads`.
2. **Criterion, written before the first run** (`criterion.txt`), because only relative claims are public:
   C1 speed: `max(FWD, CFWD) < min(ID, CID)` in the median time of one MPC iteration on the same inputs.
   C2 tracking: nobody falls in 7 commands and mean velocity RMSE of the forward pair is below that of the inverse pair.
   C3 robustness: the inverse pair survives more of 108 pushes than the forward pair. PASS = all three.
   One amendment, before any formulation had run: C1 was planned with 1 thread, but the solver class refuses it
   (`numThreads (1) should be greater than or equal to 2`), so it is wall time with 2 threads.
3. Docker image: conda environment of the authors with the last aligator 0.19.0 build before the repository date
   (`np2py310hd020e0c_2`; pinocchio 4.0.0, eigen 5.0.1, gcc 16.2; all versions in `docker/conda-explicit.txt`),
   unitree_sdk2 at `e02dc70` (17 June 2026), MuJoCo 3.3.6.
4. **The build of the readme aborts.** `cmake -S . -B build` sets no build type. The conda compilers put `-DNDEBUG` in
   `CPPFLAGS`, which CMake does not read, so assertions stay on. The controller stands up and stops when the MPC starts:
   `Assertion 'quaternion::isNormalized(quat0)' failed` (the DDS quaternion is single precision; `dds_readme/ctl_CFWD.txt`).
   With `-DCMAKE_BUILD_TYPE=Release` it runs. Repeated later with the same outcome (readme build: `CFWD` and `ID` abort; Release: no
   abort). It does not depend on our pins: the 0.19.0 builds of aligator use pinocchio 3.8.0 or 4.0.0, and both have this
   assertion with the tolerance 1e-8 (read in the sources, only 4.0.0 was run). The repository has no preset or note about the
   build type, but `.gitignore` lists `.vscode`, so the authors may set it in their editor; `simulate/CMakeLists.txt` compiles
   with `-O3 -DNDEBUG` when no type is given.
5. A second assertion concerns `CID` only: `src/mpc/condensed_inv_dyn_function.cpp:93` subtracts an 18-row product from a
   6-row column (`.topRows(6)` is missing; the torque function has `.bottomRows(na)` in the same place). In Release this is
   harmless: Eigen evaluates this product entry by entry over the 6 rows of the destination. A finite-difference check gives an
   error of 6e-8 for entries up to 171, and a 4 s walk with the corrected line gave an identical trajectory file. With assertions on,
   `CID` stops at this line, and with the corrected line it walks; `FWD`, `CFWD` and `ID` walk as they are (lockstep harness, whose
   quaternion is in double precision). The expression alone under the address sanitizer shows no access out of bounds.
   So the authors' file is used unchanged.
6. **Lockstep harness** (`docker/bench/lockstep.cpp`). With 3 CPUs an MPC iteration takes longer than its period of 12.5 ms, so a
   real-time comparison would measure this computer. The harness links the authors' classes, repeats the loop of `main.cpp`
   in the same order and the motor law of the bridge, and advances physics (1 ms), controller (1 kHz) and MPC (12.5 ms) on one
   simulated clock. The solution becomes visible after a fixed latency, equal for all formulations (0 ms; 10 ms as
   sensitivity). Each run lies 0.5 s, stands up until 5 s and then trots. Commands rise by 0.1 every 0.1 s, as with the keys.
   Metrics use the true state of MuJoCo; the controller uses the authors' Kalman filter.
7. **Timing** (`replay`): the MPC inputs of a 5 s walk at 0.6 m/s are recorded once per formulation (4 sources). All four
   formulations then solve these inputs, solve by solve in rotating order, 3 repetitions: 4800 solves per formulation.
8. Pushes: 0.1 s on the base while walking at 0.5 m/s, 100 to 500 N in steps of 50 N, along +-x and +-y, at 3 phases of the
   gait. Survived = no tilt above 45 deg (the authors' safety check) and base above 0.15 m for the next 3 s.
9. Readme pipeline over DDS with Xvfb and keys through a pseudo-terminal (`docker/run_dds.sh`), in the container's own
   network. The DDS domain is fixed to 1 in `main.cpp:40`, so the assigned domain 69 was not used.

## Result

Full run (`full/summary.txt`), criterion of step 2, with the output as it was printed then:

| Claim of the abstract | FWD | CFWD | ID | CID | Forward pair against inverse pair | Holds? |
| --- | --- | --- | --- | --- | --- | --- |
| C1 speed: median time per MPC iteration, 2 threads (ms) | 18.0 | 21.7 | 24.2 | 20.8 | slowest forward 21.7, fastest inverse 20.8 | **no** |
| C2 tracking: mean velocity RMSE, 7 commands (m/s) | 0.1348 | 0.1144 | 0.1343 | 0.1341 | 0.1246 against 0.1342 | yes, by `CFWD` alone |
| C3 robustness: pushes survived, of 108 | 28 | 69 | 27 | 21 | 48.5 against 24.0 | **no** |

```
Claims of the abstract (no number of the paper is public):
  C1 both forward formulations faster than both inverse ones: NO
  C2 forward tracks better in nominal walking: yes (mean 0.1246 against 0.1342 m/s; strict order: no)
  C3 inverse survives more pushes: NO (mean 24.0 against 48.5; strict order: no)
[demo] RESULT: FAIL
```

**Speed.** Medians of 4800 solves per formulation on the same inputs, wall time in ms:

| Threads | FWD | CFWD | ID | CID |
| --- | --- | --- | --- | --- |
| 2, whole iteration | 18.0 | 21.7 | 24.2 | 20.8 |
| 2, without the horizon shift | 14.9 | 18.5 | 20.4 | 17.4 |
| 3, whole iteration | 15.6 | 18.1 | 20.6 | 18.0 |
| 3, without the horizon shift | 12.3 | 14.7 | 16.6 | 14.4 |

Within each family the order is clear: `FWD` before `CFWD`, `CID` before `ID`. `CFWD` gains most from the third thread (3.8 ms
without the shift, `CID` 3.0 ms). Would it be faster than `CID` with the authors' 8 threads? Not measured. In `CFWD` the contact
force cost and the friction cone of each stance foot each solve the constrained dynamics again (`contact-force.hxx:20,34` and
`multibody-friction-cone.hxx:20,36` of aligator), so a trot stage with two stance feet solves it five times. This work is
parallel over the stages. It may explain both the cost and the gain; this was not tested separately.

**Tracking.** No fall in 28 walks. Up to 0.6 m/s `CFWD` is worse than the others (0.090 against 0.070 to 0.071 m/s at 0.6 m/s); from
0.9 m/s on, sideways and in turning it is better (0.188 against 0.255 to 0.257 m/s at 1.5 m/s). `CFWD` is worse in yaw rate (0.064 against
0.053 rad/s). With 10 ms latency the picture is the same (0.124 against 0.153 m/s for the three others).

**Pushes.** Survived, of 12 per size:

| | 100 N | 150 | 200 | 250 | 300 | 350 | 400 | 450 | 500 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| FWD | 12 | 5 | 5 | 3 | 3 | 0 | 0 | 0 | 0 |
| CFWD | 12 | 12 | 10 | 8 | 8 | 8 | 6 | 3 | 2 |
| ID | 12 | 7 | 3 | 3 | 1 | 1 | 0 | 0 | 0 |
| CID | 12 | 5 | 3 | 1 | 0 | 0 | 0 | 0 | 0 |

With 10 ms latency (36 pushes): 15, 26, 15 and 13. On the authors' scene with its 8 cm step, at 0.3, 0.5 and 0.8 m/s: `CFWD` never
falls, `FWD` and `ID` fall once (0.8 m/s), `CID` twice (0.5 and 0.8 m/s). `CFWD` differs from the others in one more point: it damps the
velocity of a stance foot (`contact_baumgarte_kd: 100`), while the others demand zero velocity as an equality constraint.

Exploratory, after the results (`CFWD` only, the 36 pushes of the first gait phase, and walks at 0.6 and 1.2 m/s): the damping is
necessary, but its exact value does not explain the difference. With 80 (1 / time step, which brings the foot velocity to zero in one
step, the nearest equivalent of the constraint of the others) `CFWD` survives 23 of 36, with 100 it survives 24. The others survive 16
(`FWD`), 15 (`ID`) and 12 (`CID`) of the same 36. With 20 it survives 17 and falls at 1.2 m/s; with 0 it survives 9 and falls in
both walks without any push. The reason for the robustness of `CFWD` remains open.

Vertical pushes (exploratory, added after C3 had failed, not part of the criterion; "extreme impacts" could mean landings): 300 to
600 N up and 300 to 1200 N down, 3 phases, 21 per formulation. Survived: `FWD` 6, `CFWD` 9, `ID` 7, `CID` 7. This does not show a
clear advantage of the inverse formulations either (`vertical/table.txt`).

**Readme pipeline over DDS** (real time, viewer in Xvfb, 3 solver threads, 0.5 m/s, 10 s, one run each; `dds/res_*.txt`):

| | mean time per iteration (period 12.5 ms) | outcome |
| --- | --- | --- |
| FWD | 22.9 ms | walks 4.7 m, 0.51 m/s at the end |
| CFWD | 38.1 ms | walks 2.7 m, 0.29 m/s at the end |
| ID | 50.5 ms | falls after 1.2 m |
| CID | 61.7 ms | falls after 0.8 m |

The falls come from this computer: the viewer, both DDS programs and the solver share 3 CPUs, and the MPC runs at a quarter or less of
its rate. A lockstep check with the same delays agrees (`slow/res_final.csv`, 0.5 m/s): with 23 ms per iteration all four walk, with
38 ms only `CFWD` stays up, with 50 ms `ID` and `CID` fall. So these falls are no fault of the authors' code.

**Short demo of the replication** (`demo/summary.txt`, 20 minutes on the loaded host; now `-e PUSH=1`): a second run of part of the cases. The velocity errors
are the same in every printed digit, the time ratios to `CFWD` are 0.83, 1.05 and 0.96 (`FWD`, `ID`, `CID`; full run 0.83, 1.12,
0.96), and the verdict was the same: C1 no, C2 yes, C3 no, `[demo] RESULT: FAIL`.

**Default demo now** (chosen after the results; see Summary): a build from a fresh clone of the pull-request branch gives, in 4 min 15 s with
3 CPUs, `[demo] RESULT: 8 of 8 walks without a fall`. The velocity errors are the same digits as above, and the solve times with 2
threads are 17.2, 20.2, 23.1 and 19.9 ms (`FWD`, `CFWD`, `ID`, `CID`). With `PUSH=1 THREADS=3` (9 min 46 s): 15.2, 17.8, 20.1 and
17.6 ms, and 6, 7, 4 and 3 of 12 pushes survived.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Zionshang__legged-wb-mpc.git
cd Zionshang__legged-wb-mpc
docker build -t legged-wb-mpc .
docker run --rm legged-wb-mpc                                   # solve times and two walks per formulation
docker run --rm -e PUSH=1 legged-wb-mpc                         # also 12 pushes per formulation
docker run --rm -e THREADS=8 legged-wb-mpc                      # solve times with 8 threads
docker run --rm legged-wb-mpc bash docker/run_dds.sh CFWD 0.5 10 3   # readme pipeline
mkdir out && chmod 777 out
docker run --rm -v "$PWD/out:/out" -e OUT=/out legged-wb-mpc bash docker/run_full.sh   # all cases and the three claims
```

## Limitations / notes

- No number of the paper was available, so this cannot be a success, whatever the claims do.
- Own choices, because the paper's protocol is unknown to us: commands, push sizes, directions and phases, metrics, latency.
  "Extreme impacts" in the paper may mean another disturbance.
- Shared host (i7-11700KF, load 8 to 9), 3 CPUs, 2 and 3 solver threads against 8 in the authors' configuration. Absolute times are
  only indicative; the order of the formulations may also depend on the number of threads.
- Not run: experiments on the robot, the rough terrain at the side of the scene, other gaits.
- Outputs of every quoted run are kept by us (`full/`, `dds/`, `dds_readme/`, `demo/`,
  `vertical/`, `slow/`, `smoke/`).

## Reviewer note (2026-12-24)

Recounted from the raw files with a separate script: velocity errors (0.1348, 0.1144, 0.1343, 0.1341 m/s; no falls), surviving pushes
(28, 69, 27, 21 of 108; with 10 ms latency 15, 26, 15, 13 of 36) and falls on the step (1, 0, 1, 2) agree with the log. The medians of the
solve times were read from the summary, not computed again. The missing build type is visible in the readme and the failed assertion in the
saved output. The missing `.topRows(6)` is on line 93 of the source; the run with the corrected line was not
repeated for this review; it was repeated later, for the pull request (step 5).
The criterion file is dated before the runs; its one amendment (2 threads) came before any result.
The result stays **partial**: no number of the paper was available, and the push test is our own, so its outcome does not contradict the paper.
