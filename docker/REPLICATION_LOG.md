---
venue: RAL
year: 2025
repo: johanubbink__tuning_mpc
url: https://github.com/johanubbink/tuning_mpc
commit: f889b38
paper: "From Instantaneous to Predictive Control: A More Intuitive and Tunable MPC Formulation for Robot Manipulators"
languages: Python
ros: none
upstream_docker: ".devcontainer/Dockerfile no longer builds (tested 2027-01-01): CasADi main does not compile with SWIG 4.0.2, and fatrop main has no fatropy folder; with CasADi 3.6.6 and fatrop v0.0.4 it works"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.py, docker/demo/independent.py, docker/demo/paper_curves.json
base_image: ubuntu:22.04
gpu_required: "no"
data: none (simulation); reference curves from readme_figures/ and from the vector figures of the paper PDF
demo: "authors' paper_experiments.py unmodified (Figs 2a, 2b, 3, 4a, 5), Fig 4b with their controller, comparison with the published curves, and an independent numpy/quadprog MPC"
run_command: "docker build --build-arg JOBS=2 -f docker/Dockerfile.demo -t osrr/johanubbink__tuning_mpc:demo . && docker run --init --rm --cpus=2 --memory=6g osrr/johanubbink__tuning_mpc:demo"
result: partial
result_detail: "All 20 curves of Figs 2a, 2b, 3, 4a, 5 equal the README curves to < 0.0001 mm and all 24 of Figs 2-5 the paper PDF to <= 0.54 mm; independent MPC agrees within 0.05 mm; demo prints FAIL (6/8): mu = 1e-2 moves the Fig 4b curve by 32.7 mm (limit 30), and RMS e1 in Fig 5 does not fall steadily with N; robot experiments (Figs 6-11) not in the repository"
fixes: "fatrop pinned to v0.0.4 (3c09fcd) and CasADi to 3.6.6; fatrop built with MARCH_NATIVE=OFF; Matplotlib Agg; GIF writing skipped by default in the demo"
image_size: 1.34 GB
build_minutes: 8
work_minutes: 25
date: "2026-12-30"
---

## Summary

The repository holds the motivating example of the paper: closed-loop MPC of a planar 3-DOF robot with three objective functions (A, B and the proposed C). The authors' script runs unmodified once the solver is pinned to a version of its time, and it reproduces the published curves. An independent implementation gives the same trajectories.

The result is `partial` because the surface-following experiments on the real robot (Figs. 6-11) have no code or data in the repository. In addition, two of the eight criteria written before the first run fail. In both cases the curves are the authors' own; what fails is my numeric reading of the paper's sentence about them.

## Repository

- `paper_experiments.py`: Figs. 2a, 2b, 3, 4a, 5 (SVG) and 20 GIFs. Fig. 4b (sweep of mu) is not produced by any script.
- `decay_mpc/controllers/`: `vanilla_mpc_controller.py` (A, B), `decay_based_mpc.py` (C), `decay_based_mpc_2.py` (C written as B with structured weights; used by the script), and exploratory variants.
- `decay_mpc/utils/simulator.py`: Euler simulation at 100 Hz, optional actuator lag of 15 1/s.
- No file concerns the surface-following task, the laser sensor or the real robot.

## Steps

1. Wrote the criterion (C0-C8) before any build. Its thresholds were not changed.
2. Upstream Dockerfile: it clones CasADi and fatrop without a version. fatrop's main branch has no `fatropy` folder since the 2025-26 rewrite, so `cd fatrop/fatropy` must fail. This was seen by inspecting the clone. The Dockerfile was built later, see "Test of this branch": it stops already at CasADi.
3. `docker/Dockerfile.demo`: CasADi 3.6.6 and fatrop v0.0.4 (2024-09-18, five days before the last commit here), from source, about 8 min with `-j2`. The versions the authors used are not recorded.
4. Ran the unmodified script in full, GIFs included: 129 s, 5 SVG and 20 GIF. In four SVGs the path coordinates are identical to `readme_figures/`; in the fifth they differ by 1e-6 pt.
5. Ran the demo, which records the output of the authors' `perform_sim` and compares it with the README curves and with the curves read from the paper PDF.
6. Wrote `independent.py` (own kinematics, derivatives, condensing, Gauss-Newton SQP with quadprog) and compared all 20 runs.
7. Built a twin of each controller with `error_on_fail=True` to count solver failures, which the script silences.
8. Two additions after the first run, both without touching a threshold: extra information on Fig. 5, and the C-versus-B check moved from K = 2 to K = 2.7. With K = 2 both forms are bitwise equal, which did not show whether the check was real.

## Result

| Criterion | Observed | |
| --- | --- | --- |
| C0 curves equal README (<= 5 mm) | < 0.0001 mm on all 20 (paper PDF: <= 0.54 mm) | PASS |
| C1 Fig. 2a: faster with smaller mu | time to 37 %: 0.07, 0.12, 0.21, 0.31 s for mu = 1e-5..1e-2 | PASS |
| C2 Fig. 2b: only mu = 1e-5 unstable with lag | peak-to-peak on 3-5 s: 0.458 m, against 0.001, 0.005, 0.054 m | PASS |
| C3 Fig. 3: B depends on N | time to 37 %: 0.34 s (N=100), 0.46 (30), 1.35 (10), never (2) | PASS |
| C4 Fig. 4a: C does not | spread over N 0.23 mm; e(0.5 s)/e0 = 0.366 (paper 0.37); 14.5 mm from the ideal exponential | PASS |
| C5 Fig. 4b: insensitive for mu <= 1e-2 (<= 30 mm) | 2.6 mm (1e-4), **32.7 mm (1e-2)**, 51.2 mm (1e-1); curves equal the paper's to 0.07 mm | **FAIL** |
| C6 Fig. 5: RMS of e1 falls with N | **72.0, 71.5, 71.2, 72.7 mm** for N = 2, 10, 30, 100 | **FAIL** |
| C7 independent MPC | unconstrained: <= 0.0002 mm; constrained: <= 0.05 mm; C and structured B differ by 4e-16 | PASS |
| C8 solver failures (reported) | 0 of 501 solves in each of the 20 runs | - |

```
[demo] authors' curves reproduced (C0): True; not met: ['C5', 'C6']
[demo] RESULT: FAIL (6/8 criteria, 29 s)
```

**C5.** The paper says the dynamics "are not greatly affected" for mu <= 1e-2. The change is 11 % of the initial error, just over my 10 % limit.

**C6.** The paper says a longer horizon reduces the tracking errors. That holds for other measures, computed after the failure: the RMS of the full error (e1, e2) falls from 108.7 to 105.0, 100.7 and 99.9 mm for N = 2, 10, 30, 100, and the largest |e1| after 1 s is 47.5, 38.3, 19.5 and 26.3 mm. For e1 alone, the component plotted in Fig. 5, N = 100 is not better than N = 30.

**Limits of the horizon invariance** (own implementation, actuator lag on, N = 2, 10, 30, 60). The spread of e1 over N with K = 2 is 0.2 mm for mu = 1e-5, 3.2 mm for 1e-4, 28.5 mm for 1e-3 and 331 mm for 1e-2. N = 2 is the curve that departs; N = 10, 30 and 60 stay together. So the insensitivity to mu, shown in the paper at N = 40, does not extend to very short horizons. With mu = 1e-5, a larger gain keeps the invariance (0.4 mm for K = 5, 1.3 mm for K = 10), but the lag moves the curves away from the ideal exponential (34 and 59 mm).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/johanubbink__tuning_mpc.git
cd johanubbink__tuning_mpc
docker build --build-arg JOBS=2 -f docker/Dockerfile.demo -t osrr/johanubbink__tuning_mpc:demo .
docker run --init --rm --cpus=2 --memory=6g osrr/johanubbink__tuning_mpc:demo
```

The demo takes about 30 s and exits with code 1, because of C5 and C6. Options: `-e FULL=1` (all 20 independent runs, about 7 min), `-e STATUS=1` (solver failures), `-e GIFS=1` (animations), `-v <out>:/out -e OUT_DIR=/out` (keep the curves; the directory must be writable by uid 1000).

## Limitations / notes

- Not run: the surface-following experiments (Figs. 6-11: tracking, accelerations, RMSE and computation time per horizon). They need the real robot and code that is not published here.
- `decay_mpc/controllers/decay_based_mpc_2.py:80-81`: the velocity limit is also imposed at the final node, where it contains `ddq`. This creates an extra input there (310 variables instead of 307 for N = 30) with no cost and no bound, so the limit has no effect at that node. The independent version omits it and still agrees within 0.05 mm.
- `README.md` states N = 50 for objective A; `paper_experiments.py` and the paper use N = 40, and N = 40 gives the published curves.
- `additional_experiments.py:10` needs LaTeX, which neither Dockerfile installs: it stops with "latex could not be found". It is exploratory (penalty on the error acceleration) and saves no figure, so it was not pursued.
- The repository does not state versions of CasADi, fatrop or the Python packages (`requirements.txt`).
- The match with the README curves shows that the code is deterministic and is the code behind the figures; the independent implementation is the evidence that the controller is right.

## Reviewer note (2026-12-30)

- Recomputed from the saved curves with own code: all times to 37 %, spreads and RMS values above agree; the five SVG figures of the full script run have the same path coordinates as `readme_figures/` (largest difference 1e-6 pt).
- The demo's FAIL comes from two of our own thresholds, not from a difference with the paper: the curves of Figs. 4b and 5 are the published ones. "Not greatly affected" and "reducing tracking errors" have no number in the paper. The second holds for the error in both axes (108.7 to 99.9 mm) but not for e1, the error that Fig. 5 shows.
- Confirmed in the source that the final-node velocity constraint contains `ddq` (`decay_based_mpc_2.py:80-81`). The loss of invariance for N = 2 at larger mu was found by our own code only and was not recomputed in this review.

## Test of this branch (2027-01-01)

On a second computer, CPU only, `--cpus=2 --memory=8g`, 2 build jobs. The upstream repository is now called `johanubbink/Tuning-Model-Predictive-Control`; its `main` is still f889b38.

**The authors' `.devcontainer/Dockerfile`** (only `make -j` limited to `make -j2`, on a copy):

| CasADi | fatrop | Result |
| --- | --- | --- |
| `main` (06c3171) | not reached | stops in the CasADi step: `casadiPYTHON_wrap.cxx` does not compile (`'IteratorProtocol' is not a class template`) with the SWIG 4.0.2 of Ubuntu 22.04 |
| 3.6.6 | `main` (16a57a9) | stops in the fatrop step: `cd: can't cd to fatrop/fatropy` |
| 3.6.6 | v0.0.4 | builds |

In the third image, after the `postCreateCommand` of `devcontainer.json`, the unmodified `paper_experiments.py` ran in 99 s (NumPy 2.2.6, Matplotlib 3.10.9). It wrote 20 GIFs and 5 SVGs, and all path coordinates in the SVGs are the same text as in `readme_figures/`.

**Demo with `FULL=1` and `STATUS=1`**: the same values as in the table above, 0 solver failures, FAIL (6/8) because of C5 and C6. Times to 37 %, spreads and RMS values were computed a second time from the saved curves with a separate script and agree. The last lines of the demo now say which criteria concern the curves and which are our reading of the text. Criteria, limits and exit code are unchanged.

**Velocity limit at the final node** (`decay_based_mpc_2.py:80-81`). Without `sp.tf` in this constraint, the curves of Fig. 5 change by at most 0.000001 mm and the problem has 3 variables less (307 instead of 310 for N = 30). With a limit on `dq` alone at the final node, they change by at most 0.0023 mm.

**Short horizons and larger mu, with the authors' controller and simulator** (K = 2, actuator lag, no constraints). Spread of e1 over N, in mm:

| mu | N = 2, 10, 30, 60 | N = 10, 30, 60 |
| --- | --- | --- |
| 1e-5 | 0.23 | 0.05 |
| 1e-4 | 3.17 | 0.06 |
| 1e-3 | 28.5 | 1.01 |
| 1e-2 | 331 | 23.4 |

This confirms the values of our own implementation above. For mu = 1e-2, N = 10, 30 and 60 also differ by 23 mm.

**Objective A with N = 50**, as in the README text: for mu = 1e-2 the curves differ by up to 51 mm (perfect model) and 59 mm (actuator lag) from the README figures. With N = 40 they are equal.
