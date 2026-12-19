---
venue: IROS
year: 2026
repo: robotic-manipulators__DR-CBF
url: https://github.com/robotic-manipulators/DR-CBF
commit: b3fcc99
paper: Distributionally Robust Safe Control of Robotic Manipulators in Dynamic Environments
languages: Python (project website in HTML/JS)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.py
base_image: python:3.13-slim
gpu_required: "no"
data: none (simulation; UR3 URDF bundled)
demo: "paired PyBullet trials (same seed) of nominal CBF and DR-CBF with the authors' run_experiment(); prints success/collision/stuck rates next to Table I and [demo] RESULT: PASS|FAIL"
run_command: "docker build -t osrr/robotic-manipulators__dr-cbf:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_TRIALS=100 -e DEMO_SIGMAS=0.05,0.1 osrr/robotic-manipulators__dr-cbf:demo (and DEMO_TRIALS=50 DEMO_SIGMAS=0.01)"
result: success
result_detail: "Table I reproduced with the authors' code, success/collision/stuck: sigma 0.05 (100 paired trials) nominal 0.66/0.34/0 vs paper 0.699/0.301/0, DR-CBF 0.98/0.02/0 vs 0.979/0.210(typo)/0; sigma 0.1 (100) nominal 0.52/0.48/0 vs 0.483/0.517/0, DR-CBF 0.81/0.10/0.09 vs 0.828/0.090/0.082; sigma 0.01 (50) nominal 0.84/0.16 vs 0.868/0.131, DR-CBF 0.98/0.02 vs 0.968/0.032; RESULT PASS in both runs"
fixes: "PyBullet 3.2.7 built from sdist for Python 3.13 (no cp313 wheel) without build isolation so NumPy support is compiled in (otherwise getCameraImage returns tuples and camera.py fails: 'tuple' object has no attribute 'ndim'); GCC 14 incompatible-pointer-types error demoted; working directory src/src for the relative ../../UR3 URDF path; headless runner instead of the GUI / never-ending multiple-trial scripts; real-time sleep skipped; fixed paired seeds; 3 worker processes"
image_size: 1.09 GB
build_minutes: 4
work_minutes: 120
date: "2026-12-19"
---

## Summary

The repository is both the project website (`index.html`, `static/`, hence the JavaScript in the
language statistics) and the real code: `src/` holds a PyBullet simulation of a UR3 arm reaching a
target among seven randomly moving spheres seen by a noisy simulated camera and tracked by Kalman
filters, with a nominal CBF and a distributionally robust CBF (DR-CBF) safety filter. The image
builds PyBullet 3.2.7 / NumPy 2.1.3 / SciPy 1.15.3 on Python 3.13 (the versions the README names)
and runs a headless runner that calls the authors' `run_experiment()` for paired trials of both
methods. Table I (success, collision and stuck rates at sigma = 0.01, 0.05, 0.1) was reproduced
within sampling error at all three noise levels, with 100 (sigma 0.05, 0.1) or 50 (sigma 0.01)
trials per method instead of the paper's 1000.

## Repository

- `src/DR_CBF_multiple_trials.py`, `src/nominal_CBF_multiple_trials.py`: 100 trials at
  sigma = 0.05 (lines 15, 19) in `p.DIRECT`; time-based seeds (line 32); after printing the summary
  they loop forever on `while p.isConnected()` (line 71), so they never end in DIRECT mode.
- `src/*_single_trial.py`: one trial in the PyBullet GUI with a live Matplotlib plot.
- `src/src/simulation.py`: scene and `run_experiment()`; loads `../../UR3/urdf/UR3.urdf` relative to
  the working directory (line 17); `time.sleep(dt)` per step (line 226); nominal safety radius
  R + 0.05 (line 208), DR radius R + 0.05 + 1.2 sqrt(trace P_pos) (line 206, `UNCERTAINTY_SCALE`
  config.py line 26); stuck = 1000 steps (config.py line 20).
- `src/src/robot_utils.py`: the CBF QP solved with SciPy SLSQP (line 48), constraints on four links.
- `pdfs/full-paper.pdf`: the paper (Table I is the only quantitative result).

## Steps

1. Triage: the JavaScript belongs to the Nerfies-based project page; `src/` has 730 lines of
   Python with a runnable simulation, no networks, no licensed solver (SLSQP from SciPy). Paper
   text extracted with `pdftotext` from the bundled PDF. Target: Table I ("Statistical Results of
   1000 Trials"). Note: Table I prints DR-CBF at sigma 0.05 as success 0.979 and collision 0.210,
   which sum to more than 1; 0.021 is presumably meant.
2. Pass criterion, written before the first measured run: at every noise level run, DR-CBF
   collision rate < nominal-CBF collision rate, and each method's success rate within 0.10
   absolute of Table I. Not changed afterwards.
3. Dockerfile on `python:3.13-slim`. PyPI has no CPython 3.13 wheel for pybullet 3.2.7, so the
   sdist is built; its `setup.py` compiles with `2 * cpu_count()` threads, patched (in the
   downloaded copy) to 3 jobs; `MAKEFLAGS=-j3`. Containers run with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void`.
4. First smoke run failed in `camera.py` line 21: `AttributeError: 'tuple' object has no attribute
   'ndim'` — pybullet built in an isolated build environment without NumPy, so `getCameraImage`
   returned tuples. Fix: install NumPy first and `pip install --no-build-isolation`. That build then
   failed under GCC 14: `pybullet.c:10260: error: passing argument 1 of 'PyArray_DATA' from
   incompatible pointer type`; fixed with `CFLAGS=-Wno-error=incompatible-pointer-types`.
5. Runner `docker/run_demo.py`: a pool of 3 worker processes, each with its own `p.DIRECT` client,
   calls `run_experiment(step_size=0.005, vision_noise=sigma, use_dr=..., enable_brown_spheres=False)`
   exactly as the authors' multiple-trial scripts do. Each trial uses seed `1000*trial + 1000*sigma`
   for both methods (paired). The authors' `time.sleep(dt)` is replaced by a no-op inside the
   simulation module (the physics is stepped explicitly with `p.stepSimulation()`, so this only
   changes wall time). Working directory `src/src` so the relative URDF path resolves. Smoke run
   with 2 trials: about 11-14 s per trial on one core.
6. Run 1: 100 paired trials at sigma 0.05 and 0.1 (400 trials, 33 min), with the per-trial CSV
   (401 lines incl. header) kept next to the run logs.
7. Run 2: 50 paired trials at sigma 0.01 (100 trials, 6.6 min), per-trial CSV of 101 lines.

## Result

Run 1 (from the run logs):

```
[demo] sigma   method       n   success  collision  stuck   | paper: success  collision  stuck
[demo] 0.05   nominal-CBF  100 0.660    0.340      0.000   | 0.699    0.301      0.000
[demo] 0.05   DR-CBF       100 0.980    0.020      0.000   | 0.979    0.210      0.000
[demo] 0.1    nominal-CBF  100 0.520    0.480      0.000   | 0.483    0.517      0.000
[demo] 0.1    DR-CBF       100 0.810    0.100      0.090   | 0.828    0.090      0.082
[demo] per-trial results: /out/trials.csv  (1988 s total)
[demo] RESULT: PASS (criterion: DR-CBF collision rate < nominal at every sigma, success rates within 0.1 of Table I)
```

Run 2 (from the run logs):

```
[demo] 0.01   nominal-CBF  50  0.840    0.160      0.000   | 0.868    0.131      0.000
[demo] 0.01   DR-CBF       50  0.980    0.020      0.000   | 0.968    0.032      0.000
[demo] RESULT: PASS (...)
```

| sigma | method | ours: success / collision / stuck | paper Table I | n (ours / paper) |
| --- | --- | --- | --- | --- |
| 0.01 | nominal-CBF | 0.84 / 0.16 / 0 | 0.868 / 0.131 / 0 | 50 / 1000 |
| 0.01 | DR-CBF | 0.98 / 0.02 / 0 | 0.968 / 0.032 / 0 | 50 / 1000 |
| 0.05 | nominal-CBF | 0.66 / 0.34 / 0 | 0.699 / 0.301 / 0 | 100 / 1000 |
| 0.05 | DR-CBF | 0.98 / 0.02 / 0 | 0.979 / 0.210 (sic) / 0 | 100 / 1000 |
| 0.1 | nominal-CBF | 0.52 / 0.48 / 0 | 0.483 / 0.517 / 0 | 100 / 1000 |
| 0.1 | DR-CBF | 0.81 / 0.10 / 0.09 | 0.828 / 0.090 / 0.082 | 100 / 1000 |

Every difference is within about one binomial standard error (±0.05 at n = 100, p ≈ 0.5). The
stuck (timeout) rate appears only for DR-CBF at sigma 0.1, as in the paper.

Paired outcomes (nominal, DR) from the CSVs: sigma 0.01: (success, success) 42, (collision,
success) 7, (collision, collision) 1; sigma 0.05: (success, success) 66, (collision, success) 32,
(collision, collision) 2; sigma 0.1: (success, success) 42, (collision, success) 39, (collision,
collision) 6, (collision, timeout) 3, (success, timeout) 6, (success, collision) 4. Mean wall time
per trial (no sleep, one core): nominal 10.8 s, DR-CBF 13.9 s at sigma 0.05; 11.0 s and 23.6 s at
sigma 0.1.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robotic-manipulators__DR-CBF.git
cd robotic-manipulators__DR-CBF
docker build -t osrr/robotic-manipulators__dr-cbf:demo .
# default: 30 paired trials at sigma 0.05 and 0.1 (about 10 min on 3 cores)
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/robotic-manipulators__dr-cbf:demo
# as logged (CSV kept in <out>, which must be writable by uid 1000)
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_TRIALS=100 -e DEMO_SIGMAS=0.05,0.1 \
    -e DEMO_OUT=/out -v <out>:/out osrr/robotic-manipulators__dr-cbf:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_TRIALS=50 -e DEMO_SIGMAS=0.01 \
    -e DEMO_OUT=/out -v <out>:/out osrr/robotic-manipulators__dr-cbf:demo
```

Options: `DEMO_WORKERS` (default 3), `DEMO_REALTIME=1` keeps the authors' per-step sleep.

## Limitations / notes

- 100 (sigma 0.05, 0.1) and 50 (sigma 0.01) trials per method instead of 1000; the agreement is
  within sampling error, not exact.
- Seeds are fixed and paired (same obstacle random walk and camera noise sequence start for both
  methods); the authors use time-based seeds, so their exact trials cannot be repeated.
- The released code implements DR-CBF as a covariance-inflated safety radius
  (R + 0.05 + 1.2 sqrt(trace P_pos), `simulation.py` line 206) in a QP solved with SLSQP, not the
  CVaR/Wasserstein SOCP of the paper's Eq. (16) / Remark 1; the numbers above are those of the
  released code. Whether the paper's Table I came from this code or from the SOCP is not stated;
  that they match this closely suggests the former (not confirmed).
- The single-trial GUI scripts (PyBullet GUI + interactive Matplotlib) were not run; the authors'
  multiple-trial scripts were not run as-is because they never terminate (`while p.isConnected()`)
  and need the working directory two levels below the repo root.
- Skipping `time.sleep(dt)` changes only wall time: the simulation advances by `p.stepSimulation()`.
- The Table I DR-CBF collision rate at sigma 0.05 (0.210) is inconsistent with its success rate
  (0.979); our 0.02 supports 0.021.
- CPU only; no GPU used or needed.

## Reviewer note (2026-12-19)
**Evidence checked:** the run logs of both measured runs print `[demo] RESULT: PASS`. The 2-trial smoke run made with the same criterion before the measured runs printed FAIL because of n=2; the criterion was not changed. All 12 Table I rates are within about one binomial standard error of the paper.

**Result kept as success, with one caveat stated prominently.** The released code implements DR-CBF as a covariance-inflated safety radius (`r_safe = obs_radius + 0.05 + unc`, simulation.py:206, with `unc = 1.2 * sqrt(trace(P_pos))` at lines 189-190) solved with SLSQP. The CVaR/Wasserstein SOCP of the paper's Eq. 16 is not in the repository (no CVaR, Wasserstein or SOCP code under src/). Since the released code reproduces the paper's Table I, the paper's numbers presumably come from this implementation. The PR raises the mismatch politely as a question, together with the Table I typo (0.979 success + 0.210 collision).
