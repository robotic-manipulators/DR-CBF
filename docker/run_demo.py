"""Headless DR-CBF demo: paired trials of nominal CBF and DR-CBF (Table I of the paper).

For every vision-noise level in DEMO_SIGMAS, runs DEMO_TRIALS trials of each method with the
authors' run_experiment() (same seed for both methods in a trial), writes a per-trial CSV and
prints success / collision / stuck (timeout) rates next to the paper's Table I.
Trials run in DEMO_WORKERS processes (default 3), each with its own p.DIRECT client.

PASS criterion (fixed before the first run): at every noise level, DR-CBF has a lower
collision rate than the nominal CBF, and every success rate is within 0.10 of Table I.
"""
import csv
import multiprocessing
import os
import sys
import tempfile
import time

import numpy as np
import pybullet as p

from src import simulation
from src.simulation import run_experiment

# Table I of the paper (1000 trials each): (success, collision, stuck)
PAPER = {
    (0.01, False): (0.868, 0.131, 0.0),
    (0.01, True): (0.968, 0.032, 0.0),
    (0.05, False): (0.699, 0.301, 0.0),
    (0.05, True): (0.979, 0.210, 0.0),  # as printed; 0.979 + 0.210 > 1, presumably 0.021
    (0.1, False): (0.483, 0.517, 0.0),
    (0.1, True): (0.828, 0.090, 0.082),
}
STEP_SIZE = 0.005  # obstacle random-walk step, as in the authors' multiple-trial scripts
TOLERANCE = 0.10


class _NoSleep:
    """Stand-in for the time module inside simulation.py: skip the real-time sleep."""

    @staticmethod
    def sleep(_seconds):
        return None


def _init_worker(realtime):
    if not realtime:
        simulation.time = _NoSleep  # physics is stepped explicitly; sleeping changes nothing
    p.connect(p.DIRECT)


def _run_trial(task):
    sigma, trial, seed, use_dr = task
    np.random.seed(seed)
    ts = time.time()
    result = run_experiment(step_size=STEP_SIZE, vision_noise=sigma, use_dr=use_dr,
                            enable_brown_spheres=False, plot_objects=None)
    return sigma, trial, seed, use_dr, result, time.time() - ts


def main():
    trials = int(os.environ.get("DEMO_TRIALS", "30"))
    sigmas = [float(s) for s in os.environ.get("DEMO_SIGMAS", "0.05,0.1").split(",")]
    workers = int(os.environ.get("DEMO_WORKERS", "3"))
    realtime = os.environ.get("DEMO_REALTIME", "0") == "1"
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="drcbf_")
    os.makedirs(out_dir, exist_ok=True)

    # same seed for both methods in a trial (paired comparison)
    tasks = [(sigma, trial, 1000 * trial + int(round(sigma * 1000)), use_dr)
             for sigma in sigmas for trial in range(1, trials + 1) for use_dr in (False, True)]
    print(f"[demo] {len(tasks)} trials: sigmas={sigmas}, {trials} per method, {workers} workers",
          flush=True)
    csv_path = os.path.join(out_dir, "trials.csv")
    rows = []
    t0 = time.time()
    with open(csv_path, "w", newline="", encoding="utf-8") as f, \
            multiprocessing.Pool(workers, initializer=_init_worker, initargs=(realtime,)) as pool:
        writer = csv.writer(f)
        writer.writerow(["sigma", "method", "trial", "seed", "result", "seconds"])
        for sigma, trial, seed, use_dr, result, dt in pool.imap_unordered(_run_trial, tasks):
            method = "DR-CBF" if use_dr else "nominal-CBF"
            writer.writerow([sigma, method, trial, seed, result, f"{dt:.2f}"])
            f.flush()
            rows.append((sigma, use_dr, result))
            print(f"[demo] sigma={sigma} trial {trial}/{trials} {method}: {result} ({dt:.1f} s)",
                  flush=True)

    print("\n[demo] sigma   method       n   success  collision  stuck   | paper: success  collision  stuck")
    ok = True
    for sigma in sigmas:
        rates = {}
        for use_dr in (False, True):
            res = [r for s, d, r in rows if s == sigma and d == use_dr]
            n = len(res)
            rate = tuple(res.count(k) / n for k in ("success", "collision", "timeout"))
            rates[use_dr] = rate
            paper = PAPER.get((round(sigma, 3), use_dr))
            method = "DR-CBF" if use_dr else "nominal-CBF"
            ptxt = "   -" if paper is None else f"{paper[0]:.3f}    {paper[1]:.3f}      {paper[2]:.3f}"
            print(f"[demo] {sigma:<6} {method:<12} {n:<3} {rate[0]:.3f}    {rate[1]:.3f}      "
                  f"{rate[2]:.3f}   | {ptxt}")
            if paper is not None and abs(rate[0] - paper[0]) > TOLERANCE:
                ok = False
        if not rates[True][1] < rates[False][1]:
            ok = False
    print(f"[demo] per-trial results: {csv_path}  ({time.time() - t0:.0f} s total)")
    verdict = "PASS" if ok else "FAIL"
    print(f"[demo] RESULT: {verdict} (criterion: DR-CBF collision rate < nominal at every sigma, "
          f"success rates within {TOLERANCE} of Table I)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
