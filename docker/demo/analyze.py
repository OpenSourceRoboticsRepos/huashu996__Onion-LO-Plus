#!/usr/bin/env python3
"""Summarise an Onion-LO++ run: pose count, timing from the node log, start-to-end drift, optional evo APE."""
import argparse, re, subprocess, sys
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--traj', required=True)
ap.add_argument('--log', required=True)
ap.add_argument('--nscans', type=int, required=True)
ap.add_argument('--drift-max', type=float, default=0.5)
ap.add_argument('--gt', default=None)
ap.add_argument('--out', default='.')
ap.add_argument('--stamps', default=None)
a = ap.parse_args()

try:
    T = np.loadtxt(a.traj, ndmin=2)
except Exception:
    T = np.zeros((0, 8))
import os
if a.stamps and os.path.exists(a.stamps) and len(T):
    st = np.loadtxt(a.stamps, ndmin=1)
    if len(st) >= len(T) and np.ptp(T[:, 0]) < 1.0:
        T[:, 0] = st[:len(T)]
        np.savetxt(a.traj, T, fmt='%.9f')
        print("[demo] restored per-scan timestamps from the relay (node writes uninitialised stamps in the non-LIVOX path)")
log = open(a.log, errors='replace').read()
ansi = re.compile(r'\x1b\[[0-9;]*m')
log = ansi.sub('', log)
avg = re.findall(r'AVG_Processing time: ([0-9.]+) ms', log)
onion = re.findall(r'Onion time: ([0-9.]+) ms', log)
degen = log.count('[Degenerate Scene]')
factors = [float(x) for x in re.findall(r'onion.Onion_Factor---([0-9.eE+-]+)', log)]
crashed = bool(re.search(r'process has died|Segmentation fault|terminate called', log))

n = len(T)
print(f"[demo] poses written: {n} / {a.nscans} scans")
ok = n >= 0.95 * a.nscans and n > 10 and not crashed
if n:
    P = T[:, 1:4]
    finite = bool(np.all(np.isfinite(T)))
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    length = float(seg.sum())
    drift = float(np.linalg.norm(P[-1] - P[0]))
    span = float(np.max(np.linalg.norm(P - P[0], axis=1)))
    dur = T[-1, 0] - T[0, 0]
    print(f"[demo] duration {dur:.1f} s, path length {length:.2f} m, max distance from start {span:.2f} m")
    print(f"[demo] final position {np.round(P[-1], 3).tolist()}, start-to-end drift {drift:.3f} m "
          f"({100 * drift / max(length, 1e-9):.2f} % of path)")
    if avg:
        print(f"[demo] avg processing time per scan: {float(avg[-1]):.2f} ms (Onion segmentation {float(onion[-1]) if onion else float('nan'):.2f} ms)")
    if factors:
        print(f"[demo] Onion_Factor (adaptive resolution): min {min(factors):.3f} median {np.median(factors):.3f} max {max(factors):.3f}")
    print(f"[demo] scans flagged '[Degenerate Scene]': {degen}")
    ok = ok and finite and drift <= a.drift_max
    if not finite:
        print("[demo] non-finite poses!")
    if a.gt:
        r = subprocess.run(['evo_ape', 'tum', a.gt, a.traj, '-a', '--t_max_diff', '0.05',
                            '--save_results', f'{a.out}/ape.zip', '--no_warnings'],
                           capture_output=True, text=True)
        print(r.stdout[-1200:], r.stderr[-400:])
if crashed:
    print("[demo] node crashed (see node.log)")
print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
sys.exit(0 if ok else 1)
