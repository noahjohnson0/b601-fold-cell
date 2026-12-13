"""command_to_motion of onset samples binned by how far the command sat from the arm at issue
(in detector thresholds), from loop_bench.py --out.

    python scripts/xr_lat/bins.py <loop_bench.json>
"""
import json
import sys

import numpy as np

r = json.load(open(sys.argv[1]))["onset_rows"]
e = np.array([o["err_lsb3"] for o in r])
ms = np.array([np.nan if o["motion"] is None else o["motion"] for o in r])
for lo, hi in [(1, 1.5), (1.5, 2), (2, 3), (3, 5), (5, 10), (10, 1e9)]:
    k = (e > lo) & (e <= hi)
    v = ms[k]
    seen = v[~np.isnan(v)]
    if k.sum():
        print(f"err {lo:>4}-{hi:<5} thr: n {k.sum():4d}  timed out {np.isnan(v).sum():3d}  "
              f"p50 {np.median(seen) if len(seen) else float('nan'):6.1f}  p95 {np.percentile(seen, 95) if len(seen) else float('nan'):6.1f} ms")

st = np.array([o.get("step_deg", np.nan) for o in r])
print("by the step asked for (largest joint, from the held command):")
for lo, hi in [(0, 0.1), (0.1, 0.2), (0.2, 0.4), (0.4, 1), (1, 1e9)]:
    k = (st > lo) & (st <= hi)
    v = ms[k]
    seen = v[~np.isnan(v)]
    if k.sum():
        print(f"step {lo:>4}-{hi:<5} deg: n {k.sum():4d}  timed out {np.isnan(v).sum():3d}  "
              f"p50 {np.median(seen) if len(seen) else float('nan'):6.1f}  p95 {np.percentile(seen, 95) if len(seen) else float('nan'):6.1f} ms")
