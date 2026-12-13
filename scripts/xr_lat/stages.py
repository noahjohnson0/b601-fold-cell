"""Per-stage latency from a quest_sim --record JSONL: every t(k)->t(k+1) gap, onset samples only,
p50/p95/max, and the worst samples with all their stages, so a spike is pinned to one stage.

    python scripts/xr_lat/stages.py <record.jsonl> [--all]
"""
import argparse
import json
from collections import defaultdict

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("rec")
ap.add_argument("--all", action="store_true", help="mid-motion samples too")
ap.add_argument("--worst", type=int, default=12)
a = ap.parse_args()
rows, recv = [], []
for line in open(a.rec):
    if '"latency"' in line:
        r = json.loads(line)["latency"]
        if a.all or r.get("onset"):
            rows.append(r)
    elif '"type": "frame"' in line:
        recv.append(json.loads(line)["recv_ns"])
S = ["t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7"]
gap = defaultdict(list)
for r in rows:
    for x, y in zip(S, S[1:]):
        if r.get(x) is not None and r.get(y) is not None:
            gap[f"{x}>{y}"].append((r[y] - r[x]) / 1e6)
    for k, v in r["ms"].items():
        if v is not None:
            gap[k].append(v)
print(f"{len(rows)} samples ({'all' if a.all else 'onset'})")
for k, v in gap.items():
    v = np.array(v)
    print(f"{k:20s} p50 {np.median(v):7.1f}  p95 {np.percentile(v, 95):7.1f}  p99 {np.percentile(v, 99):7.1f}  max {v.max():7.1f} ms")
recv = np.diff(np.array(recv)) / 1e6
print(f"frame inter-arrival: p50 {np.median(recv):.1f} p95 {np.percentile(recv, 95):.1f} p99 {np.percentile(recv, 99):.1f} "
      f"max {recv.max():.0f} ms; gaps > 50 ms: {(recv > 50).sum()}")
key = "hand_to_photon"
order = sorted((r for r in rows if r["ms"].get(key) is not None), key=lambda r: -r["ms"][key])
print(f"worst {key}:")
for r in order[:a.worst]:
    st = "  ".join(f"{x}>{y} {(r[y] - r[x]) / 1e6:6.1f}" for x, y in zip(S, S[1:]) if r.get(x) and r.get(y))
    print(f"  seq {r['seq']} {r['arm']}  {r['ms'][key]:6.1f}:  {st}")
