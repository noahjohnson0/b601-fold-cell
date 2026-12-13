"""Hand motion and latency rows around one frame seq in a quest_sim record: did the hand move while
the arm 'did not'? Prints hand displacement from the first frame, trigger, and each latency row.

    python scripts/xr_lat/around.py <record.jsonl> --seq 48944 --side left --span 80
"""
import argparse
import json

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("rec")
ap.add_argument("--seq", type=int, required=True)
ap.add_argument("--side", default="left")
ap.add_argument("--span", type=int, default=80)
a = ap.parse_args()
lo, hi = a.seq - a.span, a.seq + a.span // 2
fr, lat = {}, {}
for line in open(a.rec):
    if '"type": "frame"' in line:
        r = json.loads(line)
        s = r["msg"]["seq"]
        if lo <= s <= hi:
            h = r["msg"]["hands"][a.side]
            fr[s] = (r["recv_ns"], np.array(h["p"]), h["trigger"], h["squeeze"], h["b"], h["a"], h.get("stick_press"))
    elif '"latency"' in line:
        r = json.loads(line)["latency"]
        if lo <= r["seq"] <= hi:
            lat[r["seq"]] = r
p0 = fr[min(fr)][1]
t0 = fr[min(fr)][0]
for s in sorted(fr):
    ns, p, trg, sq, b, aa, sp = fr[s]
    L = lat.get(s)
    ls = "" if L is None else f"  lat {L['arm']} onset={L['onset']} cmd>mot {L['ms']['command_to_motion']:.0f}"
    print(f"{s} t {(ns - t0) / 1e6:7.1f}  d {1e3 * np.linalg.norm(p - p0):6.1f} mm  trig {trg:.2f} sq {sq:.2f} b {b} a {aa}{ls}")
