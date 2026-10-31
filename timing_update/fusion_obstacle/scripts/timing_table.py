#!/usr/bin/env python3
"""جدول زمان هر مرحله از لاگ fusion:  python3 timing_table.py fusion.log"""
import re, sys, statistics as st
pat = re.compile(r"\[TIMING\] tf=([\d.]+) pre\(voxel\+crop\)=([\d.]+) seg=([\d.]+) "
                 r"post\(confirm\+publish\)=([\d.]+) detect=([\d.]+) total=([\d.]+) ms")
names = ["tf (transform 3 sensors)", "pre (voxel+crop+passthrough+publish fused)",
         "seg (ground segmentation)", "post (depth confirm+publish clouds)",
         "detect (cluster+OBB+tracker+markers)", "total (cycle)"]
rows = [tuple(map(float, m.groups())) for m in map(pat.search, open(sys.argv[1], errors="ignore")) if m]
if not rows: sys.exit("no [TIMING] lines found")
def p95(v): v = sorted(v); return v[min(len(v) - 1, int(0.95 * len(v)))]
print(f"frames: {len(rows)}\n{'stage':46s} {'mean':>7s} {'median':>7s} {'p95':>7s} {'max':>7s}  [ms]")
out = ["stage,mean_ms,median_ms,p95_ms,max_ms"]
for i, n in enumerate(names):
    v = [r[i] for r in rows]
    print(f"{n:46s} {st.mean(v):7.2f} {st.median(v):7.2f} {p95(v):7.2f} {max(v):7.2f}")
    out.append(f"{n},{st.mean(v):.3f},{st.median(v):.3f},{p95(v):.3f},{max(v):.3f}")
open(sys.argv[1] + ".stages.csv", "w").write("\n".join(out) + "\n")
