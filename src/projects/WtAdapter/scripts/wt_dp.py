#!/usr/bin/env python3
"""Total pressure drop and field distribution of a WtAdapter case, either flow direction.
usage: wt_dp.py <case dir> [fwd|rev] [last N iterations to average]"""
import glob, math, os, sys

RHO = 1.2
case, direction = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "fwd")
navg = int(sys.argv[3]) if len(sys.argv) > 3 else 100


def series(fo):
    files = sorted(glob.glob(os.path.join(case, "postProcessing", fo, "*", "surfaceFieldValue.dat")),
                   key=lambda p: float(p.split(os.sep)[-2]))
    rows = {}
    for f in files:
        for line in open(f):
            if line.startswith("#") or not line.strip():
                continue
            v = [float(x) for x in line.split()]
            rows[v[0]] = v[1:]
    return [rows[t] for t in sorted(rows)]


def avg(fo, col):
    s = series(fo)[-navg:]
    return sum(r[col] for r in s) / len(s)


def drift(fo, col):
    s = series(fo)
    a = sum(r[col] for r in s[-navg:]) / navg
    b = sum(r[col] for r in s[-2 * navg:-navg]) / navg
    return a - b


fields = [f"outlet_{i:02d}" for i in range(1, 20)]
phi = [avg(f"flow_{f}", 0) for f in fields]
pt = [avg(f"totalPressure_{f}", 0) + 0.5 * avg(f"totalPressure_{f}", 1) for f in fields]
pt_face = sum(w * p for w, p in zip(phi, pt)) / sum(phi)
pt_spigot = avg("totalPressure_inlet", 0) + 0.5 * avg("totalPressure_inlet", 1)
dp = RHO * (pt_spigot - pt_face) if direction == "fwd" else RHO * (pt_face - pt_spigot)
dp_drift = RHO * abs(drift("totalPressure_inlet", 0))

q = [abs(x) for x in phi]
m = sum(q) / len(q)
cv = math.sqrt(sum((x - m) ** 2 for x in q) / len(q)) / m
gamma = 1 - sum(abs(x / m - 1) for x in q) / (2 * len(q))
qin = abs(avg("flow_inlet", 0))
print(f"{os.path.basename(case.rstrip('/'))};{direction};Q={qin*3600:.1f} m3/h;dp={dp:.2f} Pa;"
      f"CV={100*cv:.1f} %;gamma={gamma:.3f};min={100*min(q)/sum(q):.2f} %;max={100*max(q)/sum(q):.2f} %;"
      f"drift_p={dp_drift:.3f} Pa")
print("shares;" + ";".join(f"{100*x/sum(q):.3f}" for x in q))
