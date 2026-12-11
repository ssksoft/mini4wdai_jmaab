import csv, numpy as np, collections, json, glob, os
S = os.path.dirname(os.path.abspath(__file__))
P = list(csv.DictReader(open(os.path.join(S, "results", "passes.csv"))))
for p in P:
    for k in p:
        if k not in ("run", "crash") and p[k] != "": p[k] = float(p[k])
    p["crash"] = p["crash"] == "True"
# crash = last pass of a run that did not finish
last = {}
for p in P: last[p["run"]] = p
ok_run = {os.path.basename(d): json.load(open(d + "/res.json"))["ok"] for d in glob.glob(S + "/runs/u2/*")}
for r, p in last.items():
    if not ok_run[r]: p["crash"] = True
C = [p for p in P if p["crash"]]; O = [p for p in P if not p["crash"]]
print(len(P), "passes", len(C), "crash")
print("ok passes with tilt > 60:", [(p["run"], round(p["v"], 2), round(p["tilt"])) for p in O if p["tilt"] > 60])
bins = [(2.0, 2.6), (2.6, 2.8), (2.8, 2.9), (2.9, 3.0), (3.0, 3.1), (3.1, 3.2), (3.2, 3.4), (3.4, 4.5)]
print("entry v  ok crash | ok median: tilt  air  |gx|  azmin  || crash pass, IMU up to 0.15 s before 45 deg: |gx| azmin")
for lo, hi in bins:
    o = [p for p in O if lo <= p["v"] < hi]; c = [p for p in C if lo <= p["v"] < hi]
    m = lambda L, k: np.median([p[k] for p in L if p.get(k, "") != ""]) if [p for p in L if p.get(k, "") != ""] else float("nan")
    print("%.1f-%.1f %3d %3d | %5.1f %5.3f %5.0f %6.2f || %5.0f %6.2f" % (lo, hi, len(o), len(c), m(o, "tilt"), m(o, "air"), m(o, "gx"), m(o, "azmin"), m(c, "pre_gx"), m(c, "pre_azmin")))
print("\nper car (scenario): fastest safe pass / slowest crash pass entry v, and azmin of safe passes near the limit")
for j in range(10):
    o = [p for p in O if p["j"] == j]; c = [p for p in C if p["j"] == j]
    vs = max(p["v"] for p in o) if o else float("nan"); vc = min(p["v"] for p in c) if c else float("nan")
    top = sorted(o, key=lambda p: -p["v"])[:3]
    print("car %d  safe max %.2f  crash min %.2f  | top safe passes (v, tilt, azmin, gx): %s" % (j, vs, vc,
          "  ".join("%.2f/%.0f/%.1f/%.0f" % (p["v"], p["tilt"], p["azmin"], p["gx"]) for p in top)))
rk = lambda a: np.argsort(np.argsort(a))
spearmanr = lambda a, b: (np.corrcoef(rk(a), rk(b))[0, 1],)
print("\nsafe passes: rank correlation with tilt  azmin %.2f  gx %.2f  air %.2f  imu_air %.2f  v %.2f" % tuple(
    spearmanr([p[k] for p in O], [p["tilt"] for p in O])[0] for k in ("azmin", "gx", "air", "imu_air", "v")))
for th in (-3, -4, -5):
    print("warning azmin < %d g: share of safe passes per bin:" % th, "  ".join("%.1f-%.1f %3.0f%%" % (lo, hi, 100 * np.mean([p["azmin"] < th for p in O if lo <= p["v"] < hi])) for lo, hi in bins[:6]))
print("\nper car: slowest pass with warning (azmin<-4) vs slowest crash")
for j in range(10):
    w = [p["v"] for p in O if p["j"] == j and p["azmin"] < -4]; c = [p["v"] for p in C if p["j"] == j]
    print(" car %d  first warning %.2f  first crash %.2f" % (j, min(w) if w else float("nan"), min(c)))
