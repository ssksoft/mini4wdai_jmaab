"""Step 3: explain a crash by re-simulation.  For each hypothesis (hidden change), the simulation of the team's design gives
how often the car goes off, and where / in which lap.  A crash is explained by the hypothesis that reproduces it best:
P(h | crash at this place and lap) ~ P(crash at this place and lap | h), from the other runs (leave this run out)."""
import os, sys, glob
import numpy as np
from collections import Counter, defaultdict
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import u7_explain as X

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
runs = []
for d in sorted(glob.glob(os.path.join(OUTD, "accc", "*"))):
    res, a = X.load(d)
    if res["change"].startswith("コース"):
        continue                                   # a known change (the team sees the course): not hidden
    sig = None
    if not res["ok"]:
        kind, k, t0 = X.where(a)
        w = slice(max(0, k - 5), k + 40)
        roll, pitch = np.abs(a["gx_dps"][w]).max(), np.abs(a["gy_dps"][w]).max()
        sig = (kind, "1周目" if len(res["laps"]) <= 1 else "2周目以降", "横転" if roll > pitch else "前後に回転")
    runs.append((d, res["change"], res["j"], res["ok"], sig))
H = list(dict.fromkeys(r[1] for r in runs))
print("仮説ごとのシミュレーション: 落ちる割合と、落ち方（場所 / 周 / 回り方）")
for h in H:
    v = [r for r in runs if r[1] == h]
    print("  %-24s %2d/%d  %s" % (h, sum(not r[3] for r in v), len(v), dict(Counter(r[4] for r in v if r[4]))))
right, conf, post_true = 0, defaultdict(Counter), []
for i, r in enumerate(runs):
    if r[3]:
        continue
    L = {}
    for h in H:
        v = [q for q in runs if q[1] == h and q[0] != r[0]]
        same = sum(1 for q in v if q[4] == r[4])
        L[h] = (same + 0.2) / (len(v) + 1.0)
    z = sum(L.values())
    P = {h: L[h] / z for h in H}
    g = max(P, key=P.get)
    conf[r[1]][g] += 1
    post_true.append((r[1], r[4], P[r[1]], g, P[g]))
print("\n推定（行: 本当、列: 再現が一番うまい仮説）")
print("  %-24s " % "" + " ".join("%6s" % h[:4] for h in H))
for h in H:
    print("  %-24s " % h + " ".join("%6d" % conf[h][g] for g in H))
n = sum(sum(c.values()) for c in conf.values())
print("  正解率 %d/%d" % (sum(conf[h][h] for h in H), n))
print("\n事故ごと: 落ち方、本当の原因の確からしさ、一番の仮説とその確からしさ")
for t, s, pt, g, pg in post_true:
    print("  %-22s %-34s 本当 %3.0f%%  推定 %s %3.0f%%" % (t, " / ".join(s), 100 * pt, g, 100 * pg))
