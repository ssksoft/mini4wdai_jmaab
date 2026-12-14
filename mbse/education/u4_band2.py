"""Prediction bands, second try: real metric = ramp to ramp two laps (analyze_run.py, median per run); the band adds
  model gap        real / simulation - 1, mean and spread from the OTHER runs with speed control (leave this run out)
  measurement      spread of the ramp-to-ramp times inside one run (pooled over runs)
to the spread of the simulation over the uncertainty set.  Bands: plain (as before), + measurement, + measurement + gap."""
import os, sys, json, random, statistics as st
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import u4_band as B
sys.path.insert(0, os.path.join(B.REPO, "optimize_running"))
import analyze_run as AR

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)


def q(x, p):
    return float(np.quantile(np.asarray(x), p))


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    R = B.real_runs()
    for r in R:
        path = os.path.join(B.RUNS, r["name"])
        r["two"] = AR.analyze(path)["two_laps_s"]
        r["real"] = st.median(r["two"]) if r["two"] else None
    cache = os.path.join(RES, "band2_sim.json")
    if os.path.exists(cache):
        S = json.load(open(cache))
    else:
        with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
            J = [(r["ctl"], r["P"], car, r["rest"] - 0.14 + dv, ms, mt, dz, sd) for r in R for car, dv, ms, mt, dz, sd in B.scen(B.N, 3)]
            O = list(ex.map(B.sim, J, chunksize=2))
        S = [[l[1] + l[2] for l, ok in O[i * B.N:(i + 1) * B.N] if len(l) >= 3] for i in range(len(R))]
        json.dump(S, open(cache, "w"))
    # measurement error: spread of ramp-to-ramp times around the run's median
    dev = [x - r["real"] for r in R if r["two"] and len(r["two"]) >= 2 for x in r["two"]]
    meas = float(np.std(dev)) / np.sqrt(np.mean([len(r["two"]) for r in R if r["two"] and len(r["two"]) >= 2]))   # of the median
    print("実測の 2 周（登り口から登り口）の 1 回ごとのばらつき %.3f s → 中央値の誤差 約 %.3f s" % (np.std(dev), meas))
    fb = [i for i, r in enumerate(R) if r["ctl"] != "real_v2" and r["real"] and S[i]]
    gaps = {i: R[i]["real"] / st.median(S[i]) - 1 for i in fb}
    print("フィードバック制御の実走でのモデルのずれ（実測 / 予測の中央 - 1）: " + " ".join("%+.1f%%" % (100 * g) for g in gaps.values()))
    rnd = np.random.default_rng(0)
    rows, cover = [], {"plain": [], "meas": [], "all": []}
    print("\n%-14s %-7s %-6s %-24s %-22s %-22s" % ("実走", "制御", "実測", "シミュレーションだけ", "+測り方の誤差", "+測り方+モデルのずれ"))
    for i, r in enumerate(R):
        if not r["real"] or not S[i]:
            print("%-14s %-7s 実測なし（%s）" % (r["name"][16:29], r["ctl"], r["end"]))
            continue
        sim = np.asarray(S[i])
        others = [g for k, g in gaps.items() if k != i]
        gm, gs = float(np.mean(others)), float(np.std(others, ddof=1))
        M = 20000
        base = rnd.choice(sim, M)
        b_meas = base + rnd.normal(0, meas, M)
        b_all = base * (1 + rnd.normal(gm, gs, M)) + rnd.normal(0, meas, M)
        out = []
        for key, b in (("plain", base), ("meas", b_meas), ("all", b_all)):
            lo, hi = q(b, 0.05), q(b, 0.95)
            ins = lo <= r["real"] <= hi
            if r["ctl"] != "real_v2":
                cover[key].append(ins)
            out.append("%.2f〜%.2f %s" % (lo, hi, "○" if ins else "×"))
        print("%-14s %-7s %.2f   %-24s %-22s %-22s" % (r["name"][16:29], r["ctl"], r["real"], *out))
    print("\nフィードバック制御の実走で幅に入った数: シミュレーションだけ %d/%d、+測り方 %d/%d、+測り方+モデルのずれ %d/%d" % (
        sum(cover["plain"]), len(cover["plain"]), sum(cover["meas"]), len(cover["meas"]), sum(cover["all"]), len(cover["all"])))
