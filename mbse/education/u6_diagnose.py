"""Can the hidden fault be told from the logs a team has (IMU, duty, battery voltage, lap times)?
Each run is compared with the same car's healthy runs (the team knows its own car before the fault).
Classifier: nearest fault signature (mean change of standardized features), signatures learned on the other 9 cars."""
import os, glob, json, csv
import numpy as np
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
FEATS = ["1周の平均", "静止時の電圧", "走行中の電圧", "電圧の落ち込み", "発進の加速度", "カーブの角速度", "カーブでの出力",
         "直線での出力", "坂の衝撃", "カーブでのロール", "カーブの半径(推定)", "カーブでの前後加速度", "直線全開の加速度"]


def features(d):
    res = json.load(open(os.path.join(d, "res.json"), encoding="utf-8"))
    C = list(csv.DictReader(open(os.path.join(d, "ctrl.csv"))))
    L = np.genfromtxt(glob.glob(os.path.join(d, "race_end_*", "log.csv"))[0], delimiter=",", names=True)
    t = np.array([float(r["time_s"]) for r in C])
    g = {k: np.array([float(r[k]) for r in C]) for k in ("gx_dps", "gy_dps", "gz_dps", "ax_g", "ay_g", "az_g", "duty")}
    mode = np.array([r["mode"] for r in C])
    run = (t > 2.0) & (mode != "6")
    cur = run & (np.abs(g["gz_dps"]) > 250)
    st = run & (np.abs(g["gz_dps"]) < 30) & (t > 3.0)
    full = st & (g["duty"] > 0.7)
    tl, vb, du = L["t_s"], L["v_bat_V"], L["duty"]
    knocks = []
    i = 0
    while i < len(t):
        if mode[i] == "4" and (i == 0 or mode[i - 1] != "4"):
            k = (t >= t[i]) & (t < t[i] + 0.6)
            knocks.append(g["az_g"][k].min())
        i += 1
    w = np.radians(np.abs(g["gz_dps"][cur]))
    laps = res["laps"]
    f = [np.mean(laps[2:10]) if len(laps) >= 10 else np.nan,
         vb[(tl > 0.5) & (tl < 1.8)].mean(), vb[(tl > 2.0) & (du > 0.6)].mean(), 0.0,
         g["ax_g"][(t > 2.0) & (t < 2.25)].mean(), np.abs(g["gz_dps"][cur]).mean(), g["duty"][cur].mean(),
         g["duty"][st].mean(), np.mean(knocks) if knocks else np.nan, g["gx_dps"][cur].std(),
         np.sum(np.abs(g["ay_g"][cur]) * 9.80665) / np.sum(w * w), g["ax_g"][cur].mean(),
         g["ax_g"][full].mean() if full.sum() > 20 else np.nan]
    f[3] = f[1] - f[2]
    return res["fault"], res["j"], res["rep"], res["ok"], np.array(f)


if __name__ == "__main__":
    rows = [features(d) for d in sorted(glob.glob(os.path.join(OUTD, "fault", "*")))]
    F = sorted({r[0] for r in rows}, key=lambda x: (x != "正常", x))
    print("完走:", {f: "%d/%d" % (sum(r[3] for r in rows if r[0] == f), sum(1 for r in rows if r[0] == f)) for f in F})
    healthy = defaultdict(list)
    for fa, j, rep, ok, x in rows:
        if fa == "正常":
            healthy[j].append((rep, x))
    D = []                                    # (fault, car, change from the car's healthy runs)
    for fa, j, rep, ok, x in rows:
        base = [h for r, h in healthy[j] if not (fa == "正常" and r == rep)]
        D.append((fa, j, x - np.nanmean(base, axis=0)))
    noise = np.nanstd([d for fa, j, d in D if fa == "正常"], axis=0) + 1e-9
    Z = [(fa, j, np.nan_to_num(d / noise)) for fa, j, d in D]
    print("\n故障ごとの特徴の変化（正常のばらつきの何倍か、全車の平均）")
    print("%-14s " % "" + " ".join("%6s" % f[:6] for f in FEATS))
    for fa in F:
        m = np.mean([z for f, j, z in Z if f == fa], axis=0)
        print("%-14s " % fa + " ".join("%6.1f" % v for v in m))
    conf = defaultdict(lambda: defaultdict(int))
    for fa, j, z in Z:
        cent = {f: np.mean([zz for ff, jj, zz in Z if ff == f and jj != j], axis=0) for f in F}
        guess = min(F, key=lambda f: np.sum((z - cent[f]) ** 2))
        conf[fa][guess] += 1
    print("\n当てた結果（行: 本当の故障、列: 推定、ほかの 9 台で学んだ特徴で判定）")
    print("%-14s " % "" + " ".join("%6s" % f[:4] for f in F))
    tot = ok = 0
    for fa in F:
        print("%-14s " % fa + " ".join("%6d" % conf[fa][g] for g in F))
        tot += sum(conf[fa].values()); ok += conf[fa][fa]
    print("正解率 %.0f%%（%d/%d、でたらめなら %.0f%%）" % (100 * ok / tot, ok, tot, 100 / len(F)))
