"""Explain each course-out from what a team has: the crash run's log (IMU, duty, battery voltage, the controller's own
place / lane / speed estimate, lap times) and its own car's development runs (the 'なし' runs of the same car).
1. where and how it went off   2. what was different before the crash   3. which hidden change explains it best."""
import os, glob, json, csv
import numpy as np
from collections import defaultdict, Counter

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
FEATS = ["直線での出力", "カーブでの出力", "カーブの角速度", "坂の衝撃", "カーブのロール", "1周の平均", "直前の推定速度", "落ちる前の前後加速度"]


def load(d):
    res = json.load(open(os.path.join(d, "res.json"), encoding="utf-8"))
    C = list(csv.DictReader(open(os.path.join(d, "ctrl.csv"))))
    a = {k: np.array([float(r[k]) for r in C]) for k in ("time_s", "gx_dps", "gy_dps", "gz_dps", "ax_g", "ay_g", "az_g", "duty", "v_est", "place")}
    a["mode"] = np.array([r["mode"] for r in C])
    return res, a


def where(a):
    """place of the course-out: first strong upset (roll or pitch rate, or the car upside down) and what came before"""
    t = a["time_s"]
    bad = np.where((t > 2.2) & ((np.abs(a["gx_dps"]) > 900) | (np.abs(a["gy_dps"]) > 1200) | (a["az_g"] < -1.5)))[0]
    k = bad[0] if len(bad) else len(t) - 1
    t0 = t[k]
    climbs = t[(a["mode"] == "4") & (np.r_[True, a["mode"][:-1] != "4"])]
    last_climb = climbs[climbs <= t0].max() if np.any(climbs <= t0) else -9
    pre = (t > t0 - 0.25) & (t < t0)
    curving = np.mean(np.abs(a["gz_dps"][pre]) > 250) > 0.5 if pre.any() else False
    if t0 - last_climb < 0.8:
        kind = "坂（登ってから橋まで）"
    elif curving:
        kind = "カーブ"
    else:
        kind = "直線・レーンチェンジ"
    return kind, k, t0


def feats(a, k_end=None):
    t = a["time_s"]
    m = (t > 2.0) & (a["mode"] != "6")
    if k_end is not None:
        m &= t < t[k_end] - 0.3
    cur = m & (np.abs(a["gz_dps"]) > 250)
    st = m & (np.abs(a["gz_dps"]) < 30) & (t > 3.0)
    knocks = []
    for tc in t[(a["mode"] == "4") & (np.r_[True, a["mode"][:-1] != "4"]) & m]:
        w = (t >= tc) & (t < tc + 0.6)
        knocks.append(a["az_g"][w].min())
    pre = slice(max(0, (k_end or len(t)) - 60), max(1, (k_end or len(t)) - 15))
    return np.array([a["duty"][st].mean(), a["duty"][cur].mean(), np.abs(a["gz_dps"][cur]).mean(),
                     np.mean(knocks) if knocks else 0.0, a["gx_dps"][cur].std(), 0.0,
                     a["v_est"][pre].mean(), a["ax_g"][pre].mean()])


if __name__ == "__main__":
    runs = []
    for d in sorted(glob.glob(os.path.join(OUTD, "accc", "*"))):
        res, a = load(d)
        runs.append((res, a))
    base = defaultdict(list)
    for res, a in runs:
        if res["change"] == "なし":
            f = feats(a)
            f[5] = np.mean(res["laps"][2:10]) if len(res["laps"]) >= 10 else np.nan
            base[res["j"]].append(f)
    crashes = []
    for res, a in runs:
        if res["ok"]:
            continue
        kind, k, t0 = where(a)
        f = feats(a, k)
        f[5] = np.mean(res["laps"][1:]) if len(res["laps"]) >= 2 else np.nan
        crashes.append((res["change"], res["j"], kind, len(res["laps"]), f - np.nanmean(base[res["j"]], axis=0)))
    CH = list(dict.fromkeys(c[0] for c in crashes))
    print("1. どこで、何周目に落ちたか（本当の原因ごと）")
    for ch in CH:
        v = [c for c in crashes if c[0] == ch]
        print("  %-26s %2d 件  場所 %s  周 %s" % (ch, len(v), dict(Counter(c[2] for c in v)), dict(sorted(Counter(c[3] for c in v).items()))))
    D = np.array([c[4] for c in crashes])
    noise = np.nanstd([f - np.nanmean(base[j], axis=0) for j in base for f in base[j]], axis=0) + 1e-9
    Z = np.nan_to_num(D / noise)
    print("\n2. 落ちる前の走りは、開発のときの自分の車と比べてどう違ったか（ばらつきの何倍か、原因ごとの平均）")
    print("  %-26s " % "" + " ".join("%7s" % f[:7] for f in FEATS))
    for ch in CH:
        idx = [i for i, c in enumerate(crashes) if c[0] == ch]
        print("  %-26s " % ch + " ".join("%7.1f" % v for v in Z[idx].mean(axis=0)))
    # 3. which cause: place of the crash (one-hot) + the changes, nearest cause learned on the other cars
    kinds = sorted({c[2] for c in crashes})
    X = np.hstack([Z, 3.0 * np.array([[c[2] == kd for kd in kinds] for c in crashes], float)])
    conf = defaultdict(Counter)
    for i, c in enumerate(crashes):
        cent = {}
        for ch in CH:
            idx = [m for m, cc in enumerate(crashes) if cc[0] == ch and cc[1] != c[1]]
            if idx:
                cent[ch] = X[idx].mean(axis=0)
        g = min(cent, key=lambda ch: np.sum((X[i] - cent[ch]) ** 2))
        conf[c[0]][g] += 1
    print("\n3. 原因の推定（行: 本当、列: 推定。ほかの車の事故で学んだ特徴で判定）")
    print("  %-26s " % "" + " ".join("%6s" % ch[:4] for ch in CH))
    ok = 0
    for ch in CH:
        print("  %-26s " % ch + " ".join("%6d" % conf[ch][g] for g in CH))
        ok += conf[ch][ch]
    print("  正解率 %.0f%%（%d/%d、でたらめなら %.0f%%）" % (100 * ok / len(crashes), ok, len(crashes), 100 / len(CH)))
