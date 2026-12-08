"""Prediction bands: for every real run, simulate the run's own control and settings at its measured battery voltage over
the uncertainty set (car variants fitted to the real runs, voltage, mass, grip, centre of mass) and check whether the real
laps 2+3 fall inside the 5-95 % band.  Also: how wide is the band for each kind of control, and what makes it wide.
"""
import os, sys, json, csv, glob, random, statistics as st, tempfile
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(REPO, "3dsim", "MiniAI_PySim", "sil"))
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
RUNS = os.path.join(REPO, "optimize_running")
CARS = [(1.2, 0.12, 0.03), (1.1, 0.0, 0.06), (1.2, 0.0, 0.06), (1.5, 0.18, 0.06)]   # charge_settings.py: fitted to real runs
N = int(os.environ.get("N", "24"))
KEYS = {"real_v2": ("BRAKE_S", "EARLY_S", "LEAD_DEG", "RUN_DUTY"),
        "real_v3": ("V_RAMP", "A_BRAKE", "MARGIN_DEG", "BRAKE_S", "V_MAX", "CAP_DUTY"),
        "real_v4": ("V_RAMP", "V_OUT", "V_X", "V_IN", "A_BRAKE", "MARGIN_DEG", "BRAKE_S", "GAIN", "V_TARGET")}


def sim(a):
    import run_headless as RH, sil_core
    ctl, P, (k, fr, mw), voc, mass, mt, dz, seed = a
    sil_core.MOTORS["x"] = ("x", 7.0 * k, 13 * 0.1259 * k, 0.5 / k ** 2)
    sil_core.DRIVE_FRICTION["x"] = max(0, fr)
    sil_core.BATTERIES["x"] = ("x", voc, 0.25)
    out = os.path.join(tempfile.gettempdir(), "band_%d" % os.getpid())
    args = [os.path.join(REPO, "3dsim", "MiniAI_PySim", "controllers", ctl + ".py"), "--motor", "x", "--battery", "x", "--laps", "4",
            "--timeout", "15", "--quiet", "--seed", str(seed), "--out", out, "--mass", str(mass), "--param", "RUN_S=13"]
    for n, v in P.items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + dz), ("mu_wall", mw), ("mu_tire", mt)):
        args += ["--design", "%s=%s" % (n, v)]
    r = RH.main(args)
    return r["laps"], r["outcome"] == "ok"


def scen(n, seed, only=None):
    """uncertainty set; only = one source varied, the others at their nominal value"""
    r = random.Random(seed)
    out = []
    for i in range(n):
        car = CARS[i % 4] if only in (None, "car") else (1.2, 0.06, 0.05)
        dv = r.gauss(0, 0.02) if only in (None, "volt") else 0.0
        ms = 0.137 + (r.gauss(0, 0.001) if only in (None, "mass") else 0.0)
        mt = r.gauss(1, 0.04) if only in (None, "grip") else 1.0
        dz = r.gauss(0, 0.0015) if only in (None, "com") else 0.0
        out.append((car, dv, ms, mt, dz, seed * 1000 + i))
    return out


def real_runs():
    trials = {r["file"]: r for r in csv.DictReader(open(os.path.join(RUNS, "trials.csv"), encoding="utf-8-sig"))}
    out = []
    for f in sorted(glob.glob(os.path.join(RUNS, "Mini4AI_fastest_*_run10s.csv"))):
        name = os.path.basename(f)
        rows = list(csv.DictReader(open(f)))
        if "vbat_V" not in rows[0]:
            continue
        rest = st.mean(float(r["vbat_V"]) for r in rows if float(r["time_s"]) < 1.0)
        pj = f.replace(".csv", "_params.json")
        allp = json.load(open(pj, encoding="utf-8"))["all"] if os.path.exists(pj) else {}
        sc = int(allp.get("SPEED_CTRL", 0))
        ctl = ("real_v2", "real_v3", "real_v4")[sc]
        P = {k: allp[k] for k in KEYS[ctl] if k in allp}
        if name.startswith("Mini4AI_fastest_20261204_191235"):
            P = dict(BRAKE_S=0.07, LEAD_DEG=0.0)          # trials.csv: plan 1 (no params file for this run)
        if ctl == "real_v3":
            P.setdefault("CAP_DUTY", 0.0)
        t = trials.get(name, {})
        laps = [float(x) for x in t.get("laps_s", "").split()]
        out.append(dict(name=name, ctl=ctl, P=P, rest=rest, laps=laps, end=t.get("end", ""), note=t.get("note", "")[:40]))
    return out


def band(x):
    x = sorted(x)
    q = lambda p: x[min(len(x) - 1, max(0, int(round(p * (len(x) - 1)))))]
    return q(0.05), q(0.5), q(0.95)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    R = real_runs()
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        # 1. every real run against its own band
        J = [(r["ctl"], r["P"], car, r["rest"] - 0.14 + dv, ms, mt, dz, sd) for r in R for car, dv, ms, mt, dz, sd in scen(N, 3)]
        O = list(ex.map(sim, J, chunksize=2))
        res = []
        print("1. 実走ごと: 2〜3 周目の合計の予測の幅（5〜95%）と実測、完走の予測")
        for i, r in enumerate(R):
            o = O[i * N:(i + 1) * N]
            two = [l[1] + l[2] for l, ok in o if len(l) >= 3]
            fin = sum(ok for l, ok in o) / N
            real = r["laps"][1] + r["laps"][2] if len(r["laps"]) >= 3 else None
            lo, med, hi = band(two) if two else (None, None, None)
            inside = None if real is None or lo is None else lo <= real <= hi
            res.append(dict(r, lo=lo, med=med, hi=hi, real=real, inside=inside, fin=fin))
            print("  %s %-7s 静止 %.2f V  予測 %s  実測 %s  %s  | 完走の予測 %3.0f%%  実際 %s" % (
                r["name"][16:29], r["ctl"], r["rest"], "%.2f〜%.2f（中央 %.2f）" % (lo, hi, med) if lo else "-",
                "%.2f" % real if real else "-", {True: "幅の中", False: "幅の外", None: ""}[inside], 100 * fin, r["end"]))
        json.dump(res, open(os.path.join(RES, "band_real.json"), "w", encoding="utf-8"), ensure_ascii=False)
        # 2. same conditions, three kinds of control: how wide, and which source makes it wide
        print("\n2. 同じ条件（静止 2.67 V）で制御だけ変えたときの幅（2〜3 周目の合計、5〜95%%、%d 台）" % (2 * N))
        CTL = [("一定の出力（v2）", "real_v2", {}), ("速度を測る（v3）", "real_v3", dict(V_RAMP=3.2, V_MAX=4.0, CAP_DUTY=0.0)),
               ("モデルを使う（v4）", "real_v4", {})]
        for only in (None, "car", "volt", "grip", "com"):
            row = []
            for lab, ctl, P in CTL:
                o = list(ex.map(sim, [(ctl, P, car, 2.67 - 0.14 + dv, ms, mt, dz, sd) for car, dv, ms, mt, dz, sd in scen(2 * N, 11, only)], chunksize=2))
                two = [l[1] + l[2] for l, ok in o if len(l) >= 3]
                lo, med, hi = band(two)
                row.append("%s 幅 %.2f s（%.2f〜%.2f）完走 %2d/%d" % (lab, hi - lo, lo, hi, sum(ok for l, ok in o), len(o)))
            print("  %-10s %s" % ({None: "全部", "car": "モーター・摩擦", "volt": "電池の電圧", "grip": "グリップ", "com": "重心"}[only], " | ".join(row)), flush=True)
