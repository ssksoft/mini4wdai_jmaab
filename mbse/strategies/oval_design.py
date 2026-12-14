# -*- coding: utf-8 -*-
"""Best commercial design for each competition's RULES, on the course the real car has run on (the Tamiya oval home
circuit with the 3D lane change, 2 lanes), in the 3D simulator with the real car's controller.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/oval_design.py chassis   -> oval_design_cells.csv (stage A)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/oval_design.py drive     -> oval_design_cells.csv (stage B)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/oval_design.py check     -> oval_design_cells.csv (stage C)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/oval_design.py report    -> oval_design.csv and the tables

Why this course: the AI-FT course of the competitions has never been driven by the real car; the oval has (29 runs in optimize_running/trials.csv;
the 3D model matches the real lap time within 1.3 %, optimize_running/CLAUDE.md).  Only the rules come from the
competitions (mbse/trace/strategy/rules.md):
  GAT2026   laps in 3 minutes, 2 x AA NiMH (3.2 V), course-out -> re-run from the same place (7 s lost, as aift_eval)
  FSS2026   laps in 3 minutes, motor power up to 4.3 V (1-cell LiPo), FA-130-shaped (single-shaft) motors only
            (the final's change of the slope friction is not modelled here)
  FSS2025   event 1: 3 laps, then stop on the start line (time 50 points, stop 50 points); a course-out = 0 points
            event 2: 3 laps to 21.212 s; 2 x AA NiMH
A lap here = one pass of the start line (one circuit, 360 deg), as the analysis of the real runs counts it.

Controller: real_v4.py (the real car's firmware SPEED_CTRL=2: vehicle model + IMU, speed limits by place:
V_RAMP lane-change climb, V_OUT outer curves, V_X crossing, V_IN inner curves).  The limits are searched per design
(curve limits and the ramp limit scaled separately); its vehicle model gets the design's nominal motor values.

Design space (commercial parts and simple modifications):
  motor    Hyper-Dash 3, Mach-Dash PRO (double shaft), Ultra-Dash, Kurohyo (claim 60000 r/min, and at 60 % of it);
           scaling as motor_combo.py: top speed x rpm ratio x drive ratio, stall force x rpm ratio / drive ratio,
           motor resistance / current ratio; single-shaft chassis x 0.95
  drive    gear 3.5 / 4.2 / 5.0 : 1  x  tyre 24 / 26 / 31 mm (the drive ratio and the chassis height both change)
  chassis  rollers 13 mm plastic / 13 mm bearing / 19 mm bearing (race_endurance.py), roller stance standard / wide
           (+-71.5 / +-76.5 mm), body standard / lightened -8 g
Stage A: every chassis with the current motor and drive (which chassis to carry on).
Stage B: motor x drive on the best chassis, per battery, 20 car conditions x 20 laps per setting.
Stage C: the best designs again on 40 car conditions (course-out chance per lap from 800 laps per setting).

Car conditions (scenarios) as race_endurance.py (calibrated to the real runs): motor strength, drive friction,
roller drag, mass, grip and COM height vary; IMU noise seed.
"""
import csv
import itertools
import os
import random
import statistics as st
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
MBSE = os.path.dirname(HERE)
ROOT = os.path.dirname(MBSE)
sys.path[:0] = [MBSE, os.path.join(ROOT, "3dsim", "MiniAI_PySim", "sil"), os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim")]
sys.dont_write_bytecode = True
import race_endurance as RE  # noqa: E402

CELLS = os.path.join(HERE, "oval_design_cells.csv")
OUT = os.path.join(HERE, "oval_design.csv")

MOTORS = {   # name: (label, rated r/min, current A or None = as the speed ratio, single shaft)  (as motor_combo.py)
    "hd3": ("ハイパーダッシュ3", 19200, 2.85, True),
    "mdp": ("マッハダッシュPRO（両軸）", 22250, 3.05, False),
    "ultra": ("ウルトラダッシュ", 25750, 4.5, True),
    "kuro60": ("黒豹（公称の 6 割）", 36000, None, True),
    "kuro": ("黒豹（公称 60000 r/min）", 60000, None, True),
}
PRO_RPM, PRO_A = 22250.0, 3.05
GEARS = (3.5, 4.2, 5.0)
TYRES = (24, 26, 31)
ROLLERS = {"r13p": ("13mmプラ", 0.0065, 1.0, 0.0), "r13b": ("13mmベアリング", 0.0065, 0.6, 0.004),
           "r19b": ("19mmベアリング", 0.0095, 0.6, 0.006)}
STANCES = {"s0": ("標準", 0.0715), "sW": ("ワイド", 0.0765)}
BODIES = {"b0": ("標準", 0.0), "bL": ("肉抜き -8g", -0.008)}
BATT = {   # rest V levels, rest - model V, ohm, mass change [kg], controller gain, base setting, capacity mAh, curve, cut
    "nimh": RE.BATT["ニッケル水素 1900mAh"],
    "lipo": RE.BATT["LiPo 600mAh"],
}
LEVELS = {"nimh": (2.84,), "lipo": (4.15, 3.78)}   # NiMH: a 3-minute race uses about 5 % of the charge
BASE_LIM = dict(V_RAMP=3.57, V_OUT=3.85, V_X=4.66, V_IN=3.66)       # race_endurance NIMH_SET (tuned on the real car)
CTRL = {"nimh": dict(BRAKE_S=0.16, GAIN=1.0), "lipo": dict(BRAKE_S=0.23, GAIN=2.72)}
CURVE_SC = (0.95, 1.05, 1.15, 1.25, 1.35, 1.45, 1.55)
RAMP_SC = (0.95, 1.05, 1.15)
PENALTY_S, RACE_S = 7.0, 180.0
COMPS = {"GAT2026": ("nimh", False), "FSS2026": ("lipo", True), "FSS2025": ("nimh", False)}   # battery, single only
BASE_DESIGN = ("mdp", 3.5, 24, "r13p", "s0", "b0")


def scenarios(n):
    rnd = random.Random(31)
    return [(rnd.choice(RE.CARS), rnd.gauss(0, 0.001), rnd.gauss(1, 0.04), rnd.gauss(0, 0.0015), 7000 + i) for i in range(n)]


def dkey(d):
    return "%s-g%.1f-t%d-%s-%s-%s" % d


def label(d):
    m, g, t, r, s, b = d
    return "%s・%.1f:1・%d mm・ローラー%s・%s・車体%s" % (MOTORS[m][0], g, t, ROLLERS[r][0], STANCES[s][0], BODIES[b][0])


def nominal(d):
    """speed ratio and force ratio of the drive against the current car (mdp, 3.5:1, 24 mm), and the current ratio"""
    m, g, t = d[:3]
    _, rpm, amp, single = MOTORS[m]
    k = rpm / PRO_RPM
    a = (amp / PRO_A) if amp else k
    dr = (t / 24.0) / (g / 3.5)
    eff = 0.95 if single else 1.0
    return k * dr * eff, k / dr * eff, a


def sim(job):
    """one run of `laps` laps in the 3D simulator -> (lap times, finished, mean battery current)"""
    import m4wd_mj as MJ
    import aift_pieces as AP
    import run_headless as RH
    import sil_core
    MJ._car_geoms = AP.car_geoms                     # tyre diameter: chassis and rollers rise with it
    MJ.DEFAULT_DESIGN.setdefault("tire_d", 0.024)
    d, bat, rest, sc_c, sc_r, scen, laps = job
    (k0, fr, mw), dm, mt, dz, seed = scen
    m, g, t, r, s, b = d
    vr, fr_, a = nominal(d)
    _, dv0, ohm, dmb, gain, *_ = BATT[bat]
    _, rr, wf, dmr = ROLLERS[r]
    mass = 0.137 + dm + dmb + dmr + BODIES[b][1]
    sil_core.MOTORS["x"] = ("x", 7.0 * k0 * vr, 13 * 0.1259 * k0 * fr_, 0.5 / (k0 ** 2 * a))
    sil_core.DRIVE_FRICTION["x"], sil_core.BATTERIES["x"] = fr, ("x", rest - dv0, ohm)
    out = os.path.join(tempfile.gettempdir(), "oval_design_%d" % os.getpid())
    P = dict(CTRL[bat], K=round(gain * fr_ * 0.137 / mass, 3), KAPPA=round(2.0 * vr, 3))
    for kk, v in BASE_LIM.items():
        P[kk] = round(v * (sc_r if kk == "V_RAMP" else sc_c), 3)
    args = [os.path.join(ROOT, "3dsim", "MiniAI_PySim", "controllers", "real_v4.py"), "--motor", "x", "--battery", "x",
            "--laps", str(laps), "--timeout", str(2.2 * laps + 4), "--quiet", "--seed", str(seed), "--out", out,
            "--mass", str(mass), "--param", "RUN_S=%d" % (2 * laps + 5)]
    for n, v in P.items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + dz), ("mu_wall", mw * wf), ("mu_tire", mt), ("roller_r", rr), ("roller_y", 0.0485 - rr),
                 ("roller_front_x", STANCES[s][1]), ("roller_rear_x", -STANCES[s][1]), ("tire_d", t / 1000.0),
                 ("tire_r", t / 2000.0)):
        args += ["--design", "%s=%s" % (n, v)]
    res = RH.main(args)
    q, tp, t0 = 0.0, 0.0, None
    with open(os.path.join(out, "log.csv")) as fh:
        for x in csv.DictReader(fh):
            tt = float(x["t_s"])
            if t0 is None and float(x["v_mps"]) > 0.3:
                t0 = tt
            if t0 is not None:
                q += (float(x["duty"]) * float(x["i_motor_A"]) + RE.BOARD_A) * (tt - tp)
            tp = tt
    return res["laps"], res["outcome"] == "ok", q / max(1e-6, tp - (t0 or 0.0))


def done_keys():
    if not os.path.exists(CELLS):
        return set()
    with open(CELLS, encoding="utf-8-sig") as fh:
        return {(r["stage"], r["design"], r["bat"], r["level"], r["sc_c"], r["sc_r"], r["scen"], r["laps_n"]) for r in csv.DictReader(fh)}


def run_jobs(stage, jobs):
    from concurrent.futures import ProcessPoolExecutor
    have = done_keys()
    key = lambda j: (stage, dkey(j[0]), j[1], "%.2f" % j[2], "%.2f" % j[3], "%.2f" % j[4], str(j[5][4]), str(j[6]))  # noqa: E731
    jobs = [j for j in jobs if key(j) not in have]
    print("%s: %d runs" % (stage, len(jobs)), flush=True)
    new = not os.path.exists(CELLS)
    with open(CELLS, "a", newline="", encoding="utf-8-sig") as fh, ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 1)) as ex:
        w = csv.writer(fh)
        if new:
            w.writerow(["stage", "design", "bat", "level", "sc_c", "sc_r", "scen", "laps_n", "finished", "mean_A", "laps"])
        for i, (j, (laps, ok, amp)) in enumerate(zip(jobs, ex.map(sim, jobs, chunksize=4))):
            w.writerow(list(key(j)[:8]) + [int(ok), round(amp, 4), " ".join("%.4f" % x for x in laps)])
            if i % 200 == 199:
                fh.flush()
                print("  %d / %d" % (i + 1, len(jobs)), flush=True)


def grid_jobs(designs, bat, scen, laps, grid=None):
    grid = grid or list(itertools.product(CURVE_SC, RAMP_SC))
    return [(d, bat, lv, c, r, sc, laps) for d in designs for lv in LEVELS[bat] for c, r in grid for sc in scen]


def stage_a():
    designs = [("mdp", 3.5, 24, r, s, b) for r in ROLLERS for s in STANCES for b in BODIES]
    run_jobs("A", grid_jobs(designs, "nimh", scenarios(10), 10))


# ---------------------------------------------------------------- reading the cells and racing
def load(stage=None):
    D = {}
    with open(CELLS, encoding="utf-8-sig") as fh:
        for r in csv.DictReader(fh):
            if stage and r["stage"] not in stage:
                continue
            k = (r["design"], r["bat"], float(r["sc_c"]), float(r["sc_r"]))
            D.setdefault(k, {}).setdefault(float(r["level"]), []).append(
                ([float(x) for x in r["laps"].split()], r["finished"] == "1", float(r["mean_A"])))
    return D


def cell_stats(runs):
    """hazard per lap, steady lap, lap sd, start extra, mean current, laps driven"""
    crashes = sum(not ok for _, ok, _ in runs)
    n_laps = sum(len(l) for l, _, _ in runs)
    steady = [x for l, _, _ in runs for x in l[1:]]
    pm = st.mean(steady) if steady else 99.0
    starts = [l[0] - st.mean(l[1:]) for l, _, _ in runs if len(l) >= 3]
    return dict(hz=crashes / max(1, n_laps + crashes), lap=pm, sd=st.pstdev(steady) if len(steady) > 1 else 0.0,
                ex0=st.mean(starts) if starts else 0.5, amp=st.mean(a for _, _, a in runs), n=n_laps, outs=crashes)


def race(rnd, bat, lv, mode, cap=None):
    """one race from the cell statistics per battery level. mode endurance -> laps in 3 min; t3 -> 3-lap time or None"""
    levels = sorted(lv, reverse=True)
    B = BATT[bat]
    cap, curve, cut = cap or B[6], B[7], B[8]
    S = [lv[x] for x in levels]

    def at(v, k):
        if v >= levels[0] or len(levels) == 1:
            return S[0][k]
        if v <= levels[-1]:
            return S[-1][k]
        f = (levels[0] - v) / (levels[0] - levels[-1])
        return S[0][k] + f * (S[-1][k] - S[0][k])
    if mode == "t3":
        v = levels[0]
        t = at(v, "ex0")
        for _ in range(3):
            if rnd.random() < at(v, "hz"):
                return None
            t += at(v, "lap") + rnd.gauss(0, at(v, "sd"))
        return t
    t, laps, soc, fresh, used = 0.0, 0, 1.0, True, 0.0
    while True:
        v = RE.rest_v(curve, soc) if bat == "lipo" else levels[0]
        if v < cut:
            break
        lap = at(v, "lap") + rnd.gauss(0, at(v, "sd")) + (at(v, "ex0") if fresh else 0.0)
        if rnd.random() < at(v, "hz"):
            t += PENALTY_S + lap * rnd.random()
            fresh = True
            if t > RACE_S:
                break
            continue
        if t + lap > RACE_S:
            break
        t, laps, fresh = t + lap, laps + 1, False
        mah = at(v, "amp") * lap / 3.6
        soc -= mah / cap
        used += mah
    return laps, used


def evaluate(D, n=400, cap=None, seed=7):
    """per (design, battery): best setting for laps in 3 min and for FSS2025 event 1, with the numbers"""
    out = {}
    for (dk, bat, c, r), byl in D.items():
        lv = {x: cell_stats(runs) for x, runs in byl.items()}
        rnd = random.Random(seed)
        R = [race(rnd, bat, lv, "endurance", cap) for _ in range(n)]
        laps = sorted(x[0] for x in R)
        T = [race(rnd, bat, lv, "t3") for _ in range(n)]
        ok = [x for x in T if x is not None]
        top = lv[max(lv)]
        out.setdefault((dk, bat), []).append(dict(sc_c=c, sc_r=r, laps=st.mean(laps), p10=laps[n // 10],
                                                   mah=st.mean(x[1] for x in R), hz=top["hz"], n_laps=top["n"],
                                                   lap=top["lap"], fin3=len(ok) / n, t3=st.median(ok) if ok else None))
    return out


def best(rows, key):
    return max(rows, key=key)


def f25_points(x, t_ref, stop=40.0):
    """FSS2025 event 1 expected points: finish chance x (time points + stop points, the stop points ASSUMED 40/50)"""
    if not x["t3"]:
        return 0.0
    return x["fin3"] * (min(50.0, 50.0 * t_ref / x["t3"]) + stop)


CHASSIS = ("r19b", "sW", "bL")      # stage A: the 19 mm bearing rollers halve the course-out chance (pooled over all
                                    # settings); stance and lightening are within the noise, the best pooled is kept
B_GRID = [(c, 1.0) for c in (1.0, 1.1, 1.2, 1.3)]   # stage A: a higher ramp limit doubles the course-outs for ~1 % lap


def stage_b():
    """motor x drive on the chosen chassis: 20 car conditions x 20 laps (400 laps per setting)"""
    sc = scenarios(20)
    for comp, (bat, single) in (("GAT2026", COMPS["GAT2026"]), ("FSS2026", COMPS["FSS2026"])):
        ms = [m for m in MOTORS if MOTORS[m][3] or not single]
        designs = [(m, g, t) + CHASSIS for m in ms for g in GEARS for t in TYRES]
        run_jobs("B", grid_jobs(designs, bat, sc, 20, B_GRID))


def stage_c(top=6):
    """the best designs per battery again on 40 car conditions (the first 20 are stage B's) and one more setting;
    stored as stage B, so every setting of these designs has 800 laps"""
    E = evaluate(load({"B"}))
    grid = [(c, 1.0) for c in (1.1, 1.2, 1.3, 1.4)]
    for bat in ("nimh", "lipo"):
        rows = sorted(((best(v, lambda x: x["laps"])["laps"], dk) for (dk, b), v in E.items() if b == bat), reverse=True)
        picks = [dk for _, dk in rows[:top]]
        if bat == "nimh":          # FSS2025 event 1: the best 3-lap designs too
            t_ref = min(x["t3"] for (dk, b), v in E.items() if b == bat for x in v if x["t3"])
            r3 = sorted(((max(f25_points(x, t_ref) for x in v), dk) for (dk, b), v in E.items() if b == bat), reverse=True)
            picks += [dk for _, dk in r3[:top] if dk not in picks]
        print(bat, picks, flush=True)
        run_jobs("B", grid_jobs([parse(dk) for dk in picks], bat, scenarios(40), 20, grid))


def parse(dk):
    m, g, t, r, s, b = dk.split("-")
    return (m, float(g[1:]), int(t[1:]), r, s, b)


def report():
    EA = evaluate(load({"A"}))
    print("\n=== Stage A: chassis (Mach-Dash PRO, 3.5:1, 24 mm, NiMH), best setting each")
    for (dk, bat), v in sorted(EA.items(), key=lambda kv: -best(kv[1], lambda x: x["laps"])["laps"]):
        x = best(v, lambda x: x["laps"])
        print("%6.2f laps  p10 %3d  hz %.3f  lap %.3f  c%.2f r%.2f  %s" % (x["laps"], x["p10"], x["hz"], x["lap"], x["sc_c"], x["sc_r"], label(parse(dk))))
    EC = evaluate({k: v for k, v in load({"B"}).items() if min(len(r) for r in v.values()) >= 40}, n=1000)
    rows = []
    for comp, (bat, single) in COMPS.items():
        cand = {k: v for k, v in EC.items() if k[1] == bat and (MOTORS[k[0].split("-")[0]][3] or not single)}
        if comp == "FSS2025":
            t_ref = min(x["t3"] for v in cand.values() for x in v if x["t3"])
            pick = sorted(((best(v, lambda x: f25_points(x, t_ref)), dk) for (dk, b), v in cand.items()),
                          key=lambda z: -f25_points(z[0], t_ref))
            print("\n=== FSS2025 event 1 (3 laps + stop; stop points assumed 40): finish chance, median 3-lap time")
            for x, dk in pick[:10]:
                print("%5.1f pts  finish %3.0f%%  t3 %.3f s  hz %.3f  c%.2f r%.2f  %s" % (f25_points(x, t_ref), 100 * x["fin3"], x["t3"], x["hz"], x["sc_c"], x["sc_r"], label(parse(dk))))
                rows.append(dict(comp=comp, design=label(parse(dk)), key=dk, score=round(f25_points(x, t_ref), 1),
                                 finish=round(x["fin3"], 3), t3=round(x["t3"], 3), hz=round(x["hz"], 4), sc_c=x["sc_c"], sc_r=x["sc_r"]))
            continue
        caps = (None, 300) if bat == "lipo" else (None,)
        for cap in caps:
            ecap = evaluate({k: v for k, v in load({"B"}).items() if min(len(r) for r in v.values()) >= 40}, n=1000, cap=cap) if cap else EC
            pick = sorted(((best(v, lambda x: x["laps"]), dk) for (dk, b), v in ecap.items() if (dk, b) in cand), key=lambda z: -z[0]["laps"])
            print("\n=== %s%s: laps in 3 minutes" % (comp, " (LiPo 300 mAh)" if cap else ""))
            for x, dk in pick[:10]:
                print("%6.2f laps  p10 %3d  hz %.4f  lap %.3f  %4.0f mAh  c%.2f r%.2f  %s" % (x["laps"], x["p10"], x["hz"], x["lap"], x["mah"], x["sc_c"], x["sc_r"], label(parse(dk))))
                rows.append(dict(comp=comp + (" LiPo300" if cap else ""), design=label(parse(dk)), key=dk, score=round(x["laps"], 2),
                                 p10=x["p10"], hz=round(x["hz"], 4), lap=round(x["lap"], 3), mah=round(x["mah"]), sc_c=x["sc_c"], sc_r=x["sc_r"]))
    with open(OUT, "w", newline="", encoding="utf-8-sig") as fh:
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    {"chassis": stage_a, "drive": stage_b, "check": stage_c, "report": report}[sys.argv[1]]()
