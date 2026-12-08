"""Accident study.  Design: real_v6_learn with a fixed ramp speed 3.6, verified on the usual course, usual start, full
battery (no course-out there).  Race day: one hidden change; which changes make it course out, and how often?
env: STAGE=sweep (magnitudes, 1 run per car) or STAGE=collect (chosen changes, REPS runs per car)."""
import os, sys, json, tempfile
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim"))
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
H = ("3.7:1", "19mmベアリング", "肉抜き -8g")
USUAL = "LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R"
LAY_A = "LC_UP,LC_DOWN,S,R,R,R,R,S,S,S,S,R,R,R,R,S"
SWEEP = {
    "なし": {},
    "グリップ低下 x0.7": dict(mt=0.7), "グリップ低下 x0.5": dict(mt=0.5),
    "重心が高い +8mm": dict(dz=0.008), "重心が高い +12mm": dict(dz=0.012),
    "モーターが強い x1.1": dict(k0=1.1), "モーターが強い x1.2": dict(k0=1.2),
    "駆動系の摩擦が小さい -0.06": dict(fr=-0.06),
    "軽い -15g": dict(dm=-0.015),
    "ローラーの摩擦が小さい x0.5": dict(mw=0.5), "ローラーの摩擦が大きい x2": dict(mw=2.0),
    "コースの組み替え（坂の前に直線）": dict(layout=LAY_A, piece=9),
    "逆向き": dict(rev=True),
}


def run(a, changes=SWEEP, tag=None):
    tag = tag or os.environ.get("TAG", "acc")
    name, j, rep = a
    import race_endurance as E, race_spec as S, run_headless as RH, m4wd_mj as MJ
    ch = changes[name]
    MJ.LAYOUT = ch.get("layout", USUAL)
    MJ.START_PIECE, MJ.LANE_OFFSET, MJ._COURSE = ch.get("piece", 8), 0.0585, None
    C = MJ.course()
    if ch.get("rev"):
        C["fin_f"], C["fin_l"] = -C["fin_f"], -C["fin_l"]
    d = os.path.join(OUTD, tag, "%d_%d_%d" % (list(changes).index(name), j, rep))
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    E.CONTROLLER, E.LAPS = "real_v6_learn.py", 10
    c = S.combo(H)
    P = E.setting(c, 1.20)
    VR, CF = float(os.environ.get("VR", "3.6")), float(os.environ.get("CF", "1.0"))
    for k in ("V_OUT", "V_X", "V_IN"):
        P[k] = round(P[k] * CF, 3)
    P.update(V_TARGET=3.0, VR0=VR, VR_UP=0.0, VR_DOWN=0.0, OUT=os.path.join(d, "ctrl.csv"))
    (k0, fr, mw), dm, mt, dz, seed = E.scenarios()[j]
    k0 *= ch.get("k0", 1.0); fr = max(0.0, fr + ch.get("fr", 0.0)); mw *= ch.get("mw", 1.0)
    dm += ch.get("dm", 0.0); mt *= ch.get("mt", 1.0); dz += ch.get("dz", 0.0)
    orig_main, orig_set = RH.main, E.setting

    def main(args):
        args = list(args)
        args[args.index("--timeout") + 1] = "40"
        args = [("RUN_S=40") if x == "RUN_S=20" else x for x in args]
        return orig_main(args)
    RH.main, E.setting = main, (lambda c_, s_: P)
    try:
        laps, ok, amp = E.sim((c, 1.20, S.LEVELS[0], (k0, fr, mw), dm, mt, dz, seed + 1000 * rep))
    finally:
        RH.main, E.setting = orig_main, orig_set
    json.dump(dict(change=name, j=j, rep=rep, laps=laps, ok=ok), open(os.path.join(d, "res.json"), "w", encoding="utf-8"), ensure_ascii=False)
    return name, j, rep, ok, len(laps)


def run_sweep(a):
    return run(a)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    from collections import defaultdict
    reps = int(os.environ.get("REPS", "1"))
    jobs = [(n, j, r) for n in SWEEP for j in range(10) for r in range(reps)]
    out = defaultdict(list)
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        for n, j, rep, ok, nl in ex.map(run_sweep, jobs, chunksize=2):
            out[n].append((ok, nl))
    for n in SWEEP:
        v = out[n]
        print("%-28s コースアウト %2d/%d  落ちた周 %s" % (n, sum(not ok for ok, _ in v), len(v), sorted(nl for ok, nl in v if not ok)))
