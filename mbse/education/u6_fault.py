"""Hidden faults: run each car healthy and with one fault, keep the logs a team would have (IMU, duty, battery voltage).
Usual course, usual start, real_v6_learn with a fixed ramp speed 3.6 (no learning), 10 laps."""
import os, sys, json, tempfile
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim"))
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
H = ("3.7:1", "19mmベアリング", "肉抜き -8g")
FAULTS = {
    "正常": {},
    "電池の残量低下": dict(level=2),
    "駆動系の摩擦増": dict(fr=+0.06),
    "モーターの劣化": dict(k0=0.90),
    "重量増 +15g": dict(dm=+0.015),
    "タイヤのグリップ低下": dict(mt=0.80),
    "ローラーの摩擦増": dict(mw=1.5),
    "重心が高い +4mm": dict(dz=+0.004),
}


def run(a):
    fault, j, rep = a
    import race_endurance as E, race_spec as S, run_headless as RH, m4wd_mj as MJ
    MJ.LAYOUT = "LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R"
    MJ.START_PIECE, MJ.LANE_OFFSET, MJ._COURSE = 8, 0.0585, None
    d = os.path.join(OUTD, "fault", "%d_%d_%d" % (list(FAULTS).index(fault), j, rep))
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    E.CONTROLLER, E.LAPS = "real_v6_learn.py", 10
    c = S.combo(H)
    P = E.setting(c, 1.20)
    P.update(V_TARGET=3.0, VR0=3.6, VR_UP=0.0, VR_DOWN=0.0, OUT=os.path.join(d, "ctrl.csv"))
    (k0, fr, mw), dm, mt, dz, seed = E.scenarios()[j]
    f = FAULTS[fault]
    k0 *= f.get("k0", 1.0); fr += f.get("fr", 0.0); mw *= f.get("mw", 1.0)
    dm += f.get("dm", 0.0); mt *= f.get("mt", 1.0); dz += f.get("dz", 0.0)
    rest = S.LEVELS[f.get("level", 0)]
    orig_main, orig_set = RH.main, E.setting

    def main(args):
        args = list(args)
        args[args.index("--timeout") + 1] = "40"
        args = [("RUN_S=40") if x == "RUN_S=20" else x for x in args]
        return orig_main(args)
    RH.main, E.setting = main, (lambda c_, s_: P)
    try:
        laps, ok, amp = E.sim((c, 1.20, rest, (k0, fr, mw), dm, mt, dz, seed + 1000 * rep))
    finally:
        RH.main, E.setting = orig_main, orig_set
    json.dump(dict(fault=fault, j=j, rep=rep, laps=laps, ok=ok), open(os.path.join(d, "res.json"), "w", encoding="utf-8"), ensure_ascii=False)
    return fault, j, rep, ok, len(laps)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(f, j, r) for f in FAULTS for j in range(10) for r in range(3)]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        for r in ex.map(run, jobs, chunksize=2):
            print(r, flush=True)
