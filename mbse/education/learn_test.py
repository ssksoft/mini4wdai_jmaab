"""v6 (learns the ramp speed from 2.8) vs v5 (ramp speed tuned beforehand), N laps, 10 cars, optional start variants.
env: LAPS (30), CURVE (factor on the tuned curve/crossing limits, 1.0), VARIANTS (0: usual start only; 1: 28 start variants)"""
import os, sys, json, tempfile, csv
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim"))
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
H = ("3.7:1", "19mmベアリング", "肉抜き -8g")
LAPS = int(os.environ.get("LAPS", "30"))
CURVE = float(os.environ.get("CURVE", "1.0"))
TAG = os.environ.get("TAG", "lt")
EXTRA = {}
LAYOUT = None                       # layout string for m4wd_mj (None: the usual course)


def run(a):
    ctrl, piece, lane, rev, j = a
    import race_endurance as E, race_spec as S, run_headless as RH, m4wd_mj as MJ
    MJ.LAYOUT = LAYOUT or "LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R"
    MJ.START_PIECE, MJ.LANE_OFFSET, MJ._COURSE = piece, 0.0585 * lane, None
    C = MJ.course()
    if rev:
        C["fin_f"], C["fin_l"] = -C["fin_f"], -C["fin_l"]
    d = os.path.join(OUTD, TAG, "%s_%d_%d_%d_%d" % (ctrl[:7], piece, lane, rev, j))
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    E.CONTROLLER, E.LAPS = ctrl, LAPS
    c = S.combo(H)
    P = E.setting(c, 1.20)
    for k in ("V_OUT", "V_X", "V_IN"):
        P[k] = round(P[k] * CURVE, 3)
    P["V_TARGET"] = 3.0
    P.update(EXTRA)
    P["OUT"] = os.path.join(d, "ctrl.csv")
    T = str(4 + 3.0 * LAPS)
    orig_main, orig_set = RH.main, E.setting

    def main(args):
        args = list(args)
        args[args.index("--timeout") + 1] = T
        args = [("RUN_S=" + T) if x == "RUN_S=20" else x for x in args]
        return orig_main(args)
    RH.main, E.setting = main, (lambda c_, s_: P)
    try:
        laps, ok, _ = E.sim((c, 1.20, S.LEVELS[0]) + E.scenarios()[j])
    finally:
        RH.main, E.setting = orig_main, orig_set
    vr = []
    if ctrl.startswith("real_v6"):
        last = None
        for r in csv.DictReader(open(P["OUT"])):
            if r["v_ramp"] != last:
                vr.append(float(r["v_ramp"]))
                last = r["v_ramp"]
    return a, laps, ok, vr


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    if os.environ.get("VARIANTS") == "1":
        V = [(p, ln, rv) for rv in (False, True) for p in (8, 7, 9, 11, 0, 3, 5) for ln in (1, -1)]
    else:
        V = [(8, 1, False)]
    ctrls = os.environ.get("CTRLS", "real_v5_loc.py,real_v6_learn.py").split(",")
    jobs = [(c,) + v + (j,) for c in ctrls for v in V for j in range(10)]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        R = list(ex.map(run, jobs))
    json.dump(R, open(os.path.join(RES, TAG + ".json"), "w"))
    for c in ctrls:
        rs = [r for r in R if r[0][0] == c]
        fin = [r for r in rs if r[2]]
        tail = [x for r in fin for x in r[1][LAPS // 2:]]
        print("%s  finished %d/%d  total %.2f s  late laps %.3f s" % (c, len(fin), len(rs),
              sum(sum(r[1]) for r in fin) / max(1, len(fin)), sum(tail) / max(1, len(tail))))
        for r in rs[:10]:
            print("   ", r[0][1:], "ok" if r[2] else "OUT after %d laps" % len(r[1]), " ".join("%.2f" % x for x in r[3]))
