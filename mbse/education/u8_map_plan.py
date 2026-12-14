"""U8: a controller that maps an unknown course, then plans its speeds - two ways of planning compared.
  A (table)  real_v7_map.py PLAN=table: limits from a small table tuned beforehand on training courses + a point-mass
             braking model, all on the car.
  B (pc)     real_v7_map.py PLAN=pc: the map goes to a PC, which rebuilds the course from it and tunes a limit per curve
             and per lane-change zone by simulating its own cars (not the test car) on the rebuilt course.
Both drive the same first two laps (mapping at V_MAP).  Reference: real_v6_learn.py (cautious strategy of u1_newcourse).
Courses: ovals and rectangles of the parts in parts_manifest.json with one lane change, drawn at random; training and
test courses do not overlap; 長円A and 長円B are test courses too.  Hardware as learn_test.py, 10 laps.
STAGE (env):
  table   tune the table (T_OUT, T_IN, T_RAMP_C, T_RAMP_S, T_X, T_STR) on the training courses with the training cars
  maps    test courses, method A; every run writes its map
  plan    the PC plans for every different map (B)
  race    test courses, method B and v6
  report  tables from results/u8_*.json"""
import os, sys, json, math, random, tempfile, statistics as st
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "generator"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "MiniAI_PySim", "controllers"))
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
RUNS = os.path.join(HERE, "runs", "u8")
MAPS, PLANS = os.path.join(RUNS, "maps"), os.path.join(RES, "u8_plans")
H = ("3.7:1", "19mmベアリング", "肉抜き -8g")
LAPS = int(os.environ.get("LAPS", "10"))
V6 = dict(VR0=2.8, VR_UP=0.25)
TABLE0 = dict(T_OUT=4.7, T_IN=4.0, T_RAMP_C=4.0, T_RAMP_S=4.0, T_X=4.2)


# ------------------------------------------------------------------ courses
def closes(lay):
    import layout_preview as LP
    man = json.load(open(os.path.join(ROOT, "3dsim", "mini4wd_course", "fbx", "parts_manifest.json")))
    _, T = LP.build(man, lay.split(","))
    return math.hypot(T[0], T[1]) < 0.5 and abs((T[3] + 180.0) % 360.0 - 180.0) < 0.1


def all_layouts():
    L = []
    for a in range(4):
        for b in range(4):
            L.append(",".join(["LC_UP", "LC_DOWN"] + ["S"] * b + ["R"] * 4 + ["S"] * (a + b + 2) + ["R"] * 4 + ["S"] * a))
            for k in (1, 2, 3):
                L.append(",".join(["LC_UP", "LC_DOWN"] + ["S"] * b + ["R"] * 2 + ["S"] * k + ["R"] * 2 + ["S"] * (a + b + 2)
                                  + ["R"] * 2 + ["S"] * k + ["R"] * 2 + ["S"] * a))
    return [x for x in L if x]


USUAL = "LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R"
OVAL_A = "LC_UP,LC_DOWN,S,R,R,R,R,S,S,S,S,R,R,R,R,S"
OVAL_B = "LC_UP,LC_DOWN,S,S,R,R,R,R,S,S,S,S,R,R,R,R"


def split():
    L = [x for x in all_layouts() if x not in (USUAL, OVAL_A, OVAL_B)]
    rnd = random.Random(8)
    rnd.shuffle(L)
    return [USUAL] + L[:6], [OVAL_A, OVAL_B] + L[6:18]


def name(lay):
    t = lay.split(",")[2:]
    kind = "長円" if "R,R,R,R" in lay else "四角"
    return {USUAL: "いつものコース", OVAL_A: "長円A", OVAL_B: "長円B"}.get(lay, "%s %s" % (kind, "".join(
        x for x in ",".join(t).replace("R,R,R,R", "U").replace("R,R", "C").split(","))))


def starts(lay):
    """two straight pieces (placed index = layout index + 1: the bridge is placed after the first piece), both lanes"""
    t = lay.split(",")
    s = [i + 1 for i, x in enumerate(t) if x == "S"]
    ps = [s[len(s) // 2], s[-1]] if len(s) > 1 else s
    return [(p, ln) for p in ps for ln in (1, -1)]


def cars(which):
    import race_endurance as E
    if which == "test":
        return E.scenarios()
    rnd = random.Random({"train": 77, "pc": 123}[which])
    return [(rnd.choice(E.CARS), rnd.gauss(0, 0.001), rnd.gauss(1, 0.04), rnd.gauss(0, 0.0015), 9000 + i) for i in range(10)]


# ------------------------------------------------------------------ one run
def run(a):
    """a = dict(ctrl, lay, piece, lane, cars, j, params, laps, tag) -> (a, laps, finished, map or None)"""
    import race_endurance as E, race_spec as S, run_headless as RH, m4wd_mj as MJ
    MJ.LAYOUT = a["lay"]
    MJ.START_PIECE, MJ.LANE_OFFSET, MJ._COURSE = a["piece"], 0.0585 * a["lane"], None
    MJ.course()
    d = os.path.join(RUNS, "w%d" % os.getpid())
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    laps_n = a.get("laps", LAPS)
    E.CONTROLLER, E.LAPS = a["ctrl"], laps_n
    c = S.combo(H)
    P = E.setting(c, 1.20)
    P["V_TARGET"] = 3.0
    P.update(a.get("params", {}))
    mp = None
    if a["ctrl"].startswith("real_v7"):
        mp = os.path.join(d, "map.json")
        if os.path.exists(mp):
            os.remove(mp)
        P["MAP_OUT"] = mp
    T = 4 + 3.0 * laps_n
    orig_main, orig_set = RH.main, E.setting

    def main(args):
        args = list(args)
        args[args.index("--timeout") + 1] = str(T)
        args = [("RUN_S=%s" % T) if x == "RUN_S=20" else x for x in args]
        return orig_main(args)
    RH.main, E.setting = main, (lambda c_, s_: P)
    try:
        car, dm, mt, dz, seed = cars(a["cars"])[a["j"]]
        laps, ok, _ = E.sim((c, 1.20, S.LEVELS[0], car, dm, mt, dz, seed))
    finally:
        RH.main, E.setting = orig_main, orig_set
    m = json.load(open(mp)) if mp and os.path.exists(mp) else None
    return a, laps, ok, m


def pmap(jobs, chunk=1):
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        return list(ex.map(run, jobs, chunksize=chunk))


def path(stage):
    return os.path.join(RES, "u8_%s.json" % stage)


# ------------------------------------------------------------------ table (method A)
TABLE_START = dict(T_OUT=4.2, T_IN=3.3, T_RAMP_C=3.55, T_RAMP_S=2.7, T_X=3.8, T_STR=4.6)
TABLE_NEED = 0.95


def score(R):
    """(finish rate, mean 10-lap time of the finished runs)"""
    f = [sum(r[1]) for r in R if r[2]]
    return len(f) / len(R), (st.mean(f) if f else 99.0)


def tune_table(start=None, out="table", steps=(0.3, 0.3, 0.15, 0.15, 0.15, 0.1)):
    tr, _ = split()
    start = dict(start or TABLE_START)
    base = [dict(ctrl="real_v7_map.py", lay=lay, piece=p, lane=ln, cars="train", j=j)
            for lay in tr for (p, ln) in starts(lay) for j in range(2)]
    cur, hist = dict(start), []

    def batch(cands):
        jobs = [dict(b, params=dict(c), cand=k) for k, c in enumerate(cands) for b in base]
        R = pmap(jobs, chunk=2)
        return [score([r for r in R if r[0]["cand"] == k]) for k in range(len(cands))]
    cs = batch([cur])[0]
    hist.append((dict(cur), cs))
    print("start", cur, cs, flush=True)
    for step in steps:
        cands = []
        for k in start:
            for sgn in (1, -1):
                c = dict(cur)
                c[k] = round(c[k] + sgn * step, 3)
                cands.append(c)
        sc = batch(cands)
        ok = [(t, c, (f, t)) for c, (f, t) in zip(cands, sc) if f >= TABLE_NEED]
        if cs[0] >= TABLE_NEED:
            better = [x for x in ok if x[0] < cs[1] - 0.02]
            if better:
                t, cur, cs = min(better, key=lambda x: x[0])
        else:                                             # not safe yet: the candidate that finishes most often
            n = max(range(len(cands)), key=lambda n: (sc[n][0], -sc[n][1]))
            if sc[n][0] > cs[0]:
                cur, cs = cands[n], sc[n]
        hist.append((dict(cur), cs))
        print("step", step, cur, cs, flush=True)
    json.dump(dict(table=cur, score=cs, history=hist), open(path(out), "w", encoding="utf-8"), ensure_ascii=False)
    return cur


def table(which="table"):
    return json.load(open(path(which), encoding="utf-8"))["table"]


def fine_start():
    """the finer table, starting from the tuned base table: new classes begin at the value of their base class"""
    t = table()
    return dict(t, T_OUT90=t["T_OUT"], T_IN90=t["T_IN"], T_OUT_L=t["T_OUT"], T_IN_L=t["T_IN"], T_STR_L=t["T_STR"])


# ------------------------------------------------------------------ PC (method B)
def map_dist(a, b):
    """rotation of b that best matches a (lists of units) -> (cost, rot); unit i of a <-> unit (i + rot) % n of b"""
    if len(a) != len(b):
        return 1e9, 0
    n, best = len(a), (1e9, 0)
    for rot in range(n):
        c = 0.0
        for i in range(n):
            u, v = a[i], b[(i + rot) % n]
            c += 10.0 * (u["sgn"] != v["sgn"]) + abs(u["ang"] - v["ang"]) / 45.0 + abs(u["L"] - v["L"])
            for k in ("ramp", "cross"):
                if (u[k] is None) != (v[k] is None):
                    c += 2.0
                elif u[k] is not None:
                    c += abs(u[k] - v[k])
        best = min(best, (c, rot))
    return best


def ref_maps():
    """the map a nominal PC car records on every course of the family (what the PC compares the car's map with)"""
    p = path("refmaps")
    if os.path.exists(p):
        return json.load(open(p, encoding="utf-8"))
    L = all_layouts()
    jobs = [dict(ctrl="real_v7_map.py", lay=lay, piece=starts(lay)[0][0], lane=1, cars="pc", j=0, laps=3,
                 params=dict(table())) for lay in L]
    R = {r[0]["lay"]: r[3]["units"] for r in pmap(jobs) if r[3]}
    json.dump(R, open(p, "w", encoding="utf-8"), ensure_ascii=False)
    return R


def match(units, refs):
    best = min((map_dist(units, ref) + (lay,) for lay, ref in refs.items()), key=lambda x: x[0])
    return best[2], best[1], best[0]


PC_CARS, PC_LAPS = 6, 5


def pc_plan(lay, ref):
    """tune one limit per curve and per lane-change zone on the rebuilt course with the PC's own cars"""
    import real_v7_map as V7
    tab = table()
    plan = V7.table_plan(ref, *(tab[k] for k in ("T_OUT", "T_IN", "T_RAMP_C", "T_RAMP_S", "T_X")), 0.5, 0.1, tab["T_STR"])
    d = os.path.join(RUNS, "pcplan")
    os.makedirs(d, exist_ok=True)
    st_ = starts(lay)
    base = [dict(ctrl="real_v7_map.py", lay=lay, piece=st_[k % len(st_)][0], lane=st_[k % len(st_)][1], cars="pc",
                 j=k, laps=PC_LAPS) for k in range(PC_CARS)]
    cnt = [0]

    def batch(plans):
        jobs = []
        for k, pl in enumerate(plans):
            cnt[0] += 1
            f = os.path.join(d, "%d_%d.json" % (abs(hash(lay)) % 10 ** 8, cnt[0]))
            json.dump(dict(units=ref, plan=pl), open(f, "w"))
            jobs += [dict(b, params=dict(tab, MAP_IN=f), cand=k) for b in base]
        R = pmap(jobs)
        return [score([r for r in R if r[0]["cand"] == k]) for k in range(len(plans))]

    def scaled(pl, s):
        return {k: [None if x is None else round(x * s, 3) for x in v] for k, v in pl.items()}
    cs = batch([plan])[0]
    tries = 0
    while cs[0] < 1.0 and tries < 6:                     # the table plan is not safe here: slow everything down
        plan = scaled(plan, 0.95)
        cs = batch([plan])[0]
        tries += 1
    keys = [(k, i) for k in ("vc", "vr", "vx", "vs") for i, x in enumerate(plan[k]) if x is not None]
    for step in (0.3, 0.3, 0.15, 0.15, 0.15):
        if cs[0] < 1.0:
            break
        cands = []
        for k, i in keys:
            c = json.loads(json.dumps(plan))
            c[k][i] = round(c[k][i] + step, 3)
            cands.append(c)
        sc = batch(cands)
        good = [(t, n) for n, (f, t) in enumerate(sc) if f >= 1.0 and t < cs[1] - 0.01]
        if not good:
            continue
        comb = json.loads(json.dumps(plan))
        for t, n in good:
            k, i = keys[n]
            comb[k][i] = cands[n][k][i]
        csc = batch([comb])[0] if len(good) > 1 else (0.0, 99.0)
        t1, n1 = min(good)
        if csc[0] >= 1.0 and csc[1] < t1:
            plan, cs = comb, csc
        else:
            plan, cs = cands[n1], sc[n1]
    return plan, cs


if __name__ == "__main__":
    stage = os.environ.get("STAGE", "report")
    tr, te = split()
    NCAR = int(os.environ.get("NCAR", "5"))
    test_jobs = [dict(lay=lay, piece=p, lane=ln, cars="test", j=j) for lay in te for (p, ln) in starts(lay) for j in range(NCAR)]
    if stage == "try":
        lay = os.environ.get("LAY", USUAL)
        tab = table(os.environ.get("TABLE", "table")) if os.path.exists(path("table")) else TABLE_START
        r = run(dict(ctrl="real_v7_map.py", lay=lay, piece=int(os.environ.get("PIECE", starts(lay)[0][0])),
                     lane=int(os.environ.get("LANE", "1")), cars=os.environ.get("CARS", "test"), j=int(os.environ.get("J", "0")),
                     params=dict(tab, OUT=os.path.join(RUNS, "try_ctrl.csv"))))
        print(r[2], len(r[1]), ["%.2f" % x for x in r[1]], round(sum(r[1]), 2))
        print(json.dumps(r[3], ensure_ascii=False)[:1500])
    elif stage == "table":
        tune_table()
    elif stage == "table2":                               # the finer table (more classes), tuned the same way
        tune_table(fine_start(), "table2", steps=(0.3, 0.3, 0.15, 0.15))
    elif stage == "race2":
        jobs = [dict(b, ctrl="real_v7_map.py", params=dict(table("table2"))) for b in test_jobs]
        json.dump(pmap(jobs), open(path("race_A2"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "signs":                                # logs of method A on the test courses (for the warning signs)
        d = os.path.join(RUNS, "signs")
        os.makedirs(d, exist_ok=True)
        jobs = [dict(b, ctrl="real_v7_map.py", params=dict(table(), OUT=os.path.join(d, "%d.csv" % n)), n=n)
                for n, b in enumerate(test_jobs)]
        json.dump(pmap(jobs), open(os.path.join(d, "runs.json"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "race3":                                # method A with the warning signs (both tables)
        for tab, out in (("table", "A_w"), ("table2", "A2_w")):
            jobs = [dict(b, ctrl="real_v7_map.py", params=dict(table(tab), WARN=1)) for b in test_jobs]
            json.dump(pmap(jobs), open(path("race_" + out), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "evaltrain":                            # where the tuned table fails on the training courses
        R = pmap([dict(ctrl="real_v7_map.py", lay=lay, piece=p, lane=ln, cars="train", j=j, params=dict(table()))
                  for lay in tr for (p, ln) in starts(lay) for j in range(2)])
        json.dump(R, open(os.path.join(RUNS, "evaltrain.json"), "w", encoding="utf-8"), ensure_ascii=False)
        for a, laps, ok, m in R:
            if not ok:
                print(name(a["lay"]), a["piece"], a["lane"], a["j"], "laps", len(laps), "map", m["key"] if m else None)
    elif stage == "maps":                                 # method A on the test courses (every run leaves its map)
        R = pmap([dict(b, ctrl="real_v7_map.py", params=dict(table())) for b in test_jobs])
        json.dump(R, open(path("race_A"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "plan":                                 # method B: the PC's side
        refs = ref_maps()
        R = json.load(open(path("race_A"), encoding="utf-8"))
        os.makedirs(PLANS, exist_ok=True)
        todo, matches = {}, []
        for a, laps, ok, m in R:
            if not m:
                matches.append((a, None, None, None))
                continue
            lay, rot, cost = match(m["units"], refs)
            matches.append((a, lay, rot, cost))
            todo.setdefault(lay, None)
        done = json.load(open(path("pcplans"), encoding="utf-8")) if os.path.exists(path("pcplans")) else {}
        for lay in todo:
            if lay not in done:
                plan, cs = pc_plan(lay, refs[lay])
                done[lay] = dict(plan=plan, score=cs)
                json.dump(done, open(path("pcplans"), "w", encoding="utf-8"), ensure_ascii=False)
                print("planned", name(lay), cs, flush=True)
        for (a, lay, rot, cost), (_, _, _, m) in zip(matches, R):     # the plan in the car's own unit order
            if lay is None:
                continue
            P = done[lay]["plan"]
            n = len(m["units"])
            mine = {k: [P[k][(i + rot) % n] for i in range(n)] for k in P}
            json.dump(dict(plan=mine, layout=lay, rot=rot, cost=cost), open(os.path.join(PLANS, m["key"] + ".json"), "w"))
        json.dump(matches, open(path("matches"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "race":
        jobs = [dict(b, ctrl="real_v7_map.py", params=dict(table(), PLAN="pc", PLAN_DIR=PLANS)) for b in test_jobs]
        json.dump(pmap(jobs), open(path("race_B"), "w", encoding="utf-8"), ensure_ascii=False)
        jobs = [dict(b, ctrl="real_v6_learn.py", params=dict(V6)) for b in test_jobs]
        json.dump(pmap(jobs), open(path("race_v6"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "margin":                               # method B with a margin: every PC limit lowered by MARGIN
        mg = float(os.environ.get("MARGIN", "0.15"))
        d = PLANS + "_m%g" % mg
        os.makedirs(d, exist_ok=True)
        for f in os.listdir(PLANS):
            P = json.load(open(os.path.join(PLANS, f)))
            P["plan"] = {k: [None if x is None else round(x - mg, 3) for x in v] for k, v in P["plan"].items()}
            json.dump(P, open(os.path.join(d, f), "w"))
        jobs = [dict(b, ctrl="real_v7_map.py", params=dict(table(), PLAN="pc", PLAN_DIR=d)) for b in test_jobs]
        json.dump(pmap(jobs), open(path("race_B%g" % mg), "w", encoding="utf-8"), ensure_ascii=False)
    # ---- report
    if os.path.exists(path("table")):
        T = json.load(open(path("table"), encoding="utf-8"))
        print("表（訓練コース %d 本で調整）: %s  完走 %.0f%%  平均 %.2f s" % (len(tr), T["table"], T["score"][0] * 100, T["score"][1]))
        if os.path.exists(path("table2")):
            T = json.load(open(path("table2"), encoding="utf-8"))
            print("区分を増やした表: %s  完走 %.0f%%  平均 %.2f s" % (T["table"], T["score"][0] * 100, T["score"][1]))
    races = [(k, path("race_" + k)) for k in os.environ.get("SHOW", "A,A_w,A2,A2_w,B,B0.3,v6").split(",")]
    races = [(k, json.load(open(p, encoding="utf-8"))) for k, p in races if os.path.exists(p)]
    if races:
        if os.path.exists(path("matches")):
            M = json.load(open(path("matches"), encoding="utf-8"))
            right = sum(1 for a, lay, rot, c in M if lay == a["lay"])
            print("PC がコースを正しく当てた: %d / %d" % (right, len(M)))
        label = {"A": "A 表＋簡単なモデル", "A2": "A 区分を増やした表", "A_w": "A＋兆候で減速", "A2_w": "A区分増＋兆候で減速", "B": "B 地図をPCへ", "B0.15": "B ゆとり0.15", "B0.3": "B ゆとり0.3",
                 "v6": "v6 学習・慎重"}
        print("\n%-24s" % "コース" + "".join("| %-22s" % label[k] for k, _ in races))
        tot = {k: [] for k, _ in races}
        for lay in te:
            cells = []
            for k, R in races:
                rs = [r for r in R if r[0]["lay"] == lay]
                tot[k] += rs
                f = [sum(r[1]) for r in rs if r[2]]
                cells.append("%2d/%d %6s" % (len(f), len(rs), "%.2f" % st.median(f) if f else "-"))
            print("%-24s" % name(lay) + "".join("| %-22s" % c for c in cells))
        cells = []
        for k, _ in races:
            f = [sum(r[1]) for r in tot[k] if r[2]]
            cells.append("%3d/%d %6s" % (len(f), len(tot[k]), "%.2f" % st.median(f) if f else "-"))
        print("%-24s" % "合計" + "".join("| %-22s" % c for c in cells))
        print("\n周ごとのラップタイム（完走した走行の中央値）")
        for k, R in races:
            f = [r[1] for r in R if r[2] and len(r[1]) == LAPS]
            print("  %-20s " % label[k] + " ".join("%.2f" % st.median(l[i] for l in f) for i in range(LAPS)) if f else "-")
