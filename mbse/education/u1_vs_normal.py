"""U1 (5): when does the controlled car (Mini 4WD AI) beat an ordinary Mini 4WD?
Ordinary car: controllers/no_control.py (motor always on), 9 g lighter (no XIAO, board, wiring; headless_manual.md).
Its only knobs are the ones a normal racer has:
  - motor: a factor on the motor speed constant (1.00 = Mach-Dash PRO, 0.86 = Hyper-Dash PRO, lower = slower motor or
    lower gear; a stand-in for picking a motor and gear),
  - brake sponge: a constant deceleration (in g) while the car is on a slope (pitch over 4 degrees).  An assumed model;
    real brakes touch mostly where the slope starts and ends.
The controlled car is real_v6_learn.py with the strategies of u1_newcourse.py.  Both use the hardware of learn_test.py
(Mach-Dash PRO frame of race_spec: LiPo 300mAh, 3.7:1, 19 mm bearings, lightened body), 10 laps.
STAGE (env):
  sweep  ordinary car, motor 0.30..0.70 x brake 0 / 0.25 / 0.5 g, 3 courses, full charge, 4 starts x 5 cars
  check  the best ordinary settings and the AI on 3 courses, 8 starts x 10 cars (as u1_newcourse.py)
  charge usual course, 4 battery levels (full -> low), ordinary car tuned at full charge vs AI, 4 starts x 10 cars
  flat   a flat course without the lane change (no ramp): ordinary car (motor 0.50..0.70, no brake) vs AI, 4 starts x 10 cars.
         "AI 坂なし用" is real_v6_learn.py with the ramp speed set out of the way (not tuned for this course)
  report print the tables from results/vs_normal_*.json"""
import os, sys, json, tempfile, statistics as st
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs", "vs_normal")
LAPS = 10
H = ("3.7:1", "19mmベアリング", "肉抜き -8g")
LIGHTER = 0.009                       # XIAO + board + wiring [kg]
SLOPE_SIN = 0.07                      # sin(4 deg)
LAYOUTS = {   # as u1_newcourse.py
    "いつものコース": ("LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R", (8, 0)),
    "長円A": ("LC_UP,LC_DOWN,S,R,R,R,R,S,S,S,S,R,R,R,R,S", (9, 16)),
    "長円B": ("LC_UP,LC_DOWN,S,S,R,R,R,R,S,S,S,S,R,R,R,R", (10, 3)),
}
AI = {   # as u1_newcourse.py
    "AI 学習・慎重": dict(VR0=2.8, VR_UP=0.25),
    "AI 学習・強気": dict(VR0=3.6, VR_UP=0.25, HOLD_G=1.0, WARN_G=2.5),
    "AI 固定 4.0": dict(VR0=4.0, VR_UP=0.0, VR_DOWN=0.0),
}
FLAT = {"平ら（坂なし）": ("S,S,R,R,R,R,S,S,R,R,R,R", (0, 6))}
COURSES = dict(LAYOUTS, **FLAT)
AI_FLAT = {"AI 坂なし用": dict(VR0=6.0, VR_UP=0.0, VR_DOWN=0.0, VR_MAX=6.0, V_TARGET=0.0)}
MOTORS_FLAT = [round(0.50 + 0.025 * i, 3) for i in range(9)]
MOTORS = [round(0.30 + 0.025 * i, 3) for i in range(17)]   # 0.30 .. 0.70 (with LiPo, 0.40 and up flies off without brakes)
BRAKES = (0.0, 0.25, 0.5)


def run(a):
    """a = (who, course, piece, lane, rev, car, level, motor, brake[, hw]) -> (a, laps, finished)
    hw (optional dict, see u1_normal_limit.py): bat, roller, body (names in race_endurance), dz (COM height change [m]),
    scen (1: the 10 extra cars of extra_scenarios() instead of race_endurance.scenarios())"""
    who, course, piece, lane, rev, j, li, mf, br = a[:9]
    hw = a[9] if len(a) > 9 else {}
    import race_endurance as E, race_spec as S, run_headless as RH, m4wd_mj as MJ, sil_core
    MJ.LAYOUT = COURSES[course][0]
    MJ.START_PIECE, MJ.LANE_OFFSET, MJ._COURSE = piece, 0.0585 * lane, None
    C = MJ.course()
    if rev:
        C["fin_f"], C["fin_l"] = -C["fin_f"], -C["fin_l"]
    d = os.path.join(OUTD, "%d" % os.getpid())
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    normal = who == "普通の車"
    E.CONTROLLER = "no_control.py" if normal else "real_v6_learn.py"
    E.LAPS = LAPS
    c = S.combo(H)
    if normal:
        E.MOTOR["m%.3f" % mf] = mf
        c = ("m%.3f" % mf,) + c[1:]
    c = (c[0], c[1], hw.get("bat", c[2]), hw.get("roller", c[3]), hw.get("body", c[4]))
    P = E.setting(c, 1.20)
    P["V_TARGET"] = 3.0
    if not normal:
        P.update(dict(AI, **AI_FLAT)[who])
    T = str(4 + 3.0 * LAPS)
    orig_main, orig_set, orig_step = RH.main, E.setting, sil_core.PyCar.step

    def main(args):
        args = list(args)
        args[args.index("--timeout") + 1] = T
        return orig_main(args)

    def step(self, dt, R, v, vf, grounded):
        acc = orig_step(self, dt, R, v, vf, grounded)
        if grounded and vf > 0.05 and abs(R[2][0]) > SLOPE_SIN:
            acc -= br * 9.81
        return acc
    RH.main, E.setting = main, (lambda c_, s_: P)
    if br > 0:
        sil_core.PyCar.step = step
    try:
        car, dm, mt, dz, seed = (extra_scenarios() if hw.get("scen") else E.scenarios())[j]
        laps, ok, _ = E.sim((c, 1.20, E.BATT[c[2]][0][li], car, dm - (LIGHTER if normal else 0.0), mt,
                             dz + hw.get("dz", 0.0), seed))
    finally:
        RH.main, E.setting, sil_core.PyCar.step = orig_main, orig_set, orig_step
    return list(a), laps, ok


def extra_scenarios():
    """10 more cars drawn like race_endurance.scenarios(), for checking settings tuned on the usual 10"""
    import random, race_endurance as E
    rnd = random.Random(77)
    return [(rnd.choice(E.CARS), rnd.gauss(0, 0.001), rnd.gauss(1, 0.04), rnd.gauss(0, 0.0015), 9000 + i) for i in range(10)]


def starts(course, full):
    ps = COURSES[course][1] if full else COURSES[course][1][:1]
    return [(p, ln, rv) for p in ps for ln in (1, -1) for rv in (False, True)]


def summary(R, key):
    rs = [r for r in R if key(r[0])]
    f = [sum(r[1]) for r in rs if r[2]]
    return len(f), len(rs), (st.median(f) if f else None)


def label(m, b):
    return "普通の車 モーター x%.3f ブレーキ %.2f g" % (m, b)


def best_normal(R, course, need):
    """fastest ordinary setting (median 10-lap time) among those finishing at least `need`"""
    best = None
    for m in MOTORS:
        for b in BRAKES:
            n, tot, med = summary(R, lambda a: a[0] == "普通の車" and a[1] == course and a[7] == m and a[8] == b)
            if tot and n / tot >= need and (best is None or med < best[2]):
                best = (m, b, med, n, tot)
    return best


def pmap(jobs):
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        return list(ex.map(run, jobs, chunksize=2))


def path(stage):
    return os.path.join(RES, "vs_normal_%s.json" % stage)


NEED = float(os.environ.get("NEED", "0.9"))      # finish rate an ordinary setting must reach to count

if __name__ == "__main__":
    stage = os.environ.get("STAGE", "report")
    if stage == "sweep":
        jobs = [("普通の車", co, p, ln, rv, j, 0, m, b) for co in LAYOUTS for (p, ln, rv) in starts(co, False)
                for j in range(5) for m in MOTORS for b in BRAKES]
        json.dump(pmap(jobs), open(path("sweep"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "check":
        SW = json.load(open(path("sweep"), encoding="utf-8"))
        jobs = []
        for co in LAYOUTS:
            picks = {(x[0], x[1]) for x in (best_normal(SW, co, NEED), best_normal(SW, co, 1.0)) if x}
            for m, b in picks:
                jobs += [("普通の車", co, p, ln, rv, j, 0, m, b) for (p, ln, rv) in starts(co, True) for j in range(10)]
            jobs += [(w, co, p, ln, rv, j, 0, 0.0, 0.0) for w in AI for (p, ln, rv) in starts(co, True) for j in range(10)]
        # ordinary settings tuned on the usual course, raced on the day-of courses
        u = best_normal(SW, "いつものコース", NEED)
        for co in ("長円A", "長円B"):
            jobs += [("普通の車", co, p, ln, rv, j, 0, u[0], u[1]) for (p, ln, rv) in starts(co, True) for j in range(10)]
        R = pmap(sorted(set(tuple(x) for x in jobs)))
        json.dump(R, open(path("check"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "charge":
        CH = json.load(open(path("check"), encoding="utf-8"))
        SW = json.load(open(path("sweep"), encoding="utf-8"))
        u = best_normal(SW, "いつものコース", NEED)
        jobs = [("普通の車", "いつものコース", p, ln, rv, j, li, u[0], u[1]) for li in range(4)
                for (p, ln, rv) in starts("いつものコース", False) for j in range(10)]
        jobs += [(w, "いつものコース", p, ln, rv, j, li, 0.0, 0.0) for w in AI for li in range(4)
                 for (p, ln, rv) in starts("いつものコース", False) for j in range(10)]
        json.dump(pmap(jobs), open(path("charge"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "flat":
        co = list(FLAT)[0]
        jobs = [("普通の車", co, p, ln, rv, j, 0, m, 0.0) for m in MOTORS_FLAT for (p, ln, rv) in starts(co, False) for j in range(10)]
        jobs += [(w, co, p, ln, rv, j, 0, 0.0, 0.0) for w in list(AI) + list(AI_FLAT) for (p, ln, rv) in starts(co, False)
                 for j in range(10)]
        json.dump(pmap(jobs), open(path("flat"), "w", encoding="utf-8"), ensure_ascii=False)
    # ---- report
    if os.path.exists(path("sweep")):
        SW = json.load(open(path("sweep"), encoding="utf-8"))
        print("== 普通の車の調整（満充電、4スタート x 5台、10周の中央値）")
        for co in LAYOUTS:
            print(co)
            for b in BRAKES:
                cells = []
                for m in MOTORS:
                    n, tot, med = summary(SW, lambda a: a[0] == "普通の車" and a[1] == co and a[7] == m and a[8] == b)
                    cells.append("%2d/%d %5s" % (n, tot, "%.1f" % med if med else "-"))
                print("  ブレーキ %.2f g: " % b + " | ".join("x%.3f %s" % (m, c) for m, c in zip(MOTORS, cells)))
    if os.path.exists(path("check")):
        CH = json.load(open(path("check"), encoding="utf-8"))
        SW = json.load(open(path("sweep"), encoding="utf-8"))
        print("\n== 3コース（満充電、8スタート x 10台）完走 / 10周の中央値")
        u = best_normal(SW, "いつものコース", NEED)
        for co in LAYOUTS:
            print(co)
            seen = sorted({(a[7], a[8]) for a, _, _ in CH if a[0] == "普通の車" and a[1] == co})
            for m, b in seen:
                n, tot, med = summary(CH, lambda a: a[0] == "普通の車" and a[1] == co and a[7] == m and a[8] == b)
                tag = "（いつものコースで調整）" if (m, b) == (u[0], u[1]) else ""
                print("  %-36s %2d/%d  %s %s" % (label(m, b), n, tot, "%.2f s" % med if med else "-", tag))
            for w in AI:
                n, tot, med = summary(CH, lambda a: a[0] == w and a[1] == co)
                print("  %-36s %2d/%d  %s" % (w, n, tot, "%.2f s" % med if med else "-"))
    if os.path.exists(path("charge")):
        CG = json.load(open(path("charge"), encoding="utf-8"))
        print("\n== 電池の残り（いつものコース、4スタート x 10台）完走 / 10周の中央値。左が満充電")
        whos = sorted({(a[0], a[7], a[8]) for a, _, _ in CG}, key=lambda x: x[0] != "普通の車")
        for w, m, b in whos:
            cells = []
            for li in range(4):
                n, tot, med = summary(CG, lambda a: a[0] == w and a[6] == li)
                cells.append("%2d/%d %s" % (n, tot, "%.2f s" % med if med else "  -   "))
            print("  %-36s " % (label(m, b) if w == "普通の車" else w) + " | ".join(cells))
    if os.path.exists(path("flat")):
        FL = json.load(open(path("flat"), encoding="utf-8"))
        print("\n== 平らなコース（坂なし、満充電、4スタート x 10台）完走 / 10周の中央値")
        for m in MOTORS_FLAT:
            n, tot, med = summary(FL, lambda a: a[0] == "普通の車" and a[7] == m)
            print("  %-36s %2d/%d  %s" % (label(m, 0.0), n, tot, "%.2f s" % med if med else "-"))
        for w in list(AI) + list(AI_FLAT):
            n, tot, med = summary(FL, lambda a: a[0] == w)
            print("  %-36s %2d/%d  %s" % (w, n, tot, "%.2f s" % med if med else "-"))
