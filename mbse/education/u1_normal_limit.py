"""U1 (5b): the ordinary Mini 4WD tuned to the limit, and how often it finishes.
Ordinary car as in u1_vs_normal.py (motor always on, 9 g lighter than the AI car), now with every knob the simulator has
for commercial parts:
  battery   ニッケル水素 1900mAh / LiPo 300mAh / LiPo 600mAh
  motor     0.25 .. 0.80 (x Mach-Dash PRO speed constant; stands for picking a motor and gear)
  rollers   13mmプラ / 13mmベアリング / 19mmベアリング
  body      標準 / 肉抜き -8g
  brake     brake sponge, 0 .. 1.0 g while on a slope (assumed model, see u1_vs_normal.py)
  COM       0 .. 4 mm lower (weights placed low, low-profile parts)
Mass dampers are not modelled.
STAGE (env):
  search   per course, 300 random settings x 8 runs (the same 8 start/car pairs for all settings)
  refine   the most promising 40 settings per course, all starts x 10 cars (80 runs; flat course 40)
  confirm  for each finish-rate target, the fastest refined setting, on 10 cars not used for tuning; the AI as well
  report   print the tables from results/normal_limit_*.json"""
import os, sys, json, random, statistics as st
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import u1_vs_normal as V

RES = V.RES
N_SET = int(os.environ.get("N_SET", "300"))
BATS = ("ニッケル水素 1900mAh", "LiPo 300mAh", "LiPo 600mAh")
ROLLERS = ("13mmプラ", "13mmベアリング", "19mmベアリング")
BODIES = ("標準", "肉抜き -8g")
TARGETS = (1.0, 0.95, 0.9, 0.8, 0.7)
AI_SHOW = ("AI 学習・慎重", "AI 学習・強気", "AI 固定 4.0")


def path(stage):
    return os.path.join(RES, "normal_limit_%s.json" % stage)


def settings(course):
    rnd = random.Random("limit/" + course)
    S = []
    for i in range(N_SET):
        S.append(dict(id=i, bat=rnd.choice(BATS), roller=rnd.choice(ROLLERS), body=rnd.choice(BODIES),
                      motor=round(rnd.uniform(0.25, 0.80), 3), brake=round(rnd.uniform(0.0, 1.0), 2),
                      dz=round(-rnd.uniform(0.0, 0.004), 4)))
    return S


def job(course, s, p, ln, rv, j, scen=0):
    hw = dict(bat=s["bat"], roller=s["roller"], body=s["body"], dz=s["dz"], id=s["id"])
    if scen:
        hw["scen"] = 1
    return ("普通の車", course, p, ln, rv, j, 0, s["motor"], s["brake"], hw)


def full_starts(course):
    return V.starts(course, True)


def table(R):
    """(course, id) -> (finished, runs, median 10-lap time)"""
    T = {}
    for co in V.COURSES:
        ids = {r[0][9]["id"] for r in R if r[0][1] == co}
        for i in ids:
            T[(co, i)] = V.summary(R, lambda a: a[1] == co and a[9]["id"] == i)
    return T


def describe(s):
    return "%s / モーター x%.3f / %s / %s / ブレーキ %.2f g / 重心 %.1f mm 低く" % (
        s["bat"], s["motor"], s["roller"], s["body"], s["brake"], -s["dz"] * 1000)


def best_for(T, co, target):
    c = [(med, i, n, tot) for (k, i), (n, tot, med) in T.items() if k == co and tot and n / tot >= target - 1e-9]
    return min(c) if c else None


if __name__ == "__main__":
    stage = os.environ.get("STAGE", "report")
    if stage == "search":
        jobs = []
        for co in V.COURSES:
            rnd = random.Random("pairs/" + co)
            pairs = [(rnd.choice(full_starts(co)), rnd.randrange(10)) for _ in range(8)]
            for s in settings(co):
                jobs += [job(co, s, p, ln, rv, j) for (p, ln, rv), j in pairs]
        json.dump(V.pmap(jobs), open(path("search"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "refine":
        T = table(json.load(open(path("search"), encoding="utf-8")))
        jobs = []
        for co in V.COURSES:
            S = {s["id"]: s for s in settings(co)}
            rows = [(n, med, i) for (k, i), (n, tot, med) in T.items() if k == co and n >= 6]
            pick = [i for _, _, i in sorted([r for r in rows if r[0] == 8], key=lambda r: r[1])[:25]]
            pick += [i for _, _, i in sorted([r for r in rows if r[0] == 7], key=lambda r: r[1])[:10]]
            pick += [i for _, _, i in sorted([r for r in rows if r[0] == 6], key=lambda r: r[1])[:5]]
            for i in pick:
                jobs += [job(co, S[i], p, ln, rv, j) for (p, ln, rv) in full_starts(co) for j in range(10)]
        json.dump(V.pmap(jobs), open(path("refine"), "w", encoding="utf-8"), ensure_ascii=False)
    elif stage == "confirm":
        T = table(json.load(open(path("refine"), encoding="utf-8")))
        jobs = []
        for co in V.COURSES:
            S = {s["id"]: s for s in settings(co)}
            for i in sorted({b[1] for b in (best_for(T, co, t) for t in TARGETS) if b}):
                jobs += [job(co, S[i], p, ln, rv, j, scen=1) for (p, ln, rv) in full_starts(co) for j in range(10)]
            for w in AI_SHOW:
                jobs += [(w, co, p, ln, rv, j, 0, 0.0, 0.0, dict(scen=1, id=w)) for (p, ln, rv) in full_starts(co)
                         for j in range(10)]
        json.dump(V.pmap(jobs), open(path("confirm"), "w", encoding="utf-8"), ensure_ascii=False)
    # ---- report
    if os.path.exists(path("refine")):
        T = table(json.load(open(path("refine"), encoding="utf-8")))
        C = json.load(open(path("confirm"), encoding="utf-8")) if os.path.exists(path("confirm")) else []
        for co in V.COURSES:
            S = {s["id"]: s for s in settings(co)}
            print("\n== %s（調整に使った車で完走 / 10周の中央値 → 調整に使っていない車での確認）" % co)
            for t in TARGETS:
                b = best_for(T, co, t)
                if not b:
                    print("  完走 %3d%% 以上: なし" % (t * 100))
                    continue
                med, i, n, tot = b
                cn, ctot, cmed = V.summary(C, lambda a: a[0] == "普通の車" and a[1] == co and a[9]["id"] == i)
                print("  完走 %3d%% 以上: %2d/%d %6.2f s → %s   %s" % (t * 100, n, tot, med,
                      "%2d/%d %6.2f s" % (cn, ctot, cmed) if ctot and cmed else ("%d/%d" % (cn, ctot) if ctot else "-"),
                      describe(S[i])))
            for w in AI_SHOW:
                cn, ctot, cmed = V.summary(C, lambda a: a[0] == w and a[1] == co)
                if ctot:
                    print("  %-14s 調整に使っていない車: %2d/%d %s" % (w, cn, ctot, "%6.2f s" % cmed if cmed else "-"))
