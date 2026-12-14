# -*- coding: utf-8 -*-
"""Unit 10: dedicated design for every competition's rules, or one platform whose variants absorb the rule changes?

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/education/u10_platform_trade.py      (a few seconds, no simulator needed)

Strategies
  A dedicated : every module is made for the rules of that competition (fastest, but reusable only when the same rule
                value comes back).
  B platform  : general modules (power for 3.2 V and 4.3 V, map-based localisation with stored maps, a framework for the
                race modes, a parametric course generator for the simulator, a portable electronics carrier).  They are
                built before the rules are known; a competition then needs only its variant (chassis, mode, course check).
                General parts cost some speed (carrier mass, less exact limits).
  C platform + race build : B, plus a few days per competition to specialise where it pays (strip the carrier, tune
                every spot by hand), which wins most of the speed back.

Every competition: rules drawn from the 2024-2026 history (each rule keeps its last value with probability KEEP, else
is drawn from the history).  Effort needed vs capacity -> readiness; readiness and speed -> chance to beat the best rival.

All efforts (person-days), the capacity, the speed costs of general parts and the rival model are ASSUMED, not measured,
except the speed cost of mass (sensitivity.csv: +15 g -> +0.25 s on 7.9 s, 0.21 %/g).
Change them in the tables below and see whether the decision changes: that is the point of the exercise.
"""
import itertools
import math
import random
import statistics as st
import sys

# ---------------------------------------------------------------- rules (history, rule_change_impact.md)
HISTORY = [  # format, course, power, motor
    ("knockout_1lap", "aift_bank_bump", "nimh32", "supplied"),      # FSS2024
    ("lap_ratio", "aift_long_jump", "nimh32", "pro_ok"),             # Himaken2025
    ("precision_obstacle", "aift", "nimh32", "pro_ok"),              # GAT2025
    ("precision", "aift", "nimh32", "pro_ok"),                       # FSS2025
    ("endurance_3min", "aift", "nimh32", "pro_ok"),                  # GAT2026
    ("endurance_3min", "aift", "li43", "fa130_only"),                # FSS2026
]
KEEP = 0.5                       # chance that a rule keeps its last value at the next competition
START = ("time_attack", "oval_home", "nimh32", "pro_ok")             # what this project has now (built, verified)

# ---------------------------------------------------------------- efforts [person-days] (assumed)
VERIFY_SPEC, VERIFY_GEN_ONCE, VERIFY_GEN_VAR = 1.5, 1.6, 1.2          # build x this = build + verification
MODE = dict(time_attack=2, endurance_3min=3, precision=6, precision_obstacle=7, lap_ratio=3, knockout_1lap=2)
SPEC = dict(body=5, power=2, loc=3, sim=6)          # dedicated: per new chassis, battery, course, course (simulator)
GEN_ONCE = dict(carrier=3, power=3, loc=12, mode=4, sim=10)          # platform core, built once
GEN_VAR = dict(body=4, loc=1, mode=0.6, sim=1.5)    # platform: per new chassis / course; mode = this x MODE
REUSE = 0.5                      # re-check of a module built for an earlier competition with the same rule value
TUNE = 3                         # tuning for every competition (all strategies)
RACE_BUILD = 2                   # strategy C: specialising per competition

# ---------------------------------------------------------------- speed and winning (assumed)
SPEED = dict(A=1.0, B=(1 - 0.0021 * 6) * (1 - 0.01), C=1 - 0.005)    # B: +6 g carrier, 1 % less exact limits
RIVAL_MU, RIVAL_SD = 0.98, 0.03  # best rival, relative to our fully ready dedicated car
PREP, CAP = 40.0, 20.0           # person-days before the first rules are known / between rules and each competition


def phi(x):
    return 0.5 * (1 + math.erf(x / math.sqrt(2)))


def draw_rules(rng, n):
    out, last = [], START
    for _ in range(n):
        new = tuple(v if rng.random() < KEEP else rng.choice(HISTORY)[i] for i, v in enumerate(last))
        out.append(new)
        last = new
    return out


def season(strategy, rules, prep=PREP, cap=CAP, speed=None):
    """effort, readiness and win chance at every competition"""
    fmt0, course0, power0, motor0 = START
    built = {("body", motor0, power0), ("power", power0), ("loc", course0), ("sim", course0), ("mode", fmt0)}
    core = 0.0                                                       # dedicated cannot use the prep time: rules unknown
    if strategy in "BC":
        core = GEN_ONCE["carrier"] + VERIFY_GEN_ONCE * sum(GEN_ONCE[k] for k in ("power", "loc", "mode", "sim"))
    late = max(0.0, core - prep)                                     # core work not done in the prep time
    out = []
    for i, (fmt, course, power, motor) in enumerate(rules):
        need = TUNE
        new = lambda key: key not in built
        if strategy == "A":
            need += (VERIFY_SPEC * SPEC["body"] if new(("body", motor, power)) else REUSE)
            need += VERIFY_SPEC * SPEC["power"] if new(("power", power)) else 0
            need += (VERIFY_SPEC * SPEC["loc"] if new(("loc", course)) else REUSE)
            need += (VERIFY_SPEC * SPEC["sim"] if new(("sim", course)) else 0)
            need += (VERIFY_SPEC * MODE[fmt] if new(("mode", fmt)) else REUSE)
        else:
            need += (VERIFY_GEN_VAR * GEN_VAR["body"] if new(("body", motor, power)) else REUSE)
            need += VERIFY_GEN_VAR * GEN_VAR["loc"] if new(("loc", course)) else 0
            need += VERIFY_GEN_VAR * GEN_VAR["sim"] if new(("sim", course)) else 0
            need += VERIFY_GEN_VAR * GEN_VAR["mode"] * MODE[fmt] if new(("mode", fmt)) else 0
            need += RACE_BUILD if strategy == "C" else 0
        built |= {("body", motor, power), ("power", power), ("loc", course), ("sim", course), ("mode", fmt)}
        have = cap - (late if i == 0 else 0.0)                       # unfinished core work eats the first competition
        ready = max(0.0, min(1.0, have / need))
        v = (speed or SPEED)[strategy] * (0.7 + 0.3 * ready)         # unfinished work -> run slow and safe
        out.append(dict(need=need, ready=ready, win=phi((v - RIVAL_MU) / RIVAL_SD)))
    return out, core + sum(o["need"] for o in out)


def evaluate(n_events=6, seasons=2000, seed=7, **kw):
    rng = random.Random(seed)
    R = [draw_rules(rng, n_events) for _ in range(seasons)]
    M = {}
    for s in "ABC":
        runs = [season(s, r, **kw) for r in R]
        M[s] = dict(first_win=st.mean(o[0]["win"] for o, _ in runs),
                    wins=st.mean(sum(e["win"] for e in o) for o, _ in runs),
                    ready=st.mean(st.mean(e["ready"] for e in o) for o, _ in runs),
                    effort=st.mean(t for _, t in runs))
    return M


VALUES = {   # value criteria: weights on (first win, wins per competition, readiness, low effort)
    "次の 1 大会で勝つ": (1, 0, 0, 0),
    "毎回勝ちにいく（6 大会の優勝回数）": (0, 1, 0, 0),
    "手間を抑えて毎回まともに走る": (0, 0, 0.5, 0.5),
    "バランス": (0.2, 0.4, 0.2, 0.2),
}
NAMES = dict(A="A 専用設計", B="B プラットフォーム", C="C プラットフォーム＋勝負用の専用化")


def score(M, w, n_events=6):
    emax = max(m["effort"] for m in M.values())
    return {s: w[0] * m["first_win"] + w[1] * m["wins"] / n_events + w[2] * m["ready"] + w[3] * (1 - m["effort"] / emax)
            for s, m in M.items()}


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    M = evaluate()
    print("6 大会（ルールは 2024〜2026 年の履歴から抽選、2000 シーズン）")
    print("%-34s %10s %12s %8s %10s" % ("", "次の大会の", "優勝の期待", "準備の", "手間"))
    print("%-34s %10s %12s %8s %10s" % ("", "勝率", "回数（6 回中）", "達成率", "[人日]"))
    for s, m in M.items():
        print("%-34s %9.0f%% %12.2f %7.0f%% %10.0f" % (NAMES[s], 100 * m["first_win"], m["wins"], 100 * m["ready"], m["effort"]))
    print("\n価値基準ごとの選択（重み：次の大会の勝率、優勝回数、準備、手間の少なさ）")
    for nm, w in VALUES.items():
        sc = score(M, w)
        best = max(sc, key=sc.get)
        print("  %-36s -> %s   (%s)" % (nm, NAMES[best], ", ".join("%s %.2f" % (s, v) for s, v in sc.items())))

    print("\n大会の数と準備にかけられる人日で、優勝回数が最も多い戦略（価値基準「毎回勝ちにいく」）")
    caps = (10, 15, 20, 30, 40)
    print("  大会数 \\ 1 大会の人日 " + " ".join("%5d" % c for c in caps))
    for n in (1, 2, 3, 4, 6, 8):
        row = []
        for c in caps:
            m = evaluate(n_events=n, seasons=600, cap=float(c))
            row.append(max(m, key=lambda s: m[s]["wins"]))
        print("  %6d                 " % n + " ".join("%5s" % x for x in row))

    print("\n汎用にすることの速さの損（B）を変えたとき：6 大会の優勝回数")
    for loss in (0.0, 0.01, 0.02, 0.03, 0.05):
        m = evaluate(seasons=600, speed=dict(SPEED, B=1 - loss))
        print("  損 %3.0f%%: " % (100 * loss) + ", ".join("%s %.2f" % (s, m[s]["wins"]) for s in "ABC"))

    print("\n大会の数ごとの手間 [人日]（プラットフォームの元が取れるか）")
    for n in (2, 6, 10, 15, 20):
        m = evaluate(n_events=n, seasons=400)
        print("  %2d 大会: " % n + ", ".join("%s %.0f" % (s, m[s]["effort"]) for s in "ABC"))

    print("\nルールが変わりやすさ（同じ値が続く確率 KEEP）を変えたとき：6 大会の優勝回数")
    for keep in (0.2, 0.5, 0.8, 0.95):
        KEEP = keep
        m = evaluate(seasons=600)
        print("  KEEP %.2f: " % keep + ", ".join("%s %.2f" % (s, m[s]["wins"]) for s in "ABC") +
              "   手間 " + ", ".join("%s %.0f" % (s, m[s]["effort"]) for s in "ABC"))
