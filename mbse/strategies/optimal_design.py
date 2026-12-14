# -*- coding: utf-8 -*-
"""Best commercial design for each competition: motor x gear x chassis set-up, with the AI controller tuned for each.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/optimal_design.py     -> optimal_design.csv (about 1 hour)

Search space (commercial parts, Tamiya or not, and simple modifications of them):
  motor    Hyper-Dash 3, Mach-Dash PRO (double shaft: MA chassis), Ultra-Dash, Kurohyo (claimed 60000 r/min; also
           a case at 60 % of the claim).  Single-shaft motors go in a single-shaft chassis (VZ, x0.95 drive loss).
  gear     3.5:1, 3.7:1, 4.2:1, 5:1
  chassis  set-ups from mbse/design_limits.csv (tyres, front weight, rollers, roller stance, mass), with the
           course-out factors from the main effects of that full factorial: every tyre size and mass with the
           parts that have a clear effect (19 mm bearing rollers, wider stance), plus the current set-up
  battery  fixed by the rules (GAT2026 / FSS2025: 2 x AA NiMH 3.2 V; FSS2026: LiHV 4.3 V)
Rules: FSS2026 allows only FA-130-shaped motors (no double shaft).  GAT2026 and FSS2025 do not restrict the motor
in the rules summary (mbse/rule_change_impact.md), so all are searched; check the current rules before entering.

Car scaling as motor_combo.py.  Course-out thresholds of the evaluation simulator (aift_eval.Car) are multiplied by
the 3D-measured ratio of each set-up to the current set-up (slope: crest speed, lane change, curves per radius).
Stage 1: GAT2026 and FSS2026 (laps in 3 minutes) over the whole space.
Stage 2: the 8 best of stage 1 per battery: FSS2026 final (friction 0.85 on the slope), FSS2025 stop and rally.
"""
import csv
import itertools
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
MBSE = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(MBSE, "trace")]
sys.dont_write_bytecode = True
import aift_eval as E  # noqa: E402
import evaluate as EV  # noqa: E402

PRO_RPM, PRO_A = 22250.0, 3.05
MOTORS = {   # name: (label, rated r/min mid, current A mid or None = as the speed ratio, single shaft)
    "hd3": ("ハイパーダッシュ3", 19200, 2.85, True),
    "mdp": ("マッハダッシュPRO（両軸）", 22250, 3.05, False),
    "ultra": ("ウルトラダッシュ", 25750, 4.5, True),
    "kuro60": ("黒豹（公称の 6 割）", 36000, None, True),
    "kuro": ("黒豹（公称 60000 r/min）", 60000, None, True),
}
GEARS = (3.5, 3.7, 4.2, 5.0)
BASE_KEY = "t24-w0-r13-s0-m137"
SPEC = None


FACTORS = ("tyre", "weight", "rollers", "stance", "mass")
BASE_LEVELS = BASE_KEY.split("-")
PIECES = ("slope_crest", "lc", "curve0.41", "curve0.53", "curve0.64")


def chassis_table():
    """course-out factor of every set-up from the MAIN EFFECTS of the 72-run full factorial (design_limits.csv).
    One set-up's own measurement is too noisy (the slope limit of one set-up moves by about 0.1 m/s with the start
    variants); the mean over the 24-36 runs at each level of a part is not."""
    with open(os.path.join(MBSE, "design_limits.csv"), encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    lev = lambda r, i: r["key"].split("-")[i]
    mean = lambda p, i, l: sum(float(r[p]) for r in rows if lev(r, i) == l) / sum(1 for r in rows if lev(r, i) == l)
    out = {}
    for r in rows:
        k = r["key"]
        f = {}
        for p in PIECES:
            x = 1.0
            for i in range(len(FACTORS)):
                x *= mean(p, i, lev(r, i)) / mean(p, i, BASE_LEVELS[i])
            f["slope" if p == "slope_crest" else p] = x
        tyre = {"t24": 24, "t26": 26, "t31": 31}[k.split("-")[0]]
        mass = (137 if k.endswith("m137") else 122) + (5 if "-wF-" in k else 0)
        label = "%s・%s・%s・ローラー%s・%s" % (r["tyre"], r["weight"], r["rollers"], r["stance"], r["mass"])
        out[k] = dict(f=f, tyre=tyre, mass=mass, label=label)
    return out


CH = chassis_table()


def pick_chassis():
    """the parts with a clear main effect (19 mm bearing rollers, wider roller stance) on every tyre size and mass;
    the front weight has no clear effect and is left out; plus the current set-up"""
    keys = {BASE_KEY}
    for t in ("t24", "t26", "t31"):
        for m in ("m137", "m122"):
            keys.add("%s-w0-r19b-sW-%s" % (t, m))
    return sorted(keys)


def make_car(rng, comp, final):
    kw = dict(EV.CARS[comp], friction=0.85 if final else 1.0, motor="pro")
    m, gear, ck = SPEC
    _, rpm, amp, single = MOTORS[m]
    ch = CH[ck]
    k, i = rpm / PRO_RPM, (amp / PRO_A if amp else rpm / PRO_RPM)
    drive, eff, mf = (ch["tyre"] / 24) / (gear / 3.5), (0.95 if single else 1.0), 137.0 / ch["mass"]
    c = E.Car(rng, **kw)
    c.K, c.KAPPA = c.K * k / drive * eff * mf, c.KAPPA * k * drive * eff
    c.KB, c.sag = c.KB / drive ** 2 * mf, c.sag * i
    f = ch["f"]
    c.V_SLOPE, c.V_LC = c.V_SLOPE * f["slope"], c.V_LC * f["lc"]
    vc = c.v_curve
    key = lambda R: "curve0.41" if R < 0.47 else ("curve0.53" if R < 0.59 else "curve0.64")
    c.v_curve = lambda R, vc=vc: vc(R) * f[key(R)]
    nom = (2.9 * k / drive * eff * mf, 2.0 * k * drive * eff, 3.0 / drive ** 2 * mf)
    return c, kw, nom


def runs(strategy, comp, lim, seeds, mode="endurance", final=False, event=None, cmap=None, ev=None):
    out = []
    for s in seeds:
        rng = random.Random(s)
        car, kw, nom = make_car(rng, comp, final)
        ctrl = EV.make(strategy, comp, lim, final, event, cmap, ev)
        ctrl.est.K, ctrl.est.KAPPA, ctrl.est.KB = nom
        out.append(E.run(ctrl, rng, mode, power=kw["power"], friction=kw["friction"], car=car))
    return out


def job(spec):
    """spec = (case, motor, gear, chassis key); case = (comp, mode, event, final)"""
    global SPEC
    (comp, mode, event, final), SPEC = spec[0], spec[1:]
    EV.runs = runs
    lim, ev = EV.tune("D", comp, mode, event)
    R = runs("D", comp, lim, EV.EVAL_SEEDS, mode, final, event, None, ev)
    sm = EV.summary(R, mode)
    m, gear, ck = SPEC
    case = comp + ("_final" if final else "") + ("_" + event if event else "")
    return dict(case=case, motor=MOTORS[m][0], gear=gear, chassis=CH[ck]["label"], key=ck, motor_key=m, **sm)


def allowed(comp, m):
    return not (comp == "FSS2026" and not MOTORS[m][3])        # FA-130 shape only


def table(rows, case, n=10, by="laps"):
    sel = sorted((r for r in rows if r["case"] == case), key=lambda r: -r[by])[:n]
    print("\n== %s ==" % case)
    for r in sel:
        extra = "周 %.2f（下位10%% %s）コースアウト %.2f" % (r["laps"], r["laps_p10"], r["outs"]) if by == "laps" else \
            "点 %.1f 失敗 %s" % (r["score"], r["fails"])
        print("  %-22s %.1f:1  %-60s %s" % (r["motor"], r["gear"], r["chassis"], extra))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    chs = pick_chassis()
    print("車体の候補:", len(chs))
    for k in chs:
        print("  %-22s %s  係数 %s" % (k, CH[k]["label"], {a: round(b, 3) for a, b in CH[k]["f"].items()}))
    END = {"GAT2026": ("GAT2026", "endurance", None, False), "FSS2026": ("FSS2026", "endurance", None, False)}
    s1 = [(END[c], m, g, k) for c in END for m in MOTORS if allowed(c, m) for g in GEARS for k in chs]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 1)) as ex:
        rows = list(ex.map(job, s1))
        top = lambda case: sorted((r for r in rows if r["case"] == case), key=lambda r: -r["laps"])[:8]
        s2 = [(("FSS2026", "endurance", None, True), r["motor_key"], r["gear"], r["key"]) for r in top("FSS2026")]
        s2 += [(("FSS2025", mode, mode, False), r["motor_key"], r["gear"], r["key"]) for r in top("GAT2026")
               for mode in ("stop", "rally")]
        rows += list(ex.map(job, s2))
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(os.path.join(HERE, "optimal_design.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    table(rows, "GAT2026")
    table(rows, "FSS2026")
    table(rows, "FSS2026_final")
    table(rows, "FSS2025_stop", by="score")
    table(rows, "FSS2025_rally", by="score")
