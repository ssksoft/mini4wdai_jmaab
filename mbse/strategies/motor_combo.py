# -*- coding: utf-8 -*-
"""Which combination is strongest?  Motor x final drive (gear ratio and tyre size) x car mass, on the AI-FT evaluation
simulator with the dedicated AI controllers, tuned for every combination the same way as evaluate.py.
Then: what is it worth if the hardware lets the car go faster where it now flies off (course-out thresholds)?

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/motor_combo.py     (about 10-20 minutes; motor_combo.csv)

Scaling of the car as in motor_trial.py (from the real MA + Mach-Dash PRO car):
  motor k (rated speed ratio): no-load speed x k, stall force x k, battery sag x current ratio
  drive  = (tyre / 24 mm) / (gear / 3.5): no-load speed x drive, force / drive, motor brake / drive^2
  mass:  force and brake x 137 g / mass
  limit: course-out thresholds (slope crest, lane-change, wave, curves) x limit.  NOT a part: a stand-in for
         settings that make the car more stable (brake sponges, mass dampers, lower centre of gravity ...), whose
         real effect on the AI-FT course is not known.
"""
import csv
import itertools
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), "trace")]
sys.dont_write_bytecode = True
import aift_eval as E  # noqa: E402
import evaluate as EV  # noqa: E402

PRO_RPM, PRO_A = 22250.0, 3.05
MOTORS = {   # name: (label, rated r/min mid, current A mid or None = same as the speed ratio, single shaft)
    "hd3": ("ハイパーダッシュ3", 19200, 2.85, True),
    "mdp": ("マッハダッシュPRO（両軸）", 22250, 3.05, False),
    "ultra": ("ウルトラダッシュ", 25750, 4.5, True),
    "kuro60": ("黒豹（公称の 6 割）", 36000, None, True),
    "kuro": ("黒豹（公称 60000 r/min）", 60000, None, True),
}
DRIVES = {   # name: (label, gear, tyre mm)
    "g35_24": ("3.5:1・小径 24 mm", 3.5, 24), "g37_26": ("3.7:1・中径 26 mm", 3.7, 26), "g42_31": ("4.2:1・大径 31 mm", 4.2, 31),
    "g50_24": ("5:1・小径 24 mm", 5.0, 24), "g35_31": ("3.5:1・大径 31 mm", 3.5, 31),
}
MASSES = (137, 120)
COMPS = ("GAT2026", "FSS2026")
SPEC = None


def make_car(rng, comp, final):
    kw = dict(EV.CARS[comp], friction=0.85 if final else 1.0, motor="pro")
    m, d, mass, lim = SPEC
    _, rpm, amp, single = MOTORS[m]
    _, gear, tyre = DRIVES[d]
    k, i = rpm / PRO_RPM, (amp / PRO_A if amp else rpm / PRO_RPM)
    drive, eff, mf = (tyre / 24) / (gear / 3.5), (0.95 if single else 1.0), 137.0 / mass
    c = E.Car(rng, **kw)
    c.K, c.KAPPA = c.K * k / drive * eff * mf, c.KAPPA * k * drive * eff
    c.KB, c.sag = c.KB / drive ** 2 * mf, c.sag * i
    if lim != 1.0:
        c.V_SLOPE, c.V_LC, c.V_WAVE = c.V_SLOPE * lim, c.V_LC * lim, c.V_WAVE * lim
        vc = c.v_curve
        c.v_curve = lambda R, vc=vc: vc(R) * lim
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
    global SPEC
    SPEC = spec[1:]
    EV.runs = runs
    comp = spec[0]
    lim, _ = EV.tune("D", comp)
    sm = EV.summary(runs("D", comp, lim, EV.EVAL_SEEDS), "endurance")
    m, d, mass, limf = SPEC
    return dict(comp=comp, motor=MOTORS[m][0], drive=DRIVES[d][0], mass_g=mass, limit=limf, **sm)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    specs = [(c, m, d, ms, 1.0) for c, m, d, ms in itertools.product(COMPS, MOTORS, DRIVES, MASSES)]
    specs += [(c, m, "g35_24", 137, lf) for c, m, lf in itertools.product(COMPS, ("mdp", "ultra", "kuro"), (1.05, 1.10, 1.20))]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 1)) as ex:
        rows = list(ex.map(job, specs))
    with open(os.path.join(HERE, "motor_combo.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in sorted(rows, key=lambda r: (r["comp"], r["limit"], -r["laps"])):
        print("%-8s 限界x%.2f %-22s %-18s %3d g  %5.2f 周（下位10%% %d）コースアウト %.2f 転倒 %d" % (
            r["comp"], r["limit"], r["motor"], r["drive"], r["mass_g"], r["laps"], r["laps_p10"], r["outs"], r["dnf"]))
