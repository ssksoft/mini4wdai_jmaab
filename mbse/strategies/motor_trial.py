# -*- coding: utf-8 -*-
"""Hornet Jr. (VZ chassis) with other motors, on the AI-FT evaluation simulator (aift_eval.py), with the dedicated
controllers (tuned the same way as evaluate.py) and without any control (full power = an ordinary Mini 4WD).

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/motor_trial.py     (a few minutes; writes motor_trial.csv)

The car of aift_eval (K, KAPPA fitted to the real MA + Mach-Dash PRO car, 137 g, gear 3.5:1, 24 mm tyres) is scaled:
  motor     rated speed ratio k to the Mach-Dash PRO (20000-24500 r/min, mid 22250):
            no-load speed x k, stall force x k (the scaling of mbse/sensitivity.py); battery sag x current ratio
  chassis   VZ, gear 4.2:1, large tyres 31 mm: speed x (31/24)/(4.2/3.5) = 1.076, force / 1.076
            single-shaft drive x 0.95 (the assumption already used for FSS2026 in aift_eval), mass 130 g (MA car 137 g)
  braking   motor-brake force does not depend on k for this scaling; x (gear/tyre)^2 and mass
The controllers get the new car's nominal vehicle model (as the real car's K_MOTOR / KAPPA are re-fitted).
NOT modelled: a higher centre of gravity with the large tyres (the course-out thresholds stay those of the MA car),
motor heating, and whether the motors are allowed by each competition's rules.
"""
import csv
import os
import random
import statistics as st
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), "trace")]
sys.dont_write_bytecode = True
import aift_eval as E  # noqa: E402
import evaluate as EV  # noqa: E402

PRO_RPM, PRO_A = 22250.0, 3.05
CHASSIS = dict(speed=(31 / 24) / (4.2 / 3.5) * 0.95, force=(4.2 / 3.5) / (31 / 24) * 0.95 * 137 / 130,
               brake=((4.2 / 3.5) / (31 / 24)) ** 2 * 137 / 130)
# name: (label, rated r/min (mid), current [A] (mid) or None = same ratio as the speed, chassis)
MOTORS = {
    "ref":    ("今の車（MA＋マッハダッシュPRO、大会ごとの既定）", None, None, None),
    "hd3":    ("ホーネットJr.＋ハイパーダッシュ3（参考：公認レースで使える）", 19200, 2.85, CHASSIS),
    "ultra":  ("ホーネットJr.＋ウルトラダッシュ", 25750, 4.5, CHASSIS),
    "kuro":   ("ホーネットJr.＋黒豹（公称 60000 r/min）", 60000, None, CHASSIS),
    "kuro60": ("ホーネットJr.＋黒豹（実力が公称の 6 割の場合）", 36000, None, CHASSIS),
}
CASES = [("GAT2026", "endurance", None, False), ("FSS2026", "endurance", None, False), ("FSS2026", "endurance", None, True),
         ("FSS2025", "stop", "stop", False), ("FSS2025", "rally", "rally", False)]
CAR = None


def factors(name):
    _, rpm, amp, ch = MOTORS[name]
    if rpm is None:
        return None
    k = rpm / PRO_RPM
    i = (amp / PRO_A) if amp else k
    return dict(K=k * ch["force"], KAPPA=k * ch["speed"], KB=ch["brake"], sag=i, k=k)


def make_car(rng, comp, final):
    kw = dict(EV.CARS[comp], friction=0.85 if final else 1.0)
    f = factors(CAR)
    if f is None:
        return E.Car(rng, **kw), kw
    kw["motor"] = "pro"                       # the single-shaft factor is in CHASSIS
    c = E.Car(rng, **kw)
    c.K, c.KAPPA, c.KB, c.sag = c.K * f["K"], c.KAPPA * f["KAPPA"], c.KB * f["KB"], c.sag * f["sag"]
    return c, kw


def set_model(ctrl, comp):
    """give the controller the nominal vehicle model of this car"""
    f = factors(CAR)
    if f is None:
        return ctrl
    est = ctrl.est
    base = (2.9, 2.0, 3.0)                    # nominal MA + Mach-Dash PRO (the per-car noise is not known to the car)
    est.K, est.KAPPA, est.KB = base[0] * f["K"], base[1] * f["KAPPA"], base[2] * f["KB"]
    return ctrl


class FullPower:
    """an ordinary Mini 4WD: no control, the motor always at full power"""
    def step(self, o):
        return 1.0


def runs(strategy, comp, lim, seeds, mode="endurance", final=False, event=None, cmap=None, ev=None):
    out = []
    for s in seeds:
        rng = random.Random(s)
        car, kw = make_car(rng, comp, final)
        ctrl = FullPower() if strategy == "N" else set_model(EV.make(strategy, comp, lim, final, event, cmap, ev), comp)
        out.append(E.run(ctrl, rng, mode, power=kw["power"], friction=kw["friction"], car=car))
    return out


def job(name):
    global CAR
    CAR = name
    EV.runs = runs                            # evaluate.tune uses this module's runs (same tuning procedure)
    rows, lim, ev = [], None, None
    for comp, mode, event, final in CASES:
        if not final:
            lim, ev = EV.tune("D", comp, mode, event)
        tag = comp + ("_final" if final else "") + ("_" + event if event else "")
        for ctl, R in (("AI", runs("D", comp, lim, EV.EVAL_SEEDS, mode, final, event, None, ev)),
                       ("なし", runs("N", comp, None, EV.EVAL_SEEDS, mode, final, event))):
            sm = EV.summary(R, mode)
            if mode == "endurance":
                sm["vmax"] = None
            rows.append(dict(car=name, label=MOTORS[name][0], control=ctl, case=tag, **sm))
    return rows


def top_speed(name, power):
    """no-load top speed at full power on the flat [m/s] of the nominal car"""
    f = factors(name) or dict(KAPPA=1.0, sag=1.0)
    v0, sag = (2.75, 0.30) if power == "nimh32" else (4.15, 0.15)
    return 2.0 * f["KAPPA"] * (v0 - sag * f["sag"])


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    with ProcessPoolExecutor(max(2, min(len(MOTORS), (os.cpu_count() or 4) - 1))) as ex:
        allrows = [r for rows in ex.map(job, list(MOTORS)) for r in rows]
    keys = ["car", "label", "control", "case", "runs", "laps", "laps_p10", "outs", "dnf", "score", "fails", "stop_mm", "t3", "err_s"]
    with open(os.path.join(HERE, "motor_trial.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(allrows)
    for n in MOTORS:
        f = factors(n)
        print("%-7s 平地の最高速（無負荷・全力）3.2 V %.1f m/s、4.3 V %.1f m/s%s" % (
            n, top_speed(n, "nimh32"), top_speed(n, "li43"), "" if f is None else "  k=%.2f" % f["k"]))
    for r in allrows:
        print("%-7s %-4s %-20s %s" % (r["car"], r["control"], r["case"],
                                     {k: r[k] for k in keys[4:] if r.get(k) is not None}))
