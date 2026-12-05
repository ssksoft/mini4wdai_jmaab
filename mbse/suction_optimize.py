# -*- coding: utf-8 -*-
"""Does a suction fan pay off?  Best settings of real_v4 with and without suction, for Ni-MH and a 1-cell LiPo.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/suction_optimize.py      -> mbse/suction_optimize.csv

Cases already in the CSV are kept, so only new ones are run.  Suction acts only on flat track and fades out when the car
lifts (see run_headless.py).  Assumed, not measured: 20 g for fan and skirt (Ni-MH: plus a small fan battery), LiPo 30 g
lighter than two AA cells, rolling drag 3 % of the suction force, centre of gravity unchanged.  Fan power is not taken
from the drive battery.  Search and check scenarios are those of lipo_optimize.py.
"""
import csv
import os
import random
import statistics as st
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import charge_settings as Q  # noqa: E402
import speed_control as C  # noqa: E402

FAIL_S = 20.0
PATH = os.path.join(HERE, "suction_optimize.csv")
LIM = dict(V_RAMP=(2.6, 3.8), V_OUT=(3.5, 6.5), V_X=(3.5, 6.5), V_IN=(3.2, 6.0), BRAKE_S=(0.0, 0.3), GAIN=(1.0, 6.0))
START = dict(V_RAMP=3.57, V_OUT=3.85, V_X=4.66, V_IN=3.66, BRAKE_S=0.16, GAIN=1.0)      # best Ni-MH setting without suction
BATT = {   # rest voltages (full, nearly empty), rest V - model V, ohm, model gain K at 137 g, extra search range
    "NiMH": ((2.84, 2.45), 0.14, 0.25, 2.9, {}),
    "LiPo": ((4.10, 3.65), 0.0, 0.10, 3.7, dict(V_TARGET=(2.2, 4.1))),
}
CASES = {   # battery, suction (x weight), mass change [kg]
    "no suction": ("NiMH", 0.0, 0.0),
    "suction 0.5x": ("NiMH", 0.5, 0.020),
    "suction 1x": ("NiMH", 1.0, 0.020),
    "suction 2x": ("NiMH", 2.0, 0.020),
    "LiPo no suction": ("LiPo", 0.0, -0.030),
    "LiPo suction 1x": ("LiPo", 1.0, -0.010),
    "LiPo suction 2x": ("LiPo", 2.0, -0.010),
}
FIELDS = ["case", "setting", "rest_V", "finished", "five_laps_s", *LIM, "V_TARGET"]


def sim(a):
    import run_headless as RH
    import sil_core
    P, (k, fr, mw), voc, mass, mt, dz, seed, down, ohm, gain = a
    sil_core.MOTORS["x"] = ("x", 7.0 * k, 13 * 0.1259 * k, 0.5 / k ** 2)
    sil_core.DRIVE_FRICTION["x"], sil_core.BATTERIES["x"] = fr, ("x", voc, ohm)
    args = [C.R + "/3dsim/MiniAI_PySim/controllers/real_v4.py", "--motor", "x", "--battery", "x", "--laps", "5", "--timeout", "15",
            "--quiet", "--seed", str(seed), "--out", os.path.join(tempfile.gettempdir(), "suc_%d" % os.getpid()),
            "--mass", str(mass), "--param", "RUN_S=13"]
    for n, v in dict(P, K=round(gain * 0.137 / mass, 3)).items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + dz), ("mu_wall", mw), ("mu_tire", mt), ("downforce", down)):
        args += ["--design", "%s=%s" % (n, v)]
    r = RH.main(args)
    return r["total"] if r["outcome"] == "ok" else None


def run(ex, case, sets, n, seed):
    b, down, dm = CASES[case]
    volts, dv0, ohm, gain, _ = BATT[b]
    sc = Q.scen(n, seed)
    J = [(P, car, v - dv0 + dv, ms + dm, mt, dz, sd, down, ohm, gain) for P in sets for v in volts for car, dv, ms, mt, dz, sd in sc]
    O, m = list(ex.map(sim, J, chunksize=4)), n * len(volts)
    return [[O[i * m + j * n:i * m + (j + 1) * n] for j in range(len(volts))] for i in range(len(sets))]


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    rows = list(csv.DictReader(open(PATH, encoding="utf-8-sig"))) if os.path.exists(PATH) else []
    done = {r["case"] for r in rows}
    with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
        for case in [c for c in CASES if c not in done]:
            volts, extra = BATT[CASES[case][0]][0], BATT[CASES[case][0]][4]
            rnd, rng = random.Random(4), dict(LIM, **extra)
            near = lambda c: {k: round(min(max(c[k] + rnd.gauss(0, 0.1) * (r[1] - r[0]), r[0]), r[1]), 2) for k, r in rng.items()}
            S = [dict(START, **{k: r[1] for k, r in extra.items()})]
            S += [{k: round(rnd.uniform(*r), 2) for k, r in rng.items()} for _ in range(59)]
            for n, seed, keep, children in ((8, 1, 8, 2), (16, 2, 6, 1), (32, 3, 3, 0)):
                cost = [st.mean(FAIL_S if t is None else t for x in res for t in x) for res in run(ex, case, S, n, seed)]
                S = [s for _, s in sorted(zip(cost, S), key=lambda z: z[0])[:keep]]
                S = S + [near(s) for s in S for _ in range(children)]
            for i, (s, res) in enumerate(zip(S, run(ex, case, S, 120, 177))):
                for v, x in zip(volts, res):
                    ok = [t for t in x if t]
                    rows.append(dict(case=case, setting=i + 1, rest_V=v, finished=round(len(ok) / len(x), 3),
                                     five_laps_s=round(st.median(ok), 2) if ok else None, **s))
                    print(rows[-1], flush=True)
            with open(PATH, "w", newline="", encoding="utf-8-sig") as fh:
                w = csv.DictWriter(fh, fieldnames=FIELDS, restval="")
                w.writeheader()
                w.writerows(rows)
