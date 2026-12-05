# -*- coding: utf-8 -*-
"""Ni-MH against a 1-cell LiPo with the model-based control (real_v4), from full to nearly empty.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/lipo_compare.py      -> mbse/lipo_compare.csv (about 15 min)

Same control, same 80 random scenarios for every battery; only voltage, internal resistance and car mass differ.
Rows already in the CSV are kept, so only new cases are run. V_TARGET: cap on duty x voltage (0 = none).
LiPo resistance (0.10 ohm with wiring) and the mass saved (30 g) are assumptions, not measured.
"""
import csv
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import charge_settings as Q  # noqa: E402
import speed_control as C  # noqa: E402

N = 80
BATT = [("NiMH", v, v - 0.14, 0.25, 0.0) for v in (2.84, 2.65, 2.45)]           # name, rest V, voltage in the model, ohm, mass change
BATT += [("LiPo", v, v, 0.10, 0.0) for v in (4.10, 3.85, 3.65)]
BATT += [("LiPo -30 g", v, v, 0.10, -0.030) for v in (4.10, 3.85, 3.65)]
BATT += [("LiPo 0.18 ohm", 3.85, 3.85, 0.18, 0.0)]
LIMITS = {"low": (3.8, 4.0, 3.5), "default": (4.2, 4.4, 3.8), "21:41 run": (4.6, 4.6, 4.0)}      # V_OUT, V_X, V_IN

if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    sc = Q.scen(N, 91)
    cases = [(b, lab, vr, 0.0) for b in BATT for lab in LIMITS for vr in (3.2, 3.6)]
    cases += [(b, lab, 3.2, vt) for b in BATT[3:9] if b[1] != 3.85 for lab in ("low", "default") for vt in (2.4, 2.7, 3.0, 3.3)]
    path = os.path.join(HERE, "lipo_compare.csv")
    key = lambda r: (r["battery"], float(r["rest_V"]), r["limits"], float(r["V_RAMP"]), float(r.get("V_TARGET") or 0))
    rows = [dict(r, V_TARGET=r.get("V_TARGET") or 0.0) for r in csv.DictReader(open(path, encoding="utf-8-sig"))] if os.path.exists(path) else []
    done = {key(r) for r in rows}
    cases = [c for c in cases if (c[0][0], c[0][1], c[1], c[2], c[3]) not in done]
    J = []
    for (_, _, voc, r, dm), lab, vr, vt in cases:
        o, x, i = LIMITS[lab]
        P = dict(V_OUT=o, V_X=x, V_IN=i, V_RAMP=vr, V_TARGET=vt)
        J += [("real_v4", P, car, voc + dv, ms + dm, mt, dz, sd, r) for car, dv, ms, mt, dz, sd in sc]
    with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
        it = ex.map(C.sim, J, chunksize=4)
        for b, lab, vr, vt in cases:
            ok = [t for t in (next(it) for _ in range(N)) if t]
            rows.append(dict(battery=b[0], rest_V=b[1], limits=lab, V_RAMP=vr, finished=round(len(ok) / N, 3),
                             five_laps_s=round(st.median(ok), 2) if ok else None, V_TARGET=vt))
            print(rows[-1], flush=True)
    with open(path, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
