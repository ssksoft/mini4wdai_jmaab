# -*- coding: utf-8 -*-
"""Capella -> lap simulation -> Capella: judges the requirements R1-R3 for every design option in the model.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/capella/run_sim.py [--model Mini4WDAI_LiPoFan] [--runs 120]   (1-2 min)

1. In Capella: Physical Architecture > 設計案とシミュレーション > an option > change a value, then save.
2. Run this.  It reads the saved model, runs the option on random cars (full and nearly empty battery) and writes times,
   finish rates and verdicts back into the model.  Reopen the model in Capella to see them (also on the requirements R1-R3).
Only what the simulation knows can change a result: see PARAMS in build_model.py.
"""
import os
import re
import statistics as st
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
sys.dont_write_bytecode = True
import build_model as B  # noqa: E402

MODEL = os.path.join(B.OUT, B.NAME + ".capella")
CONTROL = ("V_RAMP", "V_OUT", "V_X", "V_IN", "BRAKE_S", "GAIN")


def read():
    """values of every option, by the stable ids of build_model.py (renaming or moving them in Capella is fine)"""
    val = {e.get("id"): e.get("value") for e in ET.parse(MODEL).getroot().iter("ownedPropertyValues")}
    get = lambda key: float(val[B.uid(key)] or 0.0)                       # Capella leaves out a value of 0
    return {c: {k: get("pv|%s|%s" % (c, k)) for k in B.PARAMS} for c in B.CASES}, {k: get("target|" + k) for k in B.TARGETS}


def write(values):
    with open(MODEL, encoding="utf-8", newline="") as fh:
        old = text = fh.read()
    for key, v in values.items():
        i = B.uid(key)
        tag = re.search(r'<ownedPropertyValues\b[^>]*\bid="%s"[^>]*>' % i, text).group(0)
        new = re.sub(r'\svalue="[^"]*"', "", tag).replace('id="%s"' % i, 'id="%s" value="%s"' % (i, v))
        text = text.replace(tag, new)
    stamp = os.path.join(B.OUT, ".generated")
    generated = os.path.exists(stamp) and open(stamp, encoding="utf-8").read().strip() == B.digest(old)
    with open(MODEL, "w", encoding="utf-8", newline="") as fh:
        fh.write(text)
    if generated:                                                          # still the generated model, plus results
        with open(stamp, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(B.digest(text))


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    import charge_settings as Q
    import suction_optimize as SO
    n = int(sys.argv[sys.argv.index("--runs") + 1]) if "--runs" in sys.argv else 120
    B.use(sys.argv[sys.argv.index("--model") + 1] if "--model" in sys.argv else "Mini4WDAI")
    MODEL = os.path.join(B.OUT, B.NAME + ".capella")
    cases, target = read()
    J = []
    for c, p in cases.items():
        P = {k: p[k] for k in CONTROL}
        if p["V_TARGET"] > 0:
            P["V_TARGET"] = p["V_TARGET"]
        for volt in (p["full"], p["low"]):
            J += [(P, car, volt - p["dv"] + dv, p["mass"] / 1000 + ms - 0.137, mt, dz, sd, p["suck"], p["ohm"], p["gain"])
                  for car, dv, ms, mt, dz, sd in Q.scen(n, 177)]
    with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
        T = list(ex.map(SO.sim, J, chunksize=4))
    out = {}
    print("%-24s %10s %8s %10s %8s   R1 R2 R3" % ("設計案", "満充電", "完走", "残り少ない", "完走"))
    for i, c in enumerate(cases):
        res = []
        for j in (0, 1):
            x = T[(2 * i + j) * n:(2 * i + j + 1) * n]
            ok = [t for t in x if t]
            res.append((round(st.median(ok), 2) if ok else 0.0, round(100.0 * len(ok) / n, 1)))
        (tf, ff), (tl, fl) = res
        ng = lambda good: "OK" if good else "NG"
        verdict = dict(R1=ng(0 < tf <= target["R1"]), R2=ng(ff >= target["R2"]), R3=ng(min(ff, fl) >= target["R2"]))
        why = dict(R1="5 周 %.2f 秒（満充電）" % tf, R2="完走 %.1f%%（満充電）" % ff, R3="完走 %.1f%% / %.1f%%（満充電 / 残り少ない）" % (ff, fl))
        out.update({"pv|%s|%s" % (c, k): v for k, v in dict(t_full=tf, t_low=tl, f_full=ff, f_low=fl).items()})
        out.update({"pv|%s|%s" % (c, k): "%s %s" % (verdict[k], why[k]) for k in verdict})
        print("%-24s %8.2f s %6.1f %% %8.2f s %6.1f %%   %s" % (B.CASES[c][0], tf, ff, tl, fl, " ".join(verdict.values())))
    write(out)
    print("結果を書き戻しました ->", MODEL)
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "trace"))
    import tracelib                                                        # the same results in the traceability ledger
    rec = []
    for c in cases:
        for k, vc in (("R1", "VC_BASE_R1"), ("R2", "VC_BASE_R2"), ("R3", "VC_BASE_R2")):
            v = out["pv|%s|%s" % (c, k)]
            rec.append(dict(id="RES_%s_%s_%s" % (B.NAME.upper(), c.upper(), k), case=vc, outcome="pass" if v.startswith("OK") else "fail",
                            title="%s：%s" % (B.CASES[c][0], k), value="%s：%s（%d 回ずつ）" % (B.CASES[c][0], v, n)))
    print("->", tracelib.record("run_sim_" + B.NAME, rec, depends=["SIM_LAP", "DES_CTRL_V4", "DES_CASES"]))
