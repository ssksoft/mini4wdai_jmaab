"""Ramp limit kept at the tuned value, curve/crossing limits raised (U2; env FS, VT): does the car also course out in curves, and where?"""
import os, sys, json, tempfile
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(ROOT, "mbse"))
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "runs", "curves")   # raw runs (not in git)
H = ("3.7:1", "19mmベアリング", "肉抜き -8g")


def run(a):
    f, j = a
    import race_endurance as E, race_spec as S
    d = os.path.join(OUT, "f%.2f_j%d" % (f, j))
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    c = S.combo(H)
    P = E.setting(c, 1.20)
    for k in ("V_OUT", "V_X", "V_IN"):
        P[k] = round(P[k] * f, 3)
    P["V_TARGET"] = float(os.environ.get("VT", "3.0"))
    orig = E.setting
    E.setting = lambda c_, s_: P
    try:
        laps, ok, _ = E.sim((c, 1.20, S.LEVELS[0]) + E.scenarios()[j])
    finally:
        E.setting = orig
    json.dump(dict(scale=f, j=j, laps=laps, ok=ok), open(os.path.join(d, "res.json"), "w"))
    return f, j, ok, len(laps), round(sum(laps), 2)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(f, j) for f in tuple(float(x) for x in os.environ.get("FS", "1.0,1.15").split(",")) for j in range(10)]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        for r in ex.map(run, jobs):
            print(r, flush=True)
