# -*- coding: utf-8 -*-
"""Keeps the real car and the Capella model in step.

    python mbse/capella/real_link.py command [--case now] [--model Mini4WDAI]
        -> the runFastest(...) call that runs the car exactly as the design option in Capella (no flashing needed)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/capella/real_link.py check [run.csv ...] [--case now] [--model Mini4WDAI]
        -> compares a real run (default: the newest) with the model and with a simulation of that run (about 30 s)

check looks at three things and appends one line per run to mbse/capella/real_check.csv:
  settings    the settings the car really used (_params.json) against the design option
  battery     the battery voltage at rest against the option's battery (full .. nearly empty)
  prediction  the real time for two laps (ramp to ramp, median) against a simulation with the run's own settings and
              voltage (laps 2 + 3, median over random cars).  A drift in this gap means the model or the car changed.
Runs with another control than the model-based one (SPEED_CTRL 2) are skipped.
"""
import csv
import datetime
import glob
import json
import os
import statistics as st
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
RUNS = os.path.join(REPO, "optimize_running")
sys.path[:0] = [HERE, os.path.dirname(HERE), RUNS]
sys.dont_write_bytecode = True
import build_model as B  # noqa: E402
import run_sim  # noqa: E402

FIRMWARE = ("V_RAMP", "V_OUT", "V_X", "V_IN", "BRAKE_S", "GAIN", "V_TARGET")       # same name in Capella and on the car
TO_SIM = dict(V_RAMP="V_RAMP", V_OUT="V_OUT", V_X="V_X", V_IN="V_IN", A_BRAKE="A_BRAKE", MARGIN_DEG="MARGIN_DEG", BRAKE_S="BRAKE_S",
              GAIN="GAIN", R_OUT="R_OUT", R_IN="R_IN", K_MOTOR="K", KAPPA="KAPPA", DRAG="D", LEARN="LEARN", CLIMB_DPS="CLIMB_DPS", V_TARGET="V_TARGET")
LIMIT = 0.05                                    # prediction gap that is reported as a warning


def arg(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def option():
    B.use(arg("--model", "Mini4WDAI"))
    run_sim.MODEL = os.path.join(B.OUT, B.NAME + ".capella")
    cases, _ = run_sim.read()
    case = arg("--case", next(iter(cases)))
    if case not in cases:
        sys.exit("設計案がありません: %s（あるのは %s）" % (case, ", ".join(cases)))
    return case, cases[case]


def k_motor(p):
    return round(p["gain"] * 137.0 / p["mass"], 3)                         # the model gain is given for 137 g


def command(case, p):
    s = ", ".join("%s=%g" % (k, p[k]) for k in FIRMWARE) + ", K_MOTOR=%g" % k_motor(p)
    print("%% 設計案「%s」（%s）のとおりに走らせる" % (B.CASES[case][0], B.NAME))
    print("runFastest(10, %s)" % s)


def sim_laps(a):
    import run_headless as RH
    import sil_core
    P, (k, fr, mw), voc, mass, mt, dz, seed, down, ohm = a
    sil_core.MOTORS["x"] = ("x", 7.0 * k, 13 * 0.1259 * k, 0.5 / k ** 2)
    sil_core.DRIVE_FRICTION["x"], sil_core.BATTERIES["x"] = fr, ("x", voc, ohm)
    args = [os.path.join(REPO, "3dsim", "MiniAI_PySim", "controllers", "real_v4.py"), "--motor", "x", "--battery", "x", "--laps", "4",
            "--timeout", "12", "--quiet", "--seed", str(seed), "--out", os.path.join(tempfile.gettempdir(), "rl_%d" % os.getpid()),
            "--mass", str(mass), "--param", "RUN_S=13"]
    for n, v in P.items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + dz), ("mu_wall", mw), ("mu_tire", mt), ("downforce", down)):
        args += ["--design", "%s=%s" % (n, v)]
    r = RH.main(args)
    return r["laps"][1] + r["laps"][2] if r["outcome"] == "ok" else None


def check(paths, case, p, n=24):
    from concurrent.futures import ProcessPoolExecutor
    import analyze_run as AR
    import charge_settings as Q
    rows = []
    for path in paths:
        pj = path.replace(".csv", "_params.json")
        if not os.path.exists(pj):
            print("%s: 設定の記録（_params.json）がないので飛ばします" % os.path.basename(path))
            continue
        used = json.load(open(pj, encoding="utf-8"))["all"]
        if used.get("SPEED_CTRL") != 2:
            print("%s: モデルを使う制御（SPEED_CTRL 2）ではないので飛ばします" % os.path.basename(path))
            continue
        want = {k: p[k] for k in FIRMWARE}
        want["K_MOTOR"] = k_motor(p)
        diff = ["%s 車 %g / モデル %g" % (k, used[k], v) for k, v in want.items() if abs(used.get(k, float("nan")) - v) > 1e-3]
        rest = AR.rest_voltage(path)
        r = AR.analyze(path)
        real = st.median(r["two_laps_s"]) if r["two_laps_s"] else None
        P = {TO_SIM[k]: used[k] for k in TO_SIM if k in used and not (k == "V_TARGET" and used[k] == 0)}
        J = [(P, car, rest - p["dv"] + dv, p["mass"] / 1000 + ms - 0.137, mt, dz, sd, p["suck"], p["ohm"]) for car, dv, ms, mt, dz, sd in Q.scen(n, 177)]
        with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
            got = [t for t in ex.map(sim_laps, J, chunksize=2) if t]
        pred = st.median(got) if got else None
        gap = (real - pred) / pred if real and pred else None
        battery = "範囲内" if p["low"] - 0.05 <= rest <= p["full"] + 0.05 else "範囲外（%.2f〜%.2f V）" % (p["low"], p["full"])
        name = os.path.basename(path)
        print("\n%s  （設計案「%s」と照合）" % (name, B.CASES[case][0]))
        print("  設定      %s" % ("一致" if not diff else "不一致 %d 件：%s" % (len(diff), "、".join(diff))))
        print("  電池      静止 %.2f V、%s" % (rest, battery))
        if gap is None:
            print("  予測      比べられません（実走 %s、予測 %s）" % (real, pred))
        else:
            print("  予測      実走 %.2f s / 予測 %.2f s（2 周分）、差 %+.1f%%%s" % (real, pred, 100 * gap, "  ← 大きい" if abs(gap) > LIMIT else ""))
        rows.append(dict(checked=datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), run=name, model=B.NAME, case=case, settings="一致" if not diff else "; ".join(diff),
                         rest_V=rest, battery=battery, real_two_laps_s=real and round(real, 3), sim_two_laps_s=pred and round(pred, 3),
                         gap_pct=None if gap is None else round(100 * gap, 1), sim_finished=len(got), sim_runs=n))
    log = os.path.join(HERE, "real_check.csv")
    new = not os.path.exists(log)
    with open(log, "a", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]) if rows else ["run"])
        if new and rows:
            w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what not in ("command", "check"):
        sys.exit(__doc__)
    case, p = option()
    if what == "command":
        command(case, p)
    else:
        paths = [a for a in sys.argv[2:] if a.endswith(".csv")]
        if not paths:
            paths = sorted(glob.glob(os.path.join(RUNS, "Mini4AI_fastest_*.csv")))[-1:]
        check([os.path.abspath(x) for x in paths], case, p)
