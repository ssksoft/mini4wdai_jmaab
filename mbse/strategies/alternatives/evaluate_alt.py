# -*- coding: utf-8 -*-
"""Evaluate the design alternatives for the platform's FSS2025 car (f25_stop.py) the same way as the adopted design
(evaluate.py): practice run for the map, tuning on seeds 100-123, evaluation on seeds 1000-1039, verdicts from the
requirements' targets in the ledger.  Then compare the compliance with the system requirements before and after.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/alternatives/evaluate_alt.py     (a few minutes)

Compliance:  requirements met / 12 platform requirements (the other competitions' results are taken from the ledger:
their variants and the core are not changed), and the share of runs that meet each target on their own.
"""
import csv
import json
import os
import random
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
STRAT = os.path.dirname(HERE)
sys.path[:0] = [STRAT, os.path.join(os.path.dirname(STRAT), "trace")]
sys.dont_write_bytecode = True
import aift_eval as E  # noqa: E402
import evaluate as EV  # noqa: E402
import tracelib  # noqa: E402
from alternatives import f25_stop as F  # noqa: E402

CAR = EV.CARS["FSS2025"]
KEYS = ("high", "curve", "mid", "small")
GRID = dict(A=dict(stop=dict(a_stop=(0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.4, 2.8))),
            B=dict(stop=dict(a_stop=(1.2, 1.6, 2.0), margin=(0.04, 0.06, 0.08, 0.12), v_creep=(0.03, 0.04, 0.05, 0.07))),
            C=dict(stop=dict(a_stop=(0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.4, 2.8))),
            D=dict(stop=dict(a_stop=(1.2, 1.6, 2.0), margin=(0.04, 0.06, 0.08, 0.12), v_creep=(0.03, 0.04, 0.05, 0.07))))
for k in GRID:
    GRID[k]["rally"] = dict(pace=(1.04, 1.08, 1.12, 1.16, 1.2))
NAMES = dict(A="A 値の探し直し", B="B スタートの線のセンサー", C="C 車輪の回転センサー", D="D 線のセンサー＋回転センサー")


def variant(alt, event, lim, args):
    v = F.ALTS[alt][event]()
    v.lim = dict(v.lim, **lim)
    v.mode_args = dict(v.mode_args, **args)
    return v


def runs(alt, event, lim, args, cmap, seeds):
    v = variant(alt, event, lim, args)
    return [E.run(F.Controller(v, cmap), random.Random(s), event, sensors=v.sensors, **CAR) for s in seeds]


def tune(alt, event, cmap):
    """the same coordinate search as evaluate.py, then the event settings over the alternative's grid"""
    lim, args = dict(F.ALTS[alt][event].lim), {}
    best = EV.merit(runs(alt, event, lim, args, cmap, EV.TUNE_SEEDS), event)
    for k in KEYS:
        base = lim[k]
        for f in (0.94, 0.97, 1.03, 1.06):
            trial = dict(lim, **{k: base * f})
            m = EV.merit(runs(alt, event, trial, args, cmap, EV.TUNE_SEEDS), event)
            if m > best + 1e-9:
                best, lim = m, trial
    for k, vals in GRID[alt][event].items():
        for v in vals:
            trial = dict(args, **{k: v})
            m = EV.merit(runs(alt, event, lim, trial, cmap, EV.TUNE_SEEDS), event)
            if m > best + 1e-9:
                best, args = m, trial
    return lim, args


def per_run(R, event):
    """share of runs that meet the targets on their own (score 80, no course-out)"""
    sc = E.score_stop if event == "stop" else E.score_rally
    return dict(run_score80=round(sum(sc(r) >= 80 for r in R) / len(R), 3),
                run_no_out=round(sum(not r["failed"] for r in R) / len(R), 3))


def platform_reqs():
    return sorted(k for k, n in tracelib.needs_src().items() if n["type"] == "req" and k.startswith("PSR_"))


def compliance(verdicts_by_case):
    """requirements met: a requirement passes when every case that checks it passes"""
    out = {}
    for case, vd in verdicts_by_case.items():
        for r, v in vd.items():
            out.setdefault(r, []).append(v)
    reqs = platform_reqs()
    met = [r for r in reqs if out.get(r) and all(v == "pass" for v in out[r])]
    return len(met), len(reqs), met


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    adopted = json.load(open(os.path.join(tracelib.RESULTS, "strategy_platform.json"), encoding="utf-8"))
    base_cases = {r["case"]: r["verdicts"] for r in adopted}
    n0, total, met0 = compliance(base_cases)
    print("採用中の設計：要求 %d / %d を満たす" % (n0, total))
    rec, rows = [], []
    base = {r["case"]: r for r in adopted}
    for ev in ("stop", "rally"):
        r = base["VC_P_F25_" + ev.upper()]
        rows.append(dict(alt="採用中", event=ev, **{k: v for k, v in r["values"].items() if k != "ran"}))
    for alt in "ABCD":
        cmap = F.practice(F.ALTS[alt]["stop"](), random.Random(5), E.run, **CAR)
        cases = dict(base_cases)
        for ev in ("stop", "rally"):
            lim, args = tune(alt, ev, cmap)
            R = runs(alt, ev, lim, args, cmap, EV.EVAL_SEEDS)
            sm = EV.summary(R, ev)
            pr = per_run(R, ev)
            values = dict(sm, ran=1 if sm["score"] > 0 else 0)
            vc = "VC_ALT_%s_F25_%s" % (alt, ev.upper())
            verdicts = {q: tracelib.judge(q, values) for q in tracelib.split_ids(tracelib.needs_src()[vc]["fields"]["verifies"])}
            cases["VC_P_F25_" + ev.upper()] = verdicts                 # this alternative in place of the adopted variant
            tuned = " ".join("%s=%.3g" % kv for kv in dict(lim, **args).items())
            val = ("平均 %.1f 点、止まる位置のずれ 中央値 %s mm、3 周 %s 秒" % (sm["score"], sm["stop_mm"], sm["t3"]) if ev == "stop"
                   else "平均 %.1f 点、目標とのずれ 平均 %s 秒" % (sm["score"], sm["err_s"]))
            val += "、コースアウト %d / %d 回、80 点以上の走行 %.0f%%（調整：%s）" % (sm["fails"], sm["runs"], 100 * pr["run_score80"], tuned)
            rec.append(dict(id="RES_ALT_%s_F25_%s" % (alt, ev.upper()), case=vc, title="%s：種目 %s" % (NAMES[alt], 1 if ev == "stop" else 2),
                            outcome="pass" if all(v == "pass" for v in verdicts.values()) else "fail",
                            verdicts=verdicts, values=dict(values, **pr), value=val))
            rows.append(dict(alt=alt, event=ev, tuned=tuned, **sm, **pr))
            print("%-24s %-6s %s %s %s" % (NAMES[alt], ev, sm, pr, verdicts), flush=True)
        n, _, met = compliance(cases)
        rec[-1]["compliance"] = rec[-2]["compliance"] = "%d/%d" % (n, total)
        print("  -> 要求 %d / %d を満たす（採用中 %d / %d）" % (n, total, n0, total), flush=True)
    print("->", tracelib.record("alt_f25_stop", rec, depends=["SIM_AIFT_EVAL", "IMPL_PF", "IMPL_ALT"]))
    with open(os.path.join(HERE, "results_alt.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
