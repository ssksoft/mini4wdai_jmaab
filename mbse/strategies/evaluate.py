# -*- coding: utf-8 -*-
"""Tune and evaluate both strategies on the three competitions, and leave the results in the traceability ledger.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/evaluate.py      (a few minutes)

Same procedure for both strategies:
  tuning      on seeds 100-123: coordinate search of the limits (x0.94 ... x1.06), then the event setting (stop / rally);
              merit = mean laps, minus a penalty for turning over and for more than 0.3 course-outs per run
  evaluation  on seeds 1000-1039 (other car conditions than the tuning), 40 runs per case
The platform first makes its map on one practice run (30 s) and keeps it for all runs.
"""
import csv
import difflib
import os
import random
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), "trace")]
sys.dont_write_bytecode = True
import aift_eval as E  # noqa: E402
from dedicated import fss2025, fss2026, gat2026  # noqa: E402
from pf import controller as PF  # noqa: E402

TUNE_SEEDS, EVAL_SEEDS = range(100, 124), range(1000, 1040)
CARS = dict(GAT2026=dict(power="nimh32", motor="pro"), FSS2026=dict(power="li43", motor="fa130"),
            FSS2025=dict(power="nimh32", motor="pro"))
KEYS = dict(D=("slope", "curve", "lc", "wave"), P=("high", "curve", "mid", "small"))
BASE = dict(D=dict(gat=gat2026, fss26=fss2026, fss25=fss2025))


def make(strategy, comp, lim, final=False, event=None, cmap=None, ev=None):
    """a fresh controller of one strategy for one competition"""
    if strategy == "D":
        if comp == "GAT2026":
            c = gat2026.Controller(**lim)
        elif comp == "FSS2026":
            c = fss2026.Controller(final=final, **lim)
        else:
            c = fss2025.Controller(event, **lim)
        if ev:
            for k, v in ev.items():
                setattr(c.event, k, v)
        return c
    variant = comp if comp != "FSS2025" else "FSS2025_" + event
    c = PF.Controller(variant, cmap, final=final, **lim)
    if ev:
        for k, v in ev.items():
            setattr(c.mode, k, v)
    return c


def base_lim(strategy, comp, event=None):
    if strategy == "D":
        mod = dict(GAT2026=gat2026, FSS2026=fss2026, FSS2025=fss2025)[comp]
        return dict(mod.Planner(mod.Course()).lim)
    var = PF.VARIANTS[comp if comp != "FSS2025" else "FSS2025_" + event]()
    return dict(var.lim)


def runs(strategy, comp, lim, seeds, mode="endurance", final=False, event=None, cmap=None, ev=None):
    car = dict(CARS[comp], friction=0.85 if final else 1.0)
    return [E.run(make(strategy, comp, lim, final, event, cmap, ev), random.Random(s), mode, **car) for s in seeds]


def merit(R, mode):
    if mode == "endurance":
        outs = st.mean(len(r["outs"]) for r in R)            # the requirement allows 0.5 course-outs per run
        return st.mean(r["laps"] for r in R) - 5 * sum(r["dnf"] for r in R) / len(R) - 2 * max(0.0, outs - 0.3)
    return st.mean((E.score_stop if mode == "stop" else E.score_rally)(r) for r in R)


def tune(strategy, comp, mode="endurance", event=None, cmap=None):
    lim, ev = base_lim(strategy, comp, event), {}
    best = merit(runs(strategy, comp, lim, TUNE_SEEDS, mode, event=event, cmap=cmap), mode)
    for k in KEYS[strategy]:
        base = lim[k]
        for f in (0.94, 0.97, 1.03, 1.06):
            trial = dict(lim, **{k: base * f})
            m = merit(runs(strategy, comp, trial, TUNE_SEEDS, mode, event=event, cmap=cmap), mode)
            if m > best + 1e-9:
                best, lim = m, trial
    if mode in ("stop", "rally"):
        key, vals = ("A_STOP", (1.2, 1.4, 1.6, 1.8, 2.0)) if mode == "stop" else ("PACE", (1.04, 1.08, 1.12, 1.16, 1.2))
        for v in vals:
            m = merit(runs(strategy, comp, lim, TUNE_SEEDS, mode, event=event, cmap=cmap, ev={key: v}), mode)
            if m > best + 1e-9:
                best, ev = m, {key: v}
    return lim, ev


def summary(R, mode):
    out = dict(runs=len(R))
    if mode == "endurance":
        laps = sorted(r["laps"] for r in R)
        out.update(laps=round(st.mean(laps), 2), laps_p10=laps[len(laps) // 10], outs=round(st.mean(len(r["outs"]) for r in R), 2),
                   dnf=sum(r["dnf"] for r in R))
    elif mode == "stop":
        ok = [r for r in R if not r["failed"] and r.get("stop_mm") is not None]
        out.update(score=round(st.mean(E.score_stop(r) for r in R), 1), fails=len(R) - len(ok),
                   stop_mm=round(st.median(r["stop_mm"] for r in ok), 0) if ok else None,
                   t3=round(st.mean(r["t3"] for r in ok), 2) if ok else None)
    else:
        ok = [r for r in R if not r["failed"] and r.get("t3") is not None]
        out.update(score=round(st.mean(E.score_rally(r) for r in R), 1), fails=len(R) - len(ok),
                   err_s=round(st.mean(abs(r["t3"] - E.RALLY_TARGET) for r in ok), 3) if ok else None)
    return out


def loc(path):
    """lines of code (no blank lines, comments or docstring-only lines are kept simple: blank and # lines dropped)"""
    with open(path, encoding="utf-8") as fh:
        return sum(1 for ln in fh if ln.strip() and not ln.strip().startswith("#"))


def changed_lines(a, b):
    with open(a, encoding="utf-8") as fa, open(b, encoding="utf-8") as fb:
        d = difflib.unified_diff(fa.read().splitlines(), fb.read().splitlines(), lineterm="", n=0)
        return sum(1 for ln in d if ln[:1] in "+-" and not ln.startswith(("+++", "---")))


# The target values are not written here: each requirement's ':target:' in the ledger (mbse/trace/strategy/*.md) is
# read by tracelib.judge, for the requirements the evaluation case verifies (':verifies:'). One place for each value.

if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    import tracelib
    rel = lambda p: os.path.relpath(p, tracelib.ROOT).replace(os.sep, "/")
    D_FILES = {c: rel(m.__file__) for c, m in dict(GAT2026=gat2026, FSS2026=fss2026, FSS2025=fss2025).items()}
    P_FILES = [rel(os.path.join(HERE, "pf", f)) for f in ("core.py", "modes.py", "variants.py", "controller.py")]

    pmap = {c: PF.practice(c if c != "FSS2025" else "FSS2025_stop", random.Random(5), E.run, **CARS[c]) for c in CARS}
    rows, rec = [], {"D": [], "P": []}
    names = dict(D="専用設計", P="プラットフォーム")
    for s in "DP":
        for comp in ("GAT2026", "FSS2026", "FSS2025"):
            cm = pmap[comp] if s == "P" else None
            if comp == "FSS2025":
                cases = [("stop", "stop", False), ("rally", "rally", False)]
            elif comp == "FSS2026":
                cases = [("endurance", None, False), ("endurance", None, True)]
            else:
                cases = [("endurance", None, False)]
            lim = ev = None
            for mode, event, final in cases:
                if not final:
                    lim, ev = tune(s, comp, mode, event, cm)
                R = runs(s, comp, lim, EVAL_SEEDS, mode, final, event, cm, ev)
                sm = summary(R, mode)
                tag = comp + ("_final" if final else "") + ("_" + event if event else "")
                rows.append(dict(strategy=names[s], case=tag, tuned=" ".join("%s=%.3g" % kv for kv in dict(lim, **ev).items()), **sm))
                print("%-10s %-20s %s" % (names[s], tag, sm), flush=True)
                # verdict against the requirements, from the ledger: the case's ':verifies:' and each requirement's ':target:'
                short = dict(GAT2026="G26", FSS2026="F26", FSS2025="F25")[comp]
                vc = "VC_%s_%s%s" % ("D" if s == "D" else "P", short, "_FINAL" if final else ("_" + event.upper() if event else ""))
                if mode == "endurance":
                    val = "平均 %.2f 周（下位 10%% %d 周）、コースアウト 平均 %.2f 回、転倒 %d / %d 回" % (sm["laps"], sm["laps_p10"], sm["outs"], sm["dnf"], sm["runs"])
                elif mode == "stop":
                    val = "平均 %.1f 点、止まる位置のずれ 中央値 %s mm、3 周 %s 秒、コースアウト %d / %d 回" % (sm["score"], sm["stop_mm"], sm["t3"], sm["fails"], sm["runs"])
                else:
                    val = "平均 %.1f 点、目標とのずれ 平均 %s 秒、コースアウト %d / %d 回" % (sm["score"], sm["err_s"], sm["fails"], sm["runs"])
                values = dict(sm, ran=1 if (sm.get("laps") or sm.get("score") or 0) > 0 else 0)
                verdicts = {}
                for r in tracelib.split_ids(tracelib.needs_src()[vc]["fields"].get("verifies")):
                    j = tracelib.judge(r, values)
                    if j is None:
                        raise SystemExit("%s が検証する %s に、測った値で判定できる target がありません" % (vc, r))
                    verdicts[r] = j
                verdict = all(v == "pass" for v in verdicts.values())
                rec[s].append(dict(id="RES_" + vc[3:], case=vc, outcome="pass" if verdict else "fail", verdicts=verdicts, values=values,
                                   title="%s %s" % (names[s], tag), value=val + "（調整：%s）" % rows[-1]["tuned"]))
    m = {c: pmap[c] for c in pmap}
    map_err = max(abs(x.L / E.LAP_M - 1) if x else 1.0 for x in m.values())
    ok_map = tracelib.judge("PSR_C_01", dict(map_err=map_err)) == "pass"
    rec["P"].append(dict(id="RES_P_MAP", case="VC_P_MAP", title="練習走行で地図ができる", verdicts={"PSR_C_01": "pass" if ok_map else "fail"},
                         values=dict(map_err=round(map_err, 4)),
                         outcome="pass" if ok_map else "fail",
                         value="地図の 1 周の長さ " + ", ".join("%s %.2f m" % (c, x.L) if x else "%s できない" % c for c, x in m.items())
                               + "（本当は %.2f m）、カーブ %s 個" % (E.LAP_M, ", ".join(str(len(x.curves)) if x else "-" for x in m.values()))))
    print("->", tracelib.record("strategy_dedicated", rec["D"], depends=["SIM_AIFT_EVAL"] + ["IMPL_D_" + c for c in D_FILES]))
    print("->", tracelib.record("strategy_platform", rec["P"], depends=["SIM_AIFT_EVAL", "IMPL_PF"]))

    with open(os.path.join(HERE, "results.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0]).index(k) if k in rows[0] else 99)
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)

    print("\n実装の大きさ（行数。空行とコメント行を除く）")
    d_tot = sum(loc(os.path.join(tracelib.ROOT, f)) for f in D_FILES.values())
    print("  専用設計: " + ", ".join("%s %d" % (c, loc(os.path.join(tracelib.ROOT, f))) for c, f in D_FILES.items()) + "  合計 %d" % d_tot)
    p_core = sum(loc(os.path.join(tracelib.ROOT, f)) for f in P_FILES if not f.endswith("variants.py"))
    p_var = loc(os.path.join(HERE, "pf", "variants.py"))
    print("  プラットフォーム: 共通 %d、バリアント %d  合計 %d" % (p_core, p_var, p_core + p_var))
    g = os.path.join(HERE, "dedicated", "gat2026.py")
    print("  2 台目以降を作るときに書いた行：専用設計 FSS2026 %d 行、FSS2025 %d 行（GAT2026 からの差分）"
          % (changed_lines(g, os.path.join(HERE, "dedicated", "fss2026.py")), changed_lines(g, os.path.join(HERE, "dedicated", "fss2025.py"))))
