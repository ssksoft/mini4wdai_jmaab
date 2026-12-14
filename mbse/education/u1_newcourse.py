"""Learning vs fixed ramp speed on course layouts the teams have not seen (fixed values were tuned on the usual oval)."""
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("LAPS", "10")
import learn_test as LT

LAYOUTS = {   # name: (layout, start pieces (placed index of a straight))
    "いつものコース": ("LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R", (8, 0)),
    "長円A（坂の前に直線）": ("LC_UP,LC_DOWN,S,R,R,R,R,S,S,S,S,R,R,R,R,S", (9, 16)),
    "長円B（坂の後に直線2本）": ("LC_UP,LC_DOWN,S,S,R,R,R,R,S,S,S,S,R,R,R,R", (10, 3)),
}
STRATS = {
    "慎重 2.8/+0.25": dict(VR0=2.8, VR_UP=0.25),
    "強気 3.6/+0.25 さらに敏感": dict(VR0=3.6, VR_UP=0.25, HOLD_G=1.0, WARN_G=2.5),
    "最強気 4.0/+0.4 軽い衝撃で止める": dict(VR0=4.0, VR_UP=0.4, HOLD_G=1.5),
    "固定 4.0 (学習なし)": dict(VR0=4.0, VR_UP=0.0, VR_DOWN=0.0),
    "固定 4.4 (学習なし)": dict(VR0=4.4, VR_UP=0.0, VR_DOWN=0.0),
}
ONLY = os.environ.get("ONLY")


def run(a):
    name, lay, piece, lane, rev, j = a
    LT.EXTRA, LT.LAYOUT = STRATS[name], LAYOUTS[lay][0]
    LT.TAG = "nc/%d_%d" % (list(STRATS).index(name), list(LAYOUTS).index(lay))
    r = LT.run(("real_v6_learn.py", piece, lane, rev, j))
    return (name, lay) + tuple(r[0][1:]), r[1], r[2], r[3]


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    ncar = int(os.environ.get("NCAR", "10"))
    strats = [s for s in STRATS if not ONLY or s.startswith(ONLY)]
    jobs = [(n, lay, p, ln, rv, j) for n in strats for lay, (_, ps) in LAYOUTS.items() for p in ps
            for ln in (1, -1) for rv in (False, True) for j in range(ncar)]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        R = list(ex.map(run, jobs, chunksize=2))
    json.dump(R, open(os.path.join(LT.RES, os.environ.get("OUTJ", "newcourse2.json")), "w", encoding="utf-8"), ensure_ascii=False)
    import statistics as st
    for n in strats:
        for lay in LAYOUTS:
            rs = [r for r in R if r[0][0] == n and r[0][1] == lay]
            f = [r[1] for r in rs if r[2]]
            print("%-24s %-14s 完走 %2d/%d  10周 %s" % (n, lay, len(f), len(rs), "%.2f s" % st.mean(map(sum, f)) if f else "-"))
