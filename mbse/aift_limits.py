# -*- coding: utf-8 -*-
"""Course-out speed of each AI-FT course piece, for the current car and for part changes (3D physics, MuJoCo).

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/aift_limits.py        -> mbse/aift_limits.csv + table

Pieces and physics: 3dsim/mini4wd_course/mjsim/aift_pieces.py.  The car is held at a set speed (ideal AI); the
highest set speed that passes is found by bisection (2 cm/s).  For the slope the speed at the crest is also given,
because the evaluation simulator's threshold V_SLOPE is a crest speed.
"""
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REPO, "3dsim", "mini4wd_course", "mjsim"))
sys.dont_write_bytecode = True

BASE = dict(mass=0.137)
DESIGNS = [   # (group, label, changes to the current car: MA + Mach-Dash PRO, 137 g, 24 mm tyres, 13 mm rollers)
    ("基準", "今の車", {}),
    ("重心", "3 mm 低い", dict(com_dz=-0.011)), ("重心", "3 mm 高い", dict(com_dz=-0.005)),
    ("重心", "5 mm 前", dict(com_dx=0.005)), ("重心", "5 mm 後ろ", dict(com_dx=-0.005)),
    ("重さ", "15 g 重い（低い位置）", dict(mass=0.152, com_dz=-0.010)), ("重さ", "15 g 軽い", dict(mass=0.122)),
    ("タイヤ", "中径 26 mm", dict(tire_d=0.026)), ("タイヤ", "大径 31 mm", dict(tire_d=0.031)),
    ("タイヤ", "グリップ +20%", dict(mu_tire=1.2)), ("タイヤ", "グリップ -20%", dict(mu_tire=0.8)),
    ("ローラー", "直径 19 mm", dict(roller_r=0.0095, roller_y=0.0485 - 0.0095)),
    ("ローラー", "直径 9 mm", dict(roller_r=0.0045, roller_y=0.0485 - 0.0045)),
    ("ローラー", "前後に 5 mm 広げる", dict(roller_front_x=0.0765, roller_rear_x=-0.0765)),
    ("ローラー", "壁の抵抗 -50%", dict(mu_wall=0.03)),
    ("吸引", "吸引ファン 0.5 倍", dict(downforce=0.5)), ("吸引", "吸引ファン 1 倍", dict(downforce=1.0)),
]


def job(a):
    import aift_pieces as A
    (g, lab, ch), piece = a
    segs, kind = A.pieces()[piece]
    v, why, info = A.limit(segs, dict(BASE, **ch))
    vc = None
    if A.pieces()[piece][0][1]["kind"] == "slope" and 0 < v < 8.0:
        ok, _, i2 = A.trial(A.build(segs, dict(BASE, **ch)), v)
        vc = i2.get("v_crest")
    return dict(group=g, design=lab, piece=piece, kind=kind, v_limit=round(v, 2), v_crest=None if vc is None else round(vc, 2), fail=why)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    import aift_pieces as A
    names = list(A.pieces())
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 1)) as ex:
        rows = list(ex.map(job, [(d, p) for d in DESIGNS for p in names]))
    with open(os.path.join(HERE, "aift_limits.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("%-10s %-22s " % ("", "") + " ".join("%12s" % n for n in names))
    for g, lab, _ in DESIGNS:
        r = {x["piece"]: x for x in rows if x["design"] == lab}
        print("%-10s %-22s " % (g, lab) + " ".join("%12s" % ("%.2f%s" % (r[n]["v_limit"], "" if r[n]["v_crest"] is None else "(%.2f)" % r[n]["v_crest"])) for n in names))
    print("\n失敗の仕方（今の車）:", {x["piece"]: x["fail"] for x in rows if x["design"] == "今の車"})
