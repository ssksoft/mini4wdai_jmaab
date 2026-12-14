# -*- coding: utf-8 -*-
"""Can the slope jump be tamed?  Slope limit of jump countermeasures on the AI-FT slope piece (3D physics, MuJoCo).

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/jump_measures.py       -> mbse/jump_measures.csv

Car: the optimal commercial set-up (24 mm tyres, 19 mm ball-bearing rollers 5 mm farther out, 137 g).
Countermeasures (aift_pieces.py):
  air brake / air drive   motor full brake (or full power) while airborne: the drive train's reaction torque
                          pitches the car nose down (or up).  Control only, no part.
  brake sponge            a pad under the chassis (front, centre or rear) 1-3 mm above the track, friction 0.6;
                          it touches the track only where the road bends (foot and crest of the slope, landing)
  suction fan             downforce while on the track (reference only: not a Mini 4WD part)
The car is held at a set speed up to the slope (ideal AI); the highest set speed whose every start variant (15) lands
within 0.55 m of the crest is found by bisection.  Landing = first contact of any part of the car with the track
(aift_pieces.JUMP_BY_CONTACT); after a braked flight the tyres take back the drive train's lost speed on touchdown.  Reported: that approach speed, the speed at the crest, and the
time from the foot of the slope to 0.8 m after it at that speed (what the lap time sees).
"""
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, "3dsim", "mini4wd_course", "mjsim")]
sys.dont_write_bytecode = True
import design_limits as DL  # noqa: E402

BASE = DL.design(("t24", "w0", "r19b", "sW", "m137"))
MEASURES = [
    ("対策なし", {}),
    ("空中でブレーキ（機首下げ）", dict(air_mode="brake")),
    ("空中で全開（機首上げ）", dict(air_mode="drive")),
    ("空中でブレーキ ＋ 前に 5 g", dict(air_mode="brake", com_dx=0.005, mass=0.142)),
    ("ブレーキスポンジ 後ろ 1 mm", dict(pad_clear=0.001, pad_x=-0.060)),
    ("ブレーキスポンジ 後ろ 2 mm", dict(pad_clear=0.002, pad_x=-0.060)),
    ("ブレーキスポンジ 後ろ 3 mm", dict(pad_clear=0.003, pad_x=-0.060)),
    ("ブレーキスポンジ 中央 1 mm", dict(pad_clear=0.001, pad_x=0.0)),
    ("ブレーキスポンジ 中央 2 mm", dict(pad_clear=0.002, pad_x=0.0)),
    ("ブレーキスポンジ 前 1 mm", dict(pad_clear=0.001, pad_x=0.060)),
    ("ブレーキスポンジ 前 2 mm", dict(pad_clear=0.002, pad_x=0.060)),
    ("中央 1 mm ＋ 空中でブレーキ", dict(pad_clear=0.001, pad_x=0.0, air_mode="brake")),
    ("（参考）吸引ファン 0.5 倍", dict(downforce=0.5)),
    ("（参考）吸引ファン 1 倍", dict(downforce=1.0)),
]


def job(item):
    import aift_pieces as A
    A.STARTS = DL.STARTS
    label, ch = item
    des = dict(BASE, **ch)
    segs = A.pieces()["slope"][0]
    v, vc = DL.slope_limit(A, segs, des, lo=1.5, hi=4.5)
    model = A.build(segs, des)
    ok, _, info = A.trial(model, v)
    # time over the slope: from the foot (feature start) to 0.8 m after the slope piece, at the limit speed
    t_slope = slope_time(A, model, v)
    return dict(measure=label, v_approach=round(v, 3), v_crest=round(vc or 0, 3), jump_m=round(info.get("jump", 0), 3),
                t_slope=round(t_slope, 3))


def slope_time(A, model, v):
    import mujoco
    import numpy as np
    m, ds, pt = model
    s0 = pt["feat0"]
    s1 = s0 + 2 * A.E.SLOPE_UP + 0.10 + 0.8
    t_in = t_out = None
    # re-run the trial loop cheaply: sample the car's progress with a recorder hook
    rec = []
    orig = A.mujoco.mj_step

    def step(mm, dd):
        orig(mm, dd)
        rec.append(dd.xpos[mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_BODY, "car")].copy())
    A.mujoco.mj_step = step
    try:
        A.trial(model, v)
    finally:
        A.mujoco.mj_step = orig
    P, S = pt["p"], pt["s"]
    for i, x in enumerate(rec):
        s = S[int(np.argmin(np.sum((P - x) ** 2, axis=1)))]
        if t_in is None and s >= s0:
            t_in = i * A.MJ.DT
        if t_out is None and s >= s1:
            t_out = i * A.MJ.DT
            break
    return (t_out - t_in) if t_in is not None and t_out is not None else float("nan")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    with ProcessPoolExecutor(min(len(MEASURES), max(2, (os.cpu_count() or 4) - 1))) as ex:
        rows = list(ex.map(job, MEASURES))
    with open(os.path.join(HERE, "jump_measures.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print("%-28s 進入 %.2f m/s  頂上 %.2f m/s  飛距離 %.2f m  スロープの通過 %.3f s" % (
            r["measure"], r["v_approach"], r["v_crest"], r["jump_m"], r["t_slope"]))
