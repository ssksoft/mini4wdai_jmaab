# -*- coding: utf-8 -*-
"""Limit speed of each section of the oval home circuit (the course the real car runs on), for commercial set-ups.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/oval_limits.py           -> mbse/oval_limits.csv (about 1 h)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/oval_limits.py --report  -> tables from the CSV

Sections (as the real car's controller real_v4 / firmware SPEED_CTRL=2 names them):
  RAMP  lane-change climb (inner lane goes up over the bridge and lands in the outer lane)   -> V_RAMP
  OUT   outer-lane curves                                                                     -> V_OUT
  X     crossing (outer lane passes under the bridge to the inner lane)                       -> V_X
  IN    inner-lane curves                                                                     -> V_IN
The car runs 4 circuits from rest on the real course mesh (m4wd_mj.py, the 3D model checked against the real runs).
An ideal speed controller that knows the car's true place holds the TEST speed in one section and a safe speed in
the others (RAMP 2.8, others 3.6 m/s), braking at 6 m/s^2 before each section.  On the climb it does what the real
controller does: once the car starts to climb it brakes for BRAKE_S (0.16 s, NIMH_SET of race_endurance.py) at
BRAKE_A (5 m/s^2, about the Mach-Dash PRO's short brake at 3 m/s), then holds the outer-curve speed; so the RAMP
limit is the speed at the foot of the climb, as V_RAMP.  Limit of a section = the speed at which
the course-out chance of a run (4 circuits) first reaches 10 % (3-point moving average over a grid of speeds with 16
random starts each: lateral offset, heading, roller drag): above about 4.5 m/s passing and failing alternate at random, so the first
failure says little.  A course-out anywhere counts.  Course-out as m4wd_mj (turned over 0.5 s, below the floor, outside the course).

Design space (commercial parts and simple modifications):
  tyres    24 / 26 / 31 mm (chassis and rollers rise with the tyre radius: aift_pieces.car_geoms)
  rollers  13 mm plastic / 13 mm bearing / 19 mm bearing (race_endurance.py: wall drag x1 / x0.6, +4 / +6 g)
  stance   rollers +-71.5 mm / +-76.5 mm (wide plates)
  mass     standard / lightened -8 g
  grip     tyre grip x0.7 (low-friction rubber, assumed) / x1.0 / x1.3 (soft rubber, assumed)
The motor and gear do not enter: the speed is held ideally (what the controller should hold).
"""
import csv
import itertools
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REPO, "3dsim", "mini4wd_course", "mjsim"))
sys.dont_write_bytecode = True
OUT_CSV = os.path.join(HERE, "oval_limits.csv")

SECTIONS = ("RAMP", "OUT", "X", "IN")
SAFE = dict(RAMP=2.8, OUT=3.6, X=3.6, IN=3.6)
START_V = dict(RAMP=2.8, OUT=3.6, X=3.6, IN=3.6)
A_BRAKE = 6.0
BRAKE_S, BRAKE_A = 0.16, 5.0
DEBUG = bool(os.environ.get("OVAL_DEBUG"))
LC_X = (0.0, 0.93)                 # lane-change zone along x [m] (top side, y ~ 0); curves centred at x 0 and 0.93
CY = -0.497                        # y of the curve centres
R_SPLIT = 0.497                    # lane boundary radius (walls 0.380 / 0.497 / 0.614)
R_LANE = dict(IN=0.4385, OUT=0.5555)
TYRES = {"t24": 0.024, "t26": 0.026, "t31": 0.031}
ROLLERS = {"r13p": (0.0065, 1.0, 0.0), "r13b": (0.0065, 0.6, 0.004), "r19b": (0.0095, 0.6, 0.006)}
STANCES = {"s0": 0.0715, "sW": 0.0765}
MASSES = {"m0": 0.0, "mL": -0.008}
GRIPS = {"g07": 0.7, "g10": 1.0, "g13": 1.3}
STARTS = [(dy, dyaw, mw) for mw in (0.03, 0.06) for dy, dyaw in ((0.0, 0.0), (0.3, 1.0), (-0.3, -1.0), (0.0, 2.0))]
LABEL = dict(t24="小径 24 mm", t26="中径 26 mm", t31="大径 31 mm", r13p="13mmプラ", r13b="13mmベアリング", r19b="19mmベアリング",
             s0="標準", sW="ワイド", m0="標準", mL="肉抜き -8g", g07="グリップ×0.7", g10="グリップ×1.0", g13="グリップ×1.3")


def design(key, mw=0.06):
    t, r, s, m, g = key
    rr, wf, dm = ROLLERS[r]
    return dict(mass=0.137 + dm + MASSES[m], tire_d=TYRES[t], tire_r=TYRES[t] / 2, roller_r=rr, roller_y=0.0485 - rr,
                mu_wall=mw * wf, roller_front_x=STANCES[s], roller_rear_x=-STANCES[s], mu_tire=GRIPS[g])


_MODEL = [None, None]                 # one model per worker: the last set-up (the roller drag is set per start)


def model(ds):
    import m4wd_mj as MJ
    import aift_pieces as AP
    MJ._car_geoms = AP.car_geoms
    MJ.DEFAULT_DESIGN.setdefault("tire_d", 0.024)
    k = tuple(sorted((a, b) for a, b in ds.items() if a != "mu_wall"))
    if _MODEL[0] != k:
        m, dsf = MJ.build_model(dict(ds, mu_wall=0.06))
        rollers = [g for g in range(m.ngeom) if m.geom_condim[g] == 3]
        _MODEL[0], _MODEL[1] = k, (m, dsf, rollers)
    m, dsf, rollers = _MODEL[1]
    m.geom_friction[rollers, 0] = ds["mu_wall"]
    return m, dict(dsf, mu_wall=ds["mu_wall"])


def where(loc, lane_in_lc):
    """section of a position: (section or 'STR', lane 'IN'/'OUT', distance to the end of this piece [m], next section)"""
    x, y = loc[0], loc[1]
    if y > CY and LC_X[0] <= x <= LC_X[1]:                       # lane-change zone, moving +x
        sec = "RAMP" if lane_in_lc == "IN" else "X"
        nxt = "OUT" if sec == "RAMP" else "IN"
        return sec, nxt, LC_X[1] - x, nxt
    if x > LC_X[1] or x < LC_X[0]:                               # curves (clockwise)
        cx = LC_X[1] if x > LC_X[1] else LC_X[0]
        r = math.hypot(x - cx, y - CY)
        lane = "IN" if r < R_SPLIT else "OUT"
        th = math.degrees(math.atan2(y - CY, x - cx))
        rem = ((th + 90.0) if cx > 0 else (th - 90.0)) % 360.0     # degrees left to the end of this 180 deg curve
        if rem > 200.0:
            rem = 0.0
        nxt = lane if cx > 0 else ("RAMP" if lane == "IN" else "X")
        return lane, lane, math.radians(rem) * r, nxt
    lane = "IN" if y > -0.994 else "OUT"                         # bottom straight, moving -x
    return "STR", lane, x - LC_X[0], lane


def trial(ds, sec, v_test, start, laps=4, kp=10.0, t_max=14.0):
    """4 circuits from rest; True if no course-out"""
    import mujoco
    import numpy as np
    import m4wd_mj as MJ
    dy, dyaw, mw = start
    ds = dict(ds, mu_wall=ds["mu_wall"] / 0.06 * mw)
    m, dsf = model(ds)
    d = mujoco.MjData(m)
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "car")
    C = MJ.course()
    if dy or dyaw:
        d.qpos[0:3] += -C["fin_l"] * dy * 0.01
        q = d.qpos[3:7].copy(); dq = np.zeros(4)
        mujoco.mju_axisAngle2Quat(dq, np.array([0, 0, 1.0]), -math.radians(dyaw))
        mujoco.mju_mulQuat(d.qpos[3:7], dq, q)
    mujoco.mj_forward(m, d)
    mass, r_t, mu = dsf["mass"], dsf["tire_d"] / 2, dsf["mu_tire"]
    Ib = m.body_inertia[bid].copy()
    rg = np.zeros(1, np.int32)
    speed = dict(SAFE, **{sec: v_test})
    t, psi, yaw_prev, off_t, lane_lc, lane_prev = 0.0, 0.0, None, None, "IN", "IN"
    t_climb, landing, grounded_prev = None, False, True
    while t < t_max:
        R = d.xmat[bid].reshape(3, 3)
        loc, f, l, u = d.xpos[bid].copy(), R[:, 0].copy(), R[:, 1].copy(), R[:, 2].copy()
        vel, w = d.qvel[0:3].copy(), d.qvel[3:6].copy()
        vf = float(np.dot(vel, f))
        yaw = math.atan2(f[1], f[0])
        if yaw_prev is not None:
            psi += (yaw - yaw_prev + math.pi) % (2 * math.pi) - math.pi
        yaw_prev = yaw
        s, lane, dist_end, nxt = where(loc, lane_lc)
        if s in ("IN", "OUT", "STR"):
            lane_prev = lane
        elif lane_prev is not None:
            lane_lc, lane_prev = lane_prev, None                 # lane at the entry of the lane-change zone
        cur = speed[lane] if s == "STR" else speed[s]
        v_set = min(cur, math.sqrt(speed[nxt] ** 2 + 2 * A_BRAKE * max(0.0, dist_end - 0.03)))
        if s == "RAMP":
            if t_climb is None and loc[2] > 0.015:
                t_climb, landing = t, True
            if t_climb is not None:
                v_set = -1.0 if t - t_climb < BRAKE_S else SAFE["OUT"]
        else:
            t_climb = None
            if landing:                                  # bridge descent and landing: safe speed until back down
                if loc[2] < 0.012 and grounded_prev:
                    landing = False
                else:
                    v_set = min(v_set, SAFE["OUT"])
        start_p = loc + u * (0.025 + r_t - 0.012)
        dist = mujoco.mj_ray(m, d, start_p, -u, None, 1, bid, rg)
        grounded = 0 <= dist <= 0.035 + (r_t - 0.012)
        d.qfrc_applied[:] = 0.0
        grounded_prev = grounded
        if grounded:
            if v_set < 0.0:
                a = -min(BRAKE_A, mu * MJ.G) if vf > 0.0 else 0.0
            else:
                a = max(-mu * MJ.G, min(mu * MJ.G, kp * (v_set - vf)))
            mujoco.mj_applyFT(m, d, f * a * mass, np.zeros(3), d.xipos[bid], bid, d.qfrc_applied)
            fmax = mu * mass * MJ.G * 0.5
            wv = R @ w
            for ax in (0.04, -0.04):
                p = loc + f * ax + u * r_t
                vp = vel + np.cross(wv, p - d.xpos[bid])
                Fl = max(-fmax, min(fmax, -0.5 * mass * float(np.dot(vp, l)) / MJ.DT_UE * 0.8))
                mujoco.mj_applyFT(m, d, l * Fl, np.zeros(3), p, bid, d.qfrc_applied)
        d.qfrc_applied[3:6] += -dsf["ang_damp"] * Ib * w
        mujoco.mj_step(m, d)
        t += MJ.DT
        if DEBUG and int(t / MJ.DT) % 96 == 0:
            print("%5.2f %-4s %-4s v %.2f set %.2f psi %6.0f pos %.2f %.2f %.3f lc %s" % (t, s, lane, vf, v_set, math.degrees(psi), loc[0], loc[1], loc[2], lane_lc))
        if -psi >= laps * 2 * math.pi:
            return True, ""
        bad = loc[2] < 0.0035
        if u[2] < 0.3:
            off_t = off_t if off_t is not None else t
            bad = bad or (t - off_t > 0.5)
        else:
            off_t = None
        if bad or np.any(loc[:2] < C["lo"][:2] - 0.08) or np.any(loc[:2] > C["hi"][:2] + 0.08):
            return False, (s if s != "STR" else lane + "-STR")
    return False, "stuck"


GRID = dict(RAMP=[2.8 + 0.2 * i for i in range(12)], OUT=[4.0 + 0.2 * i for i in range(16)],
            IN=[3.8 + 0.2 * i for i in range(17)], X=[4.4 + 0.3 * i for i in range(11)])
N_STARTS, P_LIM = 16, 0.10


def starts(seed):
    import random
    rnd = random.Random(seed)
    return [(rnd.uniform(-0.4, 0.4), rnd.uniform(-2.0, 2.0), rnd.uniform(0.03, 0.06)) for _ in range(N_STARTS)]


def fit(rows):
    """speed where the course-out chance per run first reaches P_LIM (3-point moving average over the grid, linear
    between grid points; the ramp's chance is not monotonic: past ~4.4 m/s the car lands beyond the wall it hits at
    3.6-4.2, so the first crossing is used).  None: never reached on the grid"""
    r = [f / n for _, f, n in rows]
    sm = [sum(r[max(0, i - 1):i + 2]) / len(r[max(0, i - 1):i + 2]) for i in range(len(r))]
    for i, p in enumerate(sm):
        if p >= P_LIM:
            if i == 0:
                return rows[0][0]
            v0, v1, p0 = rows[i - 1][0], rows[i][0], sm[i - 1]
            return v0 + (v1 - v0) * (P_LIM - p0) / (p - p0)
    return None


def limit(a):
    """one section of one set-up: failures at every speed of the grid -> (key, section, limit, rows, failure places)"""
    key, sec = a
    ds = design(key)
    rows, places = [], {}
    for j, v in enumerate(GRID[sec]):
        f = 0
        for st in starts(1000 * j + 7):
            ok, w = trial(ds, sec, v, st)
            if not ok:
                f += 1
                places[w] = places.get(w, 0) + 1
        rows.append((round(v, 2), f, N_STARTS))
    return key, sec, fit(rows), rows, places


def keys():
    return list(itertools.product(TYRES, ROLLERS, STANCES, MASSES, GRIPS))


def report():
    rows = list(csv.DictReader(open(OUT_CSV, encoding="utf-8-sig")))
    lim = {(r["key"], r["section"]): float(r["limit"]) for r in rows}
    ks = sorted({r["key"] for r in rows})
    base = "t24-r13p-s0-m0-g10"
    print("main effects (mean limit over the other parts) [m/s]")
    for i, (name, lv) in enumerate((("tyre", TYRES), ("rollers", ROLLERS), ("stance", STANCES), ("mass", MASSES), ("grip", GRIPS))):
        for l in lv:
            sel = [k for k in ks if k.split("-")[i] == l]
            print("  %-16s " % LABEL[l] + "  ".join("%s %.2f" % (s, sum(lim[(k, s)] for k in sel) / len(sel)) for s in SECTIONS))
    print("\nbase %s: %s" % (base, "  ".join("%s %.1f" % (s, lim.get((base, s), 0)) for s in SECTIONS)))
    print("\nbest set-ups by the sum of the limits relative to the base:")
    sc = sorted(ks, key=lambda k: -sum(lim[(k, s)] / max(0.1, lim.get((base, s), 1)) for s in SECTIONS))
    for k in sc[:12]:
        print("  %-22s %s" % (k, "  ".join("%s %.1f" % (s, lim[(k, s)]) for s in SECTIONS)))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    if "--report" not in sys.argv:
        jobs = [(k, s) for k in keys() for s in SECTIONS]
        if "--test" in sys.argv:
            jobs = [(("t24", "r13p", "s0", "m0", "g10"), s) for s in SECTIONS]
        path = OUT_CSV if "--test" not in sys.argv else OUT_CSV.replace(".csv", "_test.csv")
        done = set()
        if os.path.exists(path):
            done = {(r["key"], r["section"]) for r in csv.DictReader(open(path, encoding="utf-8-sig"))}
        jobs = [(k, s) for k, s in jobs if ("-".join(k), s) not in done]
        cols = ["key", "section", "limit", "censored", "fails", "places"]
        new = not os.path.exists(path)
        with open(path, "a", newline="", encoding="utf-8-sig") as fh, ProcessPoolExecutor(8) as ex:
            w = csv.DictWriter(fh, fieldnames=cols)
            if new:
                w.writeheader()
            for i, (k, s, v, rr, pl) in enumerate(ex.map(limit, jobs)):
                vv = GRID[s][-1] + 0.2 if v is None else min(v, GRID[s][-1] + 0.2)
                row = dict(key="-".join(k), section=s, limit=round(vv, 3), censored=int(v is None or v > GRID[s][-1]),
                           fails=" ".join("%g:%d" % (x, f) for x, f, _ in rr), places=" ".join("%s:%d" % kv for kv in pl.items()))
                w.writerow(row)
                fh.flush()
                print("%d/%d %s %s %.2f %s" % (i + 1, len(jobs), row["key"], s, vv, row["fails"]), flush=True)
    if "--test" not in sys.argv:
        report()
