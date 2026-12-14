# -*- coding: utf-8 -*-
"""Course-out speed of AI-FT course pieces in MuJoCo, with the car physics of m4wd_mj.py.

Test strips of one lane (width 115 mm, walls 50 mm, as the home circuit parts) are built from the same road shape
as the evaluation simulator (mbse/strategies/aift_eval.py: slope 15 deg / 0.1 m, lane-change climb 10 deg,
wave +-5 deg / 233 mm, curves R 0.41 / 0.527 / 0.644 m).  The car is held at a set speed by an ideal speed
controller (the AI holding its limit), and the highest speed without a course-out is found by bisection.

Course-out:  turned over (up axis below 0.3 for 0.3 s), left the lane (more than 30 mm outside the walls or below
the floor), or, on the slope, flew farther than 0.55 m from the crest (the competition rule).

Jump countermeasures (design keys): air_mode "brake" / "drive" (motor full brake or full power while airborne: the
drive train's reaction torque pitches the car nose down / up, as m4wd_mj air_react), pad_clear [m] (a brake sponge
under the rear of the chassis, pad_clear above the track, friction pad_mu, at pad_x), downforce (suction fan).

Car geometry and forces: m4wd_mj.py (chassis box, 4 tyre spheres, 6 rollers, drive along the body axis when the
tyres touch, per-axle side grip, angular damping, suction).  Extra design key here: tire_d [m] (tyre diameter; the
chassis and rollers rise with it).  Not modelled: brake sponges, mass dampers, the stiffness of the chassis.
"""
import math
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import m4wd_mj as MJ  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(REPO, "mbse", "strategies"))
import aift_eval as E  # noqa: E402

HW, WALL_H, WALL_T, SLAB, DS = 0.0575, 0.050, 0.010, 0.010, 0.005
FLOOR0 = 0.007
JUMP_MAX = 0.55
JUMP_BY_CONTACT = True   # landing = first contact of any part of the car with the track (as judged by eye); False: the
                         # body origin's ray finds the track (used for mbse/design_limits.csv, measured before this)


def pieces():
    """name -> (list of segments, kind of threshold for the evaluation simulator)"""
    s = lambda L: dict(kind="str", L=L)
    out = {"slope": ([s(1.2), dict(kind="slope", L=2 * E.SLOPE_UP + 0.10), s(1.2)], "V_SLOPE"),
           "lc": ([s(1.0), dict(kind="lc", L=1.40, climb=True, cross=True), s(0.8)], "V_LC"),
           "wave": ([s(1.0), dict(kind="wave", L=0.70), s(0.8)], "V_WAVE")}
    for R in sorted(set(E.R_LANE.values())):
        out["curve%.2f" % R] = ([s(1.0), dict(kind="curve", L=math.pi * R, R=R), s(0.8)], "curve")
    # the hard place of the course: landing from the slope, then the first curve (inner lane radius)
    out["slope_curve"] = ([s(1.2), dict(kind="slope", L=2 * E.SLOPE_UP + 0.10), s(0.50),
                           dict(kind="curve", L=math.pi * 0.41, R=0.41), s(0.8)], "V_SLOPE")
    return out


def path(segs):
    """centre line of the floor surface, sampled every DS: arrays p, fwd, lat (horizontal left), up, s; marks"""
    p, psi, P, F, Lt, N, S, kind = np.array([0.0, 0.0, FLOOR0]), 0.0, [], [], [], [], [], []
    s, crest, feat0 = 0.0, None, None
    for g in segs:
        n = max(1, int(round(g["L"] / DS)))
        for i in range(n):
            x = (i + 0.5) * g["L"] / n
            th = E.pitch(g, x)
            k = E.curvature(dict(g, climb=False) if g.get("cross") else g, x)   # climbing lane change also crosses a lane
            f = np.array([math.cos(th) * math.cos(psi), math.cos(th) * math.sin(psi), math.sin(th)])
            lat = np.array([-math.sin(psi), math.cos(psi), 0.0])
            P.append(p.copy()); F.append(f); Lt.append(lat); N.append(np.cross(f, lat)); S.append(s); kind.append(g["kind"])
            if g["kind"] != "str" and feat0 is None:
                feat0 = s
            if g["kind"] == "slope" and crest is None and x >= E.SLOPE_UP + 0.10 - 0.06:
                crest = s
            step = g["L"] / n
            p = p + f * step
            psi += k * step
            s += step
    P.append(p.copy()); F.append(F[-1]); Lt.append(Lt[-1]); N.append(N[-1]); S.append(s); kind.append("str")
    return dict(p=np.array(P), f=np.array(F), lat=np.array(Lt), up=np.array(N), s=np.array(S), kind=kind,
                crest=crest, feat0=feat0)


def hulls(pt):
    H = []
    p, lat, up = pt["p"], pt["lat"], pt["up"]
    for i in range(len(p) - 1):
        a, b = slice(i, i + 1), slice(i + 1, i + 2)
        corners = []
        for j in (i, i + 1):
            for y in (-(HW + WALL_T), HW + WALL_T):
                for z in (0.0, -SLAB):
                    corners.append(p[j] + lat[j] * y + up[j] * z)
        H.append(np.array(corners))
        for side in (1, -1):
            c = []
            for j in (i, i + 1):
                for y in (HW, HW + WALL_T):
                    for z in (-SLAB, WALL_H):
                        c.append(p[j] + lat[j] * side * y + up[j] * z)
            H.append(np.array(c))
    return H


def car_geoms(ds):
    """m4wd_mj._car_geoms with a tyre diameter: the chassis and rollers rise by the change of the tyre radius"""
    r = ds.get("tire_d", 0.024) / 2
    dz = r - 0.012
    g = [("box", (0.0, 0.0, 0.0165 + dz), (0.068, 0.035, 0.0135))]
    for x in (0.04, -0.04):
        for y in (0.0298, -0.0298):
            g.append(("sphere", (x, y, r), (r,)))
    rr = ds["roller_r"]
    for x, z in ((ds["roller_front_x"], 0.009), (ds["roller_rear_x"], 0.009), (ds["roller_rear_x"] + 0.0055, 0.022)):
        for sgn in (1, -1):
            g.append(("sphere", (x, sgn * ds["roller_y"], z + dz), (rr,)))
    return g


JUMP_DEFAULTS = dict(air_mode=None, pad_clear=None, pad_mu=0.6, pad_x=-0.060, pad_w=0.020)


def build(segs, design):
    ds = dict(MJ.DEFAULT_DESIGN, tire_d=0.024, **JUMP_DEFAULTS)
    ds.update(design)
    pt = path(segs)
    H = hulls(pt)
    geoms = car_geoms(ds)
    com, I = MJ._inertia(geoms, ds["mass"], ds["com_dx"], ds["com_dz"])
    lift = ds["tire_d"] / 2 - 0.012
    p0 = pt["p"][20] + pt["up"][20] * 0.0025
    xs = ['<mujoco model="aift_piece">', '<compiler angle="radian"/>',
          '<option timestep="%g" gravity="0 0 %g" integrator="implicitfast" cone="pyramidal"/>' % (MJ.DT, -MJ.G),
          '<default><geom condim="1" friction="0 0 0" solref="%g 1" solimp="0.95 0.99 0.001" margin="0.0005"/></default>' % ds["solref_t"],
          '<asset>']
    for i, V in enumerate(H):
        xs.append('<mesh name="h%d" vertex="%s"/>' % (i, " ".join("%.5f" % v for v in V.ravel())))
    xs.append('</asset><worldbody>')
    xs.append('<geom name="floor" type="plane" size="20 20 0.1" pos="0 0 -0.5" contype="1" conaffinity="1"/>')
    for i in range(len(H)):
        xs.append('<geom type="mesh" mesh="h%d" contype="1" conaffinity="1"/>' % i)
    yaw0 = math.atan2(pt["f"][20][1], pt["f"][20][0])
    xs.append('<body name="car" pos="%.5f %.5f %.5f" euler="0 0 %.6f">' % (p0[0], p0[1], p0[2] - lift * 0, yaw0))
    xs.append('<freejoint/>')
    xs.append('<inertial pos="%.6f %.6f %.6f" mass="%.6f" fullinertia="%.4e %.4e %.4e %.4e %.4e %.4e"/>' % (
        com[0], com[1], com[2], ds["mass"], I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]))
    for k, (t, p, sz) in enumerate(geoms):
        extra = ' condim="3" friction="%g 0 0"' % ds["mu_wall"] if k >= 5 and ds["mu_wall"] > 0 else ""
        xs.append('<geom name="c%d" type="%s" pos="%.5f %.5f %.5f" size="%s" contype="2" conaffinity="1"%s/>' % (
            k, t, p[0], p[1], p[2], " ".join("%.5f" % v for v in sz), extra))
    if ds["pad_clear"] is not None:              # brake sponge: thin pad under the rear, with friction
        xs.append('<geom name="pad" type="box" pos="%.5f 0 %.5f" size="0.008 %.4f 0.0015" contype="2" conaffinity="1" '
                  'condim="3" friction="%g 0 0"/>' % (ds["pad_x"], ds["pad_clear"] + 0.0015, ds["pad_w"], ds["pad_mu"]))
    xs.append('</body></worldbody></mujoco>')
    return mujoco.MjModel.from_xml_string("\n".join(xs)), ds, pt


def trial(model, v_set, kp=2.0, t_max=5.0, dy=0.0, dyaw=0.0):
    """run the car at v_set through the piece. returns (ok, reason, info)"""
    m, ds, pt = model
    d = mujoco.MjData(m)
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "car")
    if dy or dyaw:                               # start perturbation: dy m to the left, dyaw rad to the left
        d.qpos[0:3] += pt["lat"][20] * dy
        q = d.qpos[3:7].copy(); dq = np.zeros(4)
        mujoco.mju_axisAngle2Quat(dq, np.array([0, 0, 1.0]), dyaw)
        mujoco.mju_mulQuat(d.qpos[3:7], dq, q)
    mujoco.mj_forward(m, d)
    d.qvel[0:3] = pt["f"][20] * v_set
    mass, r_t = ds["mass"], ds["tire_d"] / 2
    vmax = ds["vmax"] * ds["drive_eff"]
    f0 = MJ.MOTOR_K * ds["motor_k"] * ds["drive_eff"] / ds["vmax"]
    Ib = m.body_inertia[bid].copy()
    rg = np.zeros(1, np.int32)
    P, S = pt["p"], pt["s"]
    idx, t, flip_t, air0, s_end = 20, 0.0, None, None, S[-1] - 0.15
    v_crest, jump, info = None, 0.0, {}
    down = ds["downforce"]
    Jm = ds["drive_J"] / r_t ** 2                # mass-equivalent drive-train inertia [kg]
    vw, air_t = v_set, 0.0
    car_g = {g for g in range(m.ngeom) if m.geom_bodyid[g] == bid}
    was_grounded = True
    while t < t_max:
        R = d.xmat[bid].reshape(3, 3)
        loc, f, l, u = d.xpos[bid].copy(), R[:, 0].copy(), R[:, 1].copy(), R[:, 2].copy()
        vel, w = d.qvel[0:3].copy(), d.qvel[3:6].copy()
        vf = float(np.dot(vel, f))
        # nearest path sample (search forward and back a little)
        lo, hi = max(0, idx - 40), min(len(P), idx + 80)
        idx = lo + int(np.argmin(np.sum((P[lo:hi] - loc) ** 2, axis=1)))
        s_now = S[idx]
        rel = loc - P[idx]
        lat_off, h = float(np.dot(rel, pt["lat"][idx])), float(np.dot(rel, pt["up"][idx]))
        # ideal speed hold (forward speed)
        duty = max(-1.0, min(1.0, v_set / vmax + kp * (v_set - vf)))
        start = loc + u * (0.025 + r_t - 0.012)
        dist = mujoco.mj_ray(m, d, start, -u, None, 1, bid, rg)
        grounded = 0 <= dist <= 0.035 + (r_t - 0.012)
        d.qfrc_applied[:] = 0.0
        if not grounded and ds["air_mode"]:
            # free wheels: the motor spins up / brakes only the drive train; the body gets the reaction torque
            air_t += MJ.DT
            dut = -1.0 if ds["air_mode"] == "brake" else 1.0
            Fm = f0 * max(0.0, dut - vw / vmax) if dut > 0 else -f0 * vw / vmax
            Fm -= Jm * 2.0 * vw
            vw = max(0.0, vw + Fm / Jm * MJ.DT)
            mujoco.mj_applyFT(m, d, np.zeros(3), -l * Fm * r_t, d.xipos[bid], bid, d.qfrc_applied)
        if grounded:
            if not was_grounded and ds["air_mode"]:
                # touchdown: the tyres bring the drive train back to the ground speed, taking momentum from the car
                d.qvel[0:3] -= f * Jm / (mass + Jm) * (vf - vw)
            vw = max(vf, 0.0)
            if duty > 0.0:
                F = f0 * max(0.0, duty - max(vf, 0.0) / vmax)
                a = min(F / mass, ds["mu_tire"] * MJ.G * (1.0 + down))
            elif duty < 0.0:
                F = -f0 * min(1.0, -duty) * max(vf, 0.0) / vmax
                a = max(F / mass - ds["roll_decel"] * vf, -ds["mu_tire"] * MJ.G * (1.0 + down))
            else:
                a = -ds["roll_decel"] * vf
            mujoco.mj_applyFT(m, d, f * a * mass, np.zeros(3), d.xipos[bid], bid, d.qfrc_applied)
            fmax = ds["mu_tire"] * mass * MJ.G * 0.5 * (1.0 + down)
            if down > 0.0:
                mujoco.mj_applyFT(m, d, -u * down * mass * MJ.G, np.zeros(3), d.xipos[bid], bid, d.qfrc_applied)
            wv = R @ w
            for ax in (0.04, -0.04):
                pp = loc + f * ax + u * r_t
                vp = vel + np.cross(wv, pp - d.xpos[bid])
                Fl = max(-fmax, min(fmax, -0.5 * mass * float(np.dot(vp, l)) / MJ.DT_UE * 0.8))
                mujoco.mj_applyFT(m, d, l * Fl, np.zeros(3), pp, bid, d.qfrc_applied)
        d.qfrc_applied[3:6] += -ds["ang_damp"] * Ib * w
        was_grounded = grounded
        mujoco.mj_step(m, d)
        t += MJ.DT
        if JUMP_BY_CONTACT:
            grounded = any(d.contact[i].geom1 in car_g or d.contact[i].geom2 in car_g for i in range(d.ncon))
        # slope: speed at the crest, flight distance from the crest
        if pt["crest"] is not None:
            if v_crest is None and s_now >= pt["crest"]:
                v_crest = float(np.linalg.norm(vel))
            if v_crest is not None and air0 is None and not grounded and s_now < pt["crest"] + 0.3:
                air0 = s_now
            if air0 is not None and grounded and jump == 0.0:
                jump = s_now - pt["crest"]
        if u[2] < 0.3:
            flip_t = flip_t if flip_t is not None else t
            if t - flip_t > 0.3:
                return False, "転倒", dict(s=s_now, v_crest=v_crest, jump=jump)
        else:
            flip_t = None
        if abs(lat_off) > HW + 0.03 or h < -0.02:
            return False, "レーンの外", dict(s=s_now, v_crest=v_crest, jump=jump)
        if jump > JUMP_MAX:
            return False, "飛びすぎ", dict(s=s_now, v_crest=v_crest, jump=jump)
        if s_now >= s_end:
            if air0 is not None and jump == 0.0 and not grounded:      # still in the air at the end of the strip
                return False, "飛びすぎ", dict(s=s_now, v_crest=v_crest, jump=s_now - pt["crest"])
            return True, "", dict(v_crest=v_crest, jump=jump, t=t)
    return True, "時間切れ", dict(s=float(S[idx]), v_crest=v_crest, jump=jump)


STARTS = ((0.0, 0.0), (0.004, 0.0), (-0.004, 0.0), (0.0, 0.02), (0.0, -0.02))


def limit(segs, design, lo=2.0, hi=8.0, step=0.1):
    """safe speed: raise the set speed in steps; the limit is the last speed at which all start variants pass.
    (Above about 5 m/s the curves are chaotic - pass and fail alternate - so the first failure is what counts.)
    returns (v_safe, reason of the first failure, info)"""
    model = build(segs, design)
    v = lo
    last = lo - step
    while v <= hi + 1e-9:
        for dy, dyaw in STARTS:
            ok, why, info = trial(model, v, dy=dy, dyaw=dyaw)
            if not ok:
                return round(last, 2), why, info
        last = v
        v += step
    return hi, "（%.1f m/s でも通過）" % hi, {}
