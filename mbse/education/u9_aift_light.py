# -*- coding: utf-8 -*-
"""Unit 9 (rule change): a light model of an AI-FT-like course, made BEFORE changing the 3D simulator, to see which
assumptions of the current map controller (real_v7_map.py) break when the competition rules change.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/education/u9_aift_light.py [--trace] -> v7 as is, and v7 with the map closing at 1080 deg
    --trace: also leave the results in the traceability ledger (mbse/trace/results)

Not a physics sim: the car follows the lane exactly; the speed comes from the same point-mass motor model as the
controller (dv = K (duty V - v / KAPPA) - drag - g sin(pitch)); the IMU signals (yaw rate, lateral and vertical
acceleration, pitch rate) are made from the path.  Course-out: jumping off the slope crest farther than 0.55 m
(launch at +15 deg, landing at the same height), or a curve faster than V_CURVE_OUT.

Course (from the FSS2026 page): 3 lanes, clockwise, per circuit: start straight with the slope section (up, down,
0.1 m high, 15 deg), corner 1 (180 deg), lane change section (10 deg; the lane that crosses over the other two
climbs, the others make an S bend), wave section, corner 2 (180 deg).  The lane changes every circuit
(outer -> centre -> inner -> outer), so the car is back in the same lane after 3 circuits; 1 "lap" = 3 circuits.
"""
import math, os, sys, types
CTRL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "3dsim", "MiniAI_PySim", "controllers")
sys.path.insert(0, CTRL)
import real_v7_map as V7


def v7_closing_at(deg):
    """real_v7_map with the map completing after `deg` degrees (720 = two circuits, as the firmware) instead of 720"""
    s = open(os.path.join(CTRL, "real_v7_map.py"), encoding="utf-8").read()
    s = s.replace("abs(self.total) >= 690.0", "abs(self.total) >= %.1f" % (deg - 30))
    s = s.replace("+ 360.0) % 720.0 - 360.0", "+ %.1f) %% %.1f - %.1f" % (deg / 2, deg, deg / 2))
    m = types.ModuleType("real_v7_map_%d" % deg)
    exec(compile(s, "real_v7_map.py", "exec"), m.__dict__)
    return m

G = 9.80665
LANE_PITCH = 0.117
R_LANE = {0: 0.41, 1: 0.41 + LANE_PITCH, 2: 0.41 + 2 * LANE_PITCH}     # centre radius: inner, centre, outer
NEXT = {2: 1, 1: 0, 0: 2}                                                # lane after the lane change
CLIMBER = 0                                                              # inner -> outer crosses over: climbs
V_CURVE_OUT = 5.0
JUMP_OUT = 0.55
BLEND = 0.06                                                             # length of a pitch transition [m]


def seg_list(lane):
    """one circuit starting at the start line, in lane `lane`: list of (kind, length, data)"""
    R1, R2 = R_LANE[lane], R_LANE[NEXT[lane]]
    up = 0.1 / math.sin(math.radians(15))                               # slope length up = down
    S = [("str", 0.60, None),
         ("slope", 2 * up + 0.10, dict(up=up, top=0.10)),                # up, short top, down
         ("str", 0.50, None),
         ("curve", math.pi * R1, dict(R=R1)),
         ("lc", 1.40, dict(climb=(lane == CLIMBER))),
         ("wave", 0.70, dict(amp=math.radians(5.0), wl=0.233)),
         ("str", 0.40, None),
         ("curve", math.pi * R2, dict(R=R2))]
    return S


def pitch_at(kind, x, d):
    """road pitch angle [rad] at x [m] into the segment (nose up +)"""
    def ramp(x, x0, a0, a1):                  # smooth change a0 -> a1 over BLEND starting at x0
        u = min(1.0, max(0.0, (x - x0) / BLEND))
        return a0 + (a1 - a0) * (1 - math.cos(math.pi * u)) / 2
    if kind == "slope":
        a = math.radians(15.0)
        up, top = d["up"], d["top"]
        if x < up:
            return ramp(x, 0.0, 0.0, a) if x < up - BLEND else ramp(x, up - BLEND, a, 0.0)
        if x < up + top:
            return 0.0 if x < up + top - BLEND else ramp(x, up + top - BLEND, 0.0, -a)
        return ramp(x, up + top - BLEND, 0.0, -a) if x < up + top + BLEND else ramp(x, 2 * up + top - BLEND, -a, 0.0)
    if kind == "lc" and d["climb"]:
        a = math.radians(10.0)
        L = 1.40
        if x < L / 2:
            return ramp(x, 0.05, 0.0, a) if x < 0.35 else ramp(x, 0.35, a, 0.0) if x < 0.5 else 0.0
        return ramp(x, L / 2 + 0.15, 0.0, -a) if x < L / 2 + 0.35 else ramp(x, L / 2 + 0.35, -a, 0.0)
    if kind == "wave":
        return d["amp"] * math.sin(2 * math.pi * x / d["wl"])
    return 0.0


def yaw_rate_at(kind, x, d, v):
    """yaw rate [rad/s] (left +); clockwise course -> curves are -v/R"""
    if kind == "curve":
        return -v / d["R"]
    if kind == "lc" and not d["climb"]:           # S bend: about +-12 deg over 1.4 m
        L = 1.40
        k = math.radians(12.0) * 2 * math.pi / L  # curvature amplitude [rad/m]
        return v * k * math.sin(2 * math.pi * x / L) * 0.5
    return 0.0


def run(params, run_s=20.0, lane0=1, V=2.6, K=2.9, KAPPA=2.0, D=0.3, dt=1.0 / 285, verbose=False):
    class IO: pass
    io = IO(); io.state = {}; io.duty = 0.0
    io.vbat = lambda: V
    c = V7.Controller(**dict(dict(RUN_S=run_s, CLIMB_DPS=350.0), **params))
    c.setup(io)
    lane, segs, si, x, v, t = lane0, seg_list(lane0), 0, 0.0, 0.0, 0.0
    circuits, dist, prev_pitch, out, events = 0, 0.0, 0.0, None, []
    while t < run_s + 3.0:
        kind, L, d = segs[si]
        th = pitch_at(kind, x, d)
        dth = (th - prev_pitch) / dt if t > 0 else 0.0
        prev_pitch = th
        w = yaw_rate_at(kind, x, d, v)
        moving = t >= 2.0
        acc_y = (v * w) / G if moving else 0.0                  # lateral: v * yaw rate (left +)
        acc_z = math.cos(th) + (v * dth / G if moving else 0.0)  # + centripetal of the vertical curvature
        acc_x = 0.0
        io.t, io.dt = t, dt
        io.gyro = [0.0, -math.degrees(dth), math.degrees(w)]   # pitch nose up = gyro y negative
        io.acc = [acc_x, acc_y, acc_z]
        duty = io.duty or 0.0
        c.step(io)
        if moving:
            a = K * (duty * V - v / KAPPA) - D - G * math.sin(th)
            v = max(0.0, v + a * dt)
            if kind == "curve" and v > V_CURVE_OUT and out is None:
                out = "curve %.2f m/s at %.1f s" % (v, t)
            if kind == "slope" and out is None:
                crest = d["up"] + d["top"] - BLEND
                if crest <= x < crest + v * dt + 1e-9:
                    jump = v * v * math.sin(math.radians(30)) / G
                    events.append(("crest", round(t, 2), round(v, 2), round(jump, 2)))
                    if jump > JUMP_OUT:
                        out = "jump %.2f m at %.2f m/s, %.1f s" % (jump, v, t)
            x += v * dt; dist += v * dt
            if x >= L:
                x -= L; si += 1
                if si == len(segs):
                    si, lane, circuits = 0, NEXT[lane], circuits + 1
                    segs = seg_list(lane)
        if out:
            break
        t += dt
    return dict(out=out, circuits=circuits, laps=circuits / 3.0, dist=round(dist, 1), state=io.state.get("phase"),
                units=len(c.units or []), total=round(c.total), crests=events,
                map=[(u["sgn"], round(u["ang"] or 0), round(u["r"] or 0, 2), None if u["L"] is None else round(u["L"], 2),
                      u["ramp"] is not None, u["cross"] is not None) for u in (c.units or [])])


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    base = dict(T_OUT=4.2, T_IN=3.8, T_RAMP_C=3.2, T_RAMP_S=3.2, T_X=4.4)
    found = []
    for key, nm, mod in [("720", "v7 as is (map closes at 720 deg)", V7), ("1080", "map closes at 1080 deg", v7_closing_at(1080))]:
        globals()["V7"] = mod
        r = run(base, run_s=180.0)
        print(nm)
        print("   out:", r["out"], "| laps %.2f | dist %.1f m | units %d, total %d deg" % (r["laps"], r["dist"], r["units"], r["total"]))
        print("   speed at each slope crest [m/s]:", [c[2] for c in r["crests"]])
        print("   map (sign, angle, radius, straight after, ramp, cross):", r["map"])
        found.append(dict(id="RES_U9_V7_%s" % key, case="VC_F26_MAP", outcome="fail" if r["out"] else "pass",
                          title="AI-FT 簡易モデル、地図の完成 %s°" % key,
                          value="地図の完成 %s°：%s、%.2f 周、カーブ %d 個" % (key, r["out"] or "180 秒コースアウトなし", r["laps"], r["units"])))
    if "--trace" in sys.argv:                  # leave the results in the traceability ledger (mbse/trace)
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "trace"))
        import tracelib
        print("->", tracelib.record("u9_aift_light", found, depends=["SIM_LIGHT", "DES_CTRL_V7"]))
