"""Every pass over the ramp entry (cycle s 1.8 .. 3.4 m): entry speed, what happened (truth) and what the IMU saw."""
import os, glob, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
A, B, ENTRY = 1.8, 3.4, 2.1


def passes(d):
    T = np.load(os.path.join(d, "tab.npz"))
    res = json.load(open(os.path.join(d, "res.json")))
    L2, s, t = float(T["L2"]), T["s"], T["t"]
    out = []
    n0 = int(np.floor((s.min() - A) / L2))
    for n in range(n0, int(np.ceil(s.max() / L2)) + 1):
        a, b = n * L2 + A, n * L2 + B
        m = (s >= a) & (s < b) & (t > 2.0)
        if m.sum() < 20:
            continue
        idx = np.where(m)[0]
        i0, i1 = idx[0], idx[-1]
        ended = i1 >= len(t) - 3
        crash = ended and not res["ok"]
        if ended and res["ok"]:
            continue
        ie = i0 + np.argmin(np.abs(s[i0:i1] - (n * L2 + ENTRY)))
        r = slice(i0, i1 + 1)
        dt = np.diff(t[r]).mean()
        f = dict(run=os.path.basename(d), j=res["j"], scale=res["scale"], k=len(out), crash=crash,
                 v=T["v_mps"][ie], tilt=float(np.degrees(np.arccos(np.clip(T["uz"][r].min(), -1, 1)))),
                 air=float((T["grounded"][r] < 0.5).sum() * dt),
                 gx=float(np.abs(T["gx_dps"][r]).max()), gy=float(np.abs(T["gy_dps"][r]).max()),
                 ay=float(np.abs(T["ay_g"][r]).max()), ax=float(np.abs(T["ax_g"][r]).max()),
                 azmin=float(T["az_g"][r].min()), azmax=float(T["az_g"][r].max()),
                 imu_air=float((np.abs(T["az_g"][r]) < 0.3).sum() * dt), t0=t[i0])
        # for the crash pass: IMU only up to 0.15 s before the car tips over 45 deg
        if crash:
            k45 = np.where(T["uz"][r] < 0.7)[0]
            if len(k45):
                cut = slice(i0, max(i0 + 5, i0 + k45[0] - int(0.15 / dt)))
                f.update(pre_gx=float(np.abs(T["gx_dps"][cut]).max()), pre_gy=float(np.abs(T["gy_dps"][cut]).max()),
                         pre_ay=float(np.abs(T["ay_g"][cut]).max()), pre_azmin=float(T["az_g"][cut].min()))
        out.append(f)
    return out


if __name__ == "__main__":
    P = [p for d in sorted(glob.glob(os.path.join(OUTD, "u2", "*"))) for p in passes(d)]
    import csv
    keys = sorted({k for p in P for k in p})
    with open(os.path.join(RES, "passes.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(P)
    print(len(P), "passes,", sum(p["crash"] for p in P), "crashes")
    ok = [p for p in P if not p["crash"]]
    bins = [(2.0, 2.6), (2.6, 2.8), (2.8, 2.9), (2.9, 3.0), (3.0, 3.1), (3.1, 3.2), (3.2, 3.4), (3.4, 4.5)]
    print("entry v   n_ok n_crash | ok passes median: tilt deg  air s  |gx| dps |gy| dps |ay| g  azmin  azmax  imu_air")
    for lo, hi in bins:
        o = [p for p in ok if lo <= p["v"] < hi]
        c = [p for p in P if p["crash"] and lo <= p["v"] < hi]
        med = lambda k: np.median([p[k] for p in o]) if o else float("nan")
        print("%.1f-%.1f  %4d %4d | %6.1f %6.3f %7.0f %7.0f %6.2f %6.2f %6.2f %6.3f" % (
            lo, hi, len(o), len(c), med("tilt"), med("air"), med("gx"), med("gy"), med("ay"), med("azmin"), med("azmax"), med("imu_air")))
