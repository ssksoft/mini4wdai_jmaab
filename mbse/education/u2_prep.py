"""Map every run onto a 2-lap reference path (s in metres, 0 = start line, inner lane) and save one table per run."""
import os, glob, json
import numpy as np, csv

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
RUNS = sorted(glob.glob(os.path.join(OUTD, os.environ.get("RUNS", "u2"), "*")))


def load(d):
    sub = glob.glob(os.path.join(d, "race_end_*"))[0]
    R = np.load(os.path.join(sub, "replay.npz"))
    L = np.genfromtxt(os.path.join(sub, "log.csv"), delimiter=",", names=True)
    return R, L, json.load(open(os.path.join(d, "res.json")))


def reference():
    R, _, _ = load(os.path.join(OUTD, "u2", "s1.15_j0"))
    m = (R["lap"] == 2) | (R["lap"] == 3)
    p = R["qpos"][m, :2]
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.arange(0, seg[-1], 0.01)
    ref = np.c_[np.interp(s, seg, p[:, 0]), np.interp(s, seg, p[:, 1])]
    return ref, seg[-1]


def track(p, ref, L2):
    n = len(ref)
    out, i = np.zeros(len(p)), 0
    for k, q in enumerate(p):
        idx = (i + np.arange(-30, 400)) % n
        j = idx[np.argmin(np.sum((ref[idx] - q) ** 2, axis=1))]
        out[k] = j * 0.01
        i = j
    return out


if __name__ == "__main__":
    ref, L2 = reference()
    print("2-lap path %.2f m" % L2)
    np.save(os.path.join(OUTD, "ref.npy"), ref)
    for d in RUNS:
        R, L, res = load(d)
        t = R["t"]
        q = R["qpos"]
        s2 = track(q[:, :2], ref, L2)
        # unwrap into total distance along the 2-lap cycle
        su = np.unwrap(s2 * 2 * np.pi / L2) * L2 / (2 * np.pi)
        w, x, y = q[:, 3], q[:, 4], q[:, 5]
        uz = 1 - 2 * (x * x + y * y)
        tl = L["t_s"]
        tab = dict(t=tl, s=np.interp(tl, t, su), uz=np.interp(tl, t, uz), z=np.interp(tl, t, q[:, 2]))
        for k in ("v_mps", "duty", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "grounded"):
            tab[k] = L[k]
        np.savez_compressed(os.path.join(d, "tab.npz"), L2=L2, **tab)
        if not res["ok"]:
            k = np.argmax(tab["uz"] < 0.7) if np.any(tab["uz"] < 0.7) else len(tl) - 1
            print(os.path.basename(d), "laps", len(res["laps"]), "onset t %.2f  s %.2f (cycle %.2f)  v %.2f" % (
                tl[k], tab["s"][k], tab["s"][k] % L2, tab["v_mps"][k]))
