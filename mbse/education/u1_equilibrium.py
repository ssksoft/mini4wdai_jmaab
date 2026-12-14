"""Symmetric mixed equilibrium of the strategy game, for several race rules.

Game: N_TEAMS teams each pick a learning strategy (5 of them, from newcourse2.json).  A team keeps its car (one of 10,
drawn) for all heats; each heat's course + start condition is drawn from the rule's course set; places give points,
a car that courses out gets 0 for that heat.  Payoff = chance of winning the event (most points, ties shared).
Equilibrium: a mix sigma such that no strategy does better than the mix against N_TEAMS-1 opponents drawn from sigma.
Found by exponential-weights learning on Monte Carlo payoffs with common random numbers; the average of the
iterates is reported, with its exploitability (how much the best single strategy gains against it).
"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
R = json.load(open(os.path.join(RES, "newcourse2.json"), encoding="utf-8"))
STRATS = list(dict.fromkeys(a[0][0] for a in R))
SHORT = {s: s.split(" ")[0] + (" " + s.split(" ")[1] if s.startswith("固定") else "") for s in STRATS}
VARS = sorted({tuple(a[0][1:5]) for a in R}, key=str)
T = np.full((len(STRATS), len(VARS), 10), np.nan)
for a, laps, ok, vr in R:
    if ok:
        T[STRATS.index(a[0]), VARS.index(tuple(a[1:5])), a[5]] = sum(laps)
LAYS = list(dict.fromkeys(a[0][1] for a in R))
N_TEAMS = int(os.environ.get("N_TEAMS", "6"))

POINTS = {   # place points (1st, 2nd, ...), plus points for finishing a heat at all
    "標準 10-8-6-5-4-3": ([10, 8, 6, 5, 4, 3, 2, 1], 0),
    "優勝重視 25-10-5-2-1": ([25, 10, 5, 2, 1, 0, 0, 0], 0),
    "完走重視 完走6点+3-2-1": ([3, 2, 1, 0, 0, 0, 0, 0], 6),
}
COURSES = {"いつものコースだけ": LAYS[:1], "当日発表（長円A・B）": LAYS[1:], "3コースから抽選": LAYS}


def event(strats, rng, heats, vidx, pts, fin_pts):
    """strats: (n, N) strategy index -> (n, N) share of the win"""
    n, N = strats.shape
    cars = rng.integers(0, 10, size=(n, N))
    total = np.zeros((n, N))
    P = np.array(pts[:N] + [0] * max(0, N - len(pts)), float)
    for _ in range(heats):
        v = vidx[rng.integers(0, len(vidx), size=n)]
        t = T[strats, v[:, None], cars]                       # (n, N), nan = out
        key = np.where(np.isnan(t), np.inf, t) + rng.random((n, N)) * 1e-6
        order = np.argsort(key, axis=1)
        place = np.empty_like(order)
        np.put_along_axis(place, order, np.arange(N)[None, :].repeat(n, 0), axis=1)
        got = np.where(np.isnan(t), 0.0, P[place] + fin_pts)
        total += got
    best = total.max(axis=1, keepdims=True)
    top = total == best
    return top / top.sum(axis=1, keepdims=True)


def payoffs(sigma, rng, heats, vidx, pts, fin_pts, n):
    """chance of winning for a team playing each strategy, against N-1 opponents drawn from sigma (common randoms)"""
    opp = rng.choice(len(STRATS), size=(n, N_TEAMS - 1), p=sigma)
    seed = int(rng.integers(1 << 30))
    u = np.zeros(len(STRATS))
    for s in range(len(STRATS)):
        st = np.concatenate([np.full((n, 1), s), opp], axis=1)
        u[s] = event(st, np.random.default_rng(seed), heats, vidx, pts, fin_pts)[:, 0].mean()
    return u


def solve(heats, lays, pts, fin_pts, iters=250, n=3000, seed=0):
    rng = np.random.default_rng(seed)
    vidx = np.array([i for i, v in enumerate(VARS) if v[0] in lays])
    k = len(STRATS)
    w = np.zeros(k)
    avg = np.zeros(k)
    for it in range(iters):
        sigma = np.exp(w - w.max()); sigma /= sigma.sum()
        u = payoffs(sigma, rng, heats, vidx, pts, fin_pts, n)
        w += 30.0 / np.sqrt(it + 1) * (u - sigma @ u)
        if it >= iters // 2:
            avg += sigma
    avg /= avg.sum()
    u = payoffs(avg, rng, heats, vidx, pts, fin_pts, 40000)
    return avg, u, u.max() - avg @ u


if __name__ == "__main__":
    print("%d チーム。均衡で各戦略を選ぶ割合（%%）、実質の戦略数、どの戦略に変えても得をしない度合い（搾取余地、小さいほど均衡）" % N_TEAMS)
    print("戦略: " + " / ".join(SHORT[s] for s in STRATS))
    rows = []
    for cname, lays in COURSES.items():
        for pname, (pts, fp) in POINTS.items():
            for heats in (1, 3, 5):
                sig, u, ex = solve(heats, lays, pts, fp)
                eff = 1.0 / np.sum(sig ** 2)
                rows.append((cname, pname, heats, sig, eff, ex))
                print("%-12s %-22s %dヒート | %s | 実質 %.1f 戦略 | 搾取余地 %.1f%%  | 均衡での優勝率 %s" % (
                    cname, pname, heats, " ".join("%3.0f" % (100 * x) for x in sig), eff, 100 * ex,
                    " ".join("%3.0f" % (100 * x) for x in u)), flush=True)
    json.dump([(c, p, h, list(s), e, x) for c, p, h, s, e, x in rows], open(os.path.join(RES, "equilibrium.json"), "w", encoding="utf-8"), ensure_ascii=False)
