"""Noise in simulation for a robust design (domain randomisation).
Tune one knob per controller (v4: scale of the 4 speed limits, v2: RUN_DUTY) under three training conditions
  none     : nominal car, ideal IMU, nothing else
  matched  : part variation of band.py (fitted cars, voltage, mass, grip, centre of mass) + IMU noise
             + extras not in the simulator yet: IMU mounting angle, sensor delay, battery-voltage reading error
  double   : the same with every spread x2
then test every setting on held-out conditions: new random cars at the matched level plus kinds of noise never
used in tuning (bumps on the track, guide-roller friction, drive-train friction).
env: STAGE=time (one run, timing) | train | test | report"""
import os, sys, json, math, random, tempfile, collections
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(REPO, "3dsim", "MiniAI_PySim", "sil"))
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
CARS = [(1.2, 0.12, 0.03), (1.1, 0.0, 0.06), (1.2, 0.0, 0.06), (1.5, 0.18, 0.06)]
NOM = (1.2, 0.06, 0.05)
REST = 2.67
GRID = {"real_v4": [0.85, 0.90, 0.95, 1.00, 1.05, 1.10, 1.15, 1.20, 1.25],
        "real_v2": [0.60, 0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 0.95, 1.00]}
V4 = dict(V_RAMP=3.2, V_OUT=4.2, V_X=4.4, V_IN=3.8)
N_TRAIN, N_TEST = int(os.environ.get("NTR", "24")), int(os.environ.get("NTE", "48"))


def params(ctl, x):
    if ctl == "real_v4":
        return {k: round(v * x, 3) for k, v in V4.items()}
    return dict(RUN_DUTY=x)


def scen(level, n, seed, heldout=False):
    """level 0 none, 1 matched, 2 double.  returns dicts of every random value"""
    r = random.Random(seed)
    out = []
    for i in range(n):
        if level == 0:
            out.append(dict(car=NOM, dv=0.0, ms=0.137, mt=1.0, dz=0.0, imu=False, ang=(0, 0, 0), delay=0, vgain=1.0,
                            seed=seed * 1000 + i))
            continue
        k = level
        car = CARS[i % 4] if k == 1 else CARS[i % 4] if r.random() < 0.5 else \
            (NOM[0] * (1 + r.gauss(0, 0.2)), max(0, NOM[1] + r.gauss(0, 0.1)), NOM[2] * math.exp(r.gauss(0, 0.5)))
        d = dict(car=car, dv=r.gauss(0, 0.02 * k), ms=0.137 + r.gauss(0, 0.001 * k), mt=r.gauss(1, 0.04 * k),
                 dz=r.gauss(0, 0.0015 * k), imu=True, ang=tuple(r.gauss(0, 2.0 * k) for _ in range(3)),
                 delay=r.choice(range(0, 2 * k + 1)), vgain=r.gauss(1, 0.01 * k), seed=seed * 1000 + i)
        if heldout:
            d.update(bump_rate=3.0, bump_dv=0.05, mw_x=math.exp(r.uniform(math.log(0.6), math.log(1.6))),
                     fr_x=r.uniform(0.0, 0.08))
        out.append(d)
    return out


class Noisy:
    """wraps the controller: rotates the IMU reading (mounting angle), delays it, scales the voltage reading"""

    def __init__(self, ctrl, ang, delay, vgain):
        self.c, self.delay, self.vgain = ctrl, delay, vgain
        self.CONTROL_HZ = getattr(ctrl, "CONTROL_HZ", 1000.0)
        a, b, c = (math.radians(x) for x in ang)
        Rx = [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]
        Ry = [[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]]
        Rz = [[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]]
        mm = lambda A, B: [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        self.R = mm(Rz, mm(Ry, Rx))
        self.buf = collections.deque(maxlen=delay + 1)

    def _rot(self, v):
        return tuple(sum(self.R[i][k] * v[k] for k in range(3)) for i in range(3))

    def setup(self, io):
        orig = io.vbat
        io.vbat = lambda: orig() * self.vgain
        self.c.setup(io)

    def step(self, io):
        s = io._car.imu.sensor
        self.buf.append((self._rot(s[:3]), self._rot(s[3:])))
        io.acc, io.gyro = self.buf[0]
        self.c.step(io)

    def close(self):
        f = getattr(self.c, "close", None)
        if f:
            f()


def sim(a):
    import run_headless as RH, sil_core
    ctl, x, d = a
    k, fr, mw = d["car"]
    fr += d.get("fr_x", 0.0)
    mw *= d.get("mw_x", 1.0)
    sil_core.MOTORS["x"] = ("x", 7.0 * k, 13 * 0.1259 * k, 0.5 / k ** 2)
    sil_core.DRIVE_FRICTION["x"] = max(0, fr)
    sil_core.BATTERIES["x"] = ("x", REST - 0.14 + d["dv"], 0.25)
    orig_load, orig_step = sil_core.load_controller, sil_core.CarModel.step
    sil_core.load_controller = lambda p, prm=None: Noisy(orig_load(p, prm), d["ang"], d["delay"], d["vgain"])
    if d.get("bump_rate"):
        rb = random.Random(d["seed"] + 77)
        st = {"left": 0.0, "a": 0.0}

        def step(self, dt, R, v, vf, grounded):
            acc = orig_step(self, dt, R, v, vf, grounded)
            if st["left"] <= 0 and rb.random() < d["bump_rate"] * dt:
                st["left"], st["a"] = 0.015, -abs(rb.gauss(0, d["bump_dv"])) / 0.015
            if st["left"] > 0:
                st["left"] -= dt
                if grounded:
                    acc += st["a"]
            return acc
        sil_core.CarModel.step = step
    out = os.path.join(tempfile.gettempdir(), "robust_%d" % os.getpid())
    args = [os.path.join(REPO, "3dsim", "MiniAI_PySim", "controllers", ctl + ".py"), "--motor", "x", "--battery", "x",
            "--laps", "4", "--timeout", "15", "--quiet", "--seed", str(d["seed"]), "--out", out, "--mass", str(d["ms"]),
            "--param", "RUN_S=13"]
    if not d["imu"]:
        args.append("--no-noise")
    for n, v in params(ctl, x).items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + d["dz"]), ("mu_wall", mw), ("mu_tire", d["mt"])):
        args += ["--design", "%s=%s" % (n, v)]
    try:
        r = RH.main(args)
    finally:
        sil_core.load_controller, sil_core.CarModel.step = orig_load, orig_step
    laps = r["laps"]
    return ctl, x, (laps[1] + laps[2] if len(laps) >= 3 else None), r["outcome"] == "ok"


def run_all(jobs, path):
    from concurrent.futures import ProcessPoolExecutor
    res = collections.defaultdict(list)
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        for (ctl, x, two, ok), (_, _, tag) in zip(ex.map(sim, [(c, x, d) for c, x, d, tag in jobs], chunksize=2),
                                                  [(c, x, tag) for c, x, d, tag in jobs]):
            res["%s|%s|%s" % (tag, ctl, x)].append((two, ok))
    json.dump(res, open(path, "w"))
    return res


if __name__ == "__main__":
    stage = os.environ.get("STAGE", "time")
    if stage == "time":
        import time
        for lev, ho in ((0, False), (1, False), (2, False), (1, True)):
            t0 = time.time()
            print(lev, ho, sim(("real_v4", 1.0, scen(lev, 1, 5, ho)[0])), "%.1f s" % (time.time() - t0), flush=True)
        print(sim(("real_v2", 1.0, scen(1, 1, 5, True)[0])))
    elif stage == "train":
        jobs = [(c, x, d, lev) for c in GRID for x in GRID[c] for lev in (0, 1, 2)
                for d in scen(lev, 1 if lev == 0 else N_TRAIN, 100 + lev)]
        run_all(jobs, os.path.join(RES, "robust_train.json"))
    elif stage == "test":
        jobs = [(c, x, d, "test") for c in GRID for x in GRID[c] for d in scen(1, N_TEST, 900, True)]
        run_all(jobs, os.path.join(RES, "robust_test.json"))
