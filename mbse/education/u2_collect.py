"""Run real_v4 (usual start) with raised speed limits so that some runs course out; keep log.csv + replay.npz of each."""
import os, sys, json, tempfile
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(ROOT, "mbse"))
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs", "u2")
SCALES = (1.15, 1.20, 1.25, 1.30, 1.35, 1.40, 1.45)


def run(a):
    s, j = a
    import race_endurance as E, race_spec as S
    d = os.path.join(OUT, "s%.2f_j%d" % (s, j))
    os.makedirs(d, exist_ok=True)
    tempfile.tempdir = d
    H = ("3.7:1", "19mmベアリング", "肉抜き -8g")
    laps, ok, _ = S.sim((H, (s, 3.0), S.LEVELS[0], E.scenarios()[j]))
    json.dump(dict(scale=s, j=j, laps=laps, ok=ok), open(os.path.join(d, "res.json"), "w"))
    return s, j, ok, len(laps)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(s, j) for s in SCALES for j in range(10)]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        for r in ex.map(run, jobs):
            print(r, flush=True)
