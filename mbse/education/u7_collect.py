"""Collect race-day runs of the design VR 3.8 / curves x1.15 under the changes that made it course out."""
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ["VR"], os.environ["CF"], os.environ["TAG"] = "3.8", "1.15", "accc"
import u7_accident as A
CH = {k: A.SWEEP[k] for k in ("なし", "重心が高い +8mm", "ローラーの摩擦が大きい x2", "グリップ低下 x0.5",
                               "駆動系の摩擦が小さい -0.06", "コースの組み替え（坂の前に直線）")}


def run(a):
    return A.run(a, CH, "accc")


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    from collections import defaultdict
    jobs = [(n, j, r) for n in CH for j in range(10) for r in range(1, 5)]
    out = defaultdict(list)
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        for n, j, rep, ok, nl in ex.map(run, jobs, chunksize=2):
            out[n].append(ok)
    for n in CH:
        print("%-28s コースアウト %2d/%d" % (n, sum(not x for x in out[n]), len(out[n])))
