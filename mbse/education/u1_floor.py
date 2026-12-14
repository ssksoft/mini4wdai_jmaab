"""U1 (1): how much does "effective winners" depend on cells that never crashed?
About 100 laps per cell cannot show a per-lap course-out chance much below 1 %, so a cell with 0 crashes is not
"never crashes".  Here every per-lap chance h gets the prior (c + 0.5) / (n + 1), approximated as
h + (0.5 / 101) * (1 - h), and the races of race_endurance.py are run again.
env: N (races per format, 300 as in race_endurance.py), FLOORS (floors to try, as multiples of 0.5/101; default 0,1)."""
import os, sys
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))   # repository root
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.dont_write_bytecode = True
os.chdir(os.path.join(ROOT, "mbse"))      # race_endurance reads race_endurance_cells.csv from here
import race_endurance as E

N = int(os.environ.get("N", "300"))
FLOORS = [float(x) for x in os.environ.get("FLOORS", "0,1").split(",")]
BASE = E.load()
z = sum(1 for lv in BASE.values() if all(x[0] == 0 for x in lv))
print("車の状態のどれでも 1 回もコースアウトしなかった組み合わせ（速度上限ごと）: %d / %d" % (z, len(BASE)))
print("%d レースずつ。実質の数 = 1 / Σ(優勝の割合^2)\n" % N)
print("%-16s" % "競技" + "".join("| 下限 %-4s: 優勝した数 実質  最多   " % ("なし" if f == 0 else "x%g" % f) for f in FLOORS))
for fmt in E.FORMATS:
    row = "%-16s" % fmt[0]
    for f in FLOORS:
        fl = f * 0.5 / 101
        T = {k: [(h + fl * (1 - h), sd, per) for h, sd, per in lv] for k, lv in BASE.items()}
        _, w, _, _ = E.races(T, fmt, N)
        n = sum(w.values())
        hhi = sum((v / n) ** 2 for v in w.values())
        row += "|           %3d  %5.1f  %3.0f%%   " % (len(w), 1 / hhi, 100 * max(w.values()) / n)
    print(row, flush=True)
