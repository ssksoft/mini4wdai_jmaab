"""U1 (4): cost against performance.
For each of the 72 hardware combinations of race_endurance.py, the best speed limit scale is chosen as in races(), and
the combination is driven N times alone (no opponents) -> 3 laps: finish rate and median time; endurance: mean laps.
The result is cached in results/cost_perf.csv (delete it to run again).
Then the cheap combinations (nickel-metal hydride + plastic rollers) are compared with the best one.
If PRICES names a CSV (part,price; see u1_prices_template.csv) with every price filled in, the price of each
combination is the sum of its parts (plus "LiPo充電器" when it uses LiPo), and the combinations that no cheaper or
equally priced combination beats (the Pareto front) are listed.
env: N (runs per combination, default 400), PRICES (price CSV)."""
import os, sys, csv, random, statistics as st
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "mbse"))
sys.dont_write_bytecode = True
CACHE = os.path.join(HERE, "results", "cost_perf.csv")
PRICES = os.environ.get("PRICES")
N = int(os.environ.get("N", "400"))
FMTS = ("3周", "5分・再スタート", "10分・再スタート")
NEED = 0.75          # 3 laps: a combination must finish this often, as in score_mean()


def measure():
    cwd = os.getcwd()
    os.chdir(os.path.join(ROOT, "mbse"))      # race_endurance reads race_endurance_cells.csv from here
    import race_endurance as E
    T = E.load()
    os.chdir(cwd)
    rows = []
    for fmt in E.FORMATS:
        if fmt[0] not in FMTS:
            continue
        for c in E.COMBOS:
            rnd = random.Random(5)
            s = min(E.SCALES, key=lambda s: E.score_mean(rnd, c, T, s, fmt, 40))
            rnd = random.Random(7)
            x = [E.drive(rnd, c, T[(E.name(c), s)], rnd.randrange(E.N_SCEN), fmt) for _ in range(N)]
            if fmt[1] is None:
                ok = [t for t in x if t is not None]
                rows.append(dict(format=fmt[0], combo=E.name(c), scale=s, finish=round(len(ok) / N, 4),
                                 value=round(st.median(ok), 4) if ok else ""))
            else:
                rows.append(dict(format=fmt[0], combo=E.name(c), scale=s, finish="", value=round(st.mean(-v[0] for v in x), 2)))
    os.makedirs(os.path.dirname(CACHE), exist_ok=True)
    with open(CACHE, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def better(f, a, b):
    """is a at least as good as b"""
    return a <= b if f == "3周" else a >= b


def unit(f):
    return "秒" if f == "3周" else "周"


if not os.path.exists(CACHE):
    measure()
R = list(csv.DictReader(open(CACHE, encoding="utf-8")))
for r in R:
    r["parts"] = r["combo"].split(" / ")
    r["v"] = float(r["value"]) if r["value"] else None
    r["ok"] = r["format"] != "3周" or float(r["finish"]) >= NEED
cheap = lambda r: "ニッケル水素" in r["parts"][2] and "プラ" in r["parts"][3]     # noqa: E731

print("1台ずつ %d 回。3周は完走率 %d%% 以上の組み合わせだけを比べる（中央値のタイム）。周回数は平均\n" % (N, NEED * 100))
print("%-14s | %-62s | %-62s | 差" % ("競技", "いちばん良い組み合わせ", "安い組み合わせ（ニッケル水素＋プラローラー）で最良"))
for f in FMTS:
    rs = sorted((r for r in R if r["format"] == f and r["ok"]), key=lambda r: r["v"] if f == "3周" else -r["v"])
    b, c = rs[0], next(r for r in rs if cheap(r))
    d = (c["v"] / b["v"] - 1) * 100
    print("%-14s | %-50s %7.2f%s | %-50s %7.2f%s | %+.1f%%" % (f, b["combo"], b["v"], unit(f), c["combo"], c["v"], unit(f), d))

if not PRICES:
    print("\n値段の表を PRICES で渡すと、値段と性能のパレート最適な組み合わせを出します（u1_prices_template.csv）。")
    sys.exit()
P = {}
for r in csv.DictReader(open(PRICES, encoding="utf-8-sig")):
    if not r["price"].strip():
        sys.exit("値段が入っていない部品があります: %s" % r["part"])
    P[r["part"]] = float(r["price"])
price = lambda parts: sum(P[p] for p in parts) + (P["LiPo充電器"] if "LiPo" in parts[2] else 0.0)   # noqa: E731
for f in FMTS:
    rs = [r for r in R if r["format"] == f and r["ok"]]
    for r in rs:
        r["yen"] = price(r["parts"])
    front = [r for r in rs if not any(o is not r and o["yen"] <= r["yen"] and better(f, o["v"], r["v"])
                                      and (o["yen"] < r["yen"] or o["v"] != r["v"]) for o in rs)]
    front.sort(key=lambda r: r["yen"])
    print("\n== %s：パレート最適（%d / %d 通り。これ以外は、同じ値段以下でもっと良いものがある）" % (f, len(front), len(rs)))
    for r in front:
        print("  %7.0f 円  %8.2f%s  %s" % (r["yen"], r["v"], unit(f), r["combo"]))
