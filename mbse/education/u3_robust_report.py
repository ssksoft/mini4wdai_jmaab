import os, json, statistics as st
HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
import u3_robust as R

TR = json.load(open(os.path.join(R.RES, "robust_train.json")))
TE = json.load(open(os.path.join(R.RES, "robust_test.json")))
NAME = {0: "ノイズなし", 1: "実機に合わせたノイズ", 2: "大きすぎるノイズ(x2)"}
CTL = {"real_v4": "フィードバック制御 v4（速度上限の倍率）", "real_v2": "一定の出力 v2（RUN_DUTY）"}
NEED = float(os.environ.get("NEED", "0.9"))


def stat(v):
    fin = sum(ok for _, ok in v) / len(v)
    t = [two for two, ok in v if two is not None and ok]
    return fin, (st.median(t) if t else None)


for c in R.GRID:
    print("\n==", CTL[c])
    print("  %-6s" % "値" + "".join("| %-18s" % NAME[l] for l in (0, 1, 2)) + "| 本番の代わり（未知の条件）")
    for x in R.GRID[c]:
        row = "  %-6s" % x
        for lev in (0, 1, 2):
            f, m = stat(TR["%d|%s|%s" % (lev, c, x)])
            row += "| 完走%4.0f%% %s " % (100 * f, "%.3f" % m if m else "  -  ")
        f, m = stat(TE["test|%s|%s" % (c, x)])
        row += "| 完走%4.0f%% %s" % (100 * f, "%.3f" % m if m else "-")
        print(row)
    print("  選んだ値（訓練で完走 %.0f%% 以上の中で最速）→ 本番の代わりでの結果" % (100 * NEED))
    for lev in (0, 1, 2):
        ok = [(stat(TR["%d|%s|%s" % (lev, c, x)])[1], x) for x in R.GRID[c] if stat(TR["%d|%s|%s" % (lev, c, x)])[0] >= NEED
              and stat(TR["%d|%s|%s" % (lev, c, x)])[1]]
        if not ok:
            print("    %-18s 条件を満たす値なし" % NAME[lev])
            continue
        m, x = min(ok)
        f2, m2 = stat(TE["test|%s|%s" % (c, x)])
        print("    %-18s 値 %-5s 訓練 %.3f s → 本番の代わり 完走 %3.0f%%  %s s" % (NAME[lev], x, m, 100 * f2, "%.3f" % m2 if m2 else "-"))
