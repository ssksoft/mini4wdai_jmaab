# -*- coding: utf-8 -*-
"""Check the built ledger (needs.json): state of every requirement, gaps, stale results, cases outside a simulator's
scope, and what a competition's new requirements break (requirement -> broken assumption -> design / simulator ->
evaluation case -> result)."""
import json
import sys


def split(s):
    return [x.strip() for x in (s or "").split(",") if x.strip()] if isinstance(s, str) else list(s or [])


def main(path, out_md):
    data = json.load(open(path, encoding="utf-8"))
    N = data["versions"][data["current_version"]]["needs"]
    by = lambda t: {k: v for k, v in N.items() if v["type"] == t}
    req, vc, sim, res, des = by("req"), by("vc"), by("sim"), by("res"), by("des")
    link = lambda n, name: split(n.get(name))
    alt = lambda n: "設計案" in (n.get("tags") or [])                 # alternatives do not decide a requirement's state
    vc_of = {r: [v for v in vc if r in link(vc[v], "verifies") and not alt(vc[v])] for r in req}
    res_of = {v: [x for x in res if v in link(res[x], "result_of")] for v in vc}
    replaced = {b for r in req.values() for b in link(r, "replaces")}

    def verdict(x, r):
        """the result's verdict for one requirement (falls back to the whole result)"""
        d = dict(p.split("=") for p in split(res[x].get("verdicts")))
        return d.get(r, res[x]["outcome"] if not d else None)

    def state(v, r=None):
        rs = res_of[v]
        if not rs:
            return "未評価"
        if r is not None:
            vs = [verdict(x, r) for x in rs]
            if all(x is None for x in vs):
                return "未評価"
            if "fail" in vs:
                return "不合格"
            if any(res[x]["stale"] != "最新" for x in rs):
                return "要再評価"
            return "合格"
        if any(res[x]["outcome"] == "fail" for x in rs):
            return "不合格"
        if any(res[x]["stale"] != "最新" for x in rs):
            return "要再評価"
        return "合格"

    L = ["## 要求ごとの状態", "", "| 要求 | 大会 | 評価ケース | 状態 |", "|---|---|---|---|"]
    order = {"不合格": 0, "要再評価": 1, "未評価": 2, "合格": 3}
    for r, n in sorted(req.items()):
        vs = vc_of[r]
        sts = [state(v, r) for v in vs]
        sts = [x for x in sts if x != "未評価"] or sts
        st = min(sts, key=order.get) if vs else "評価ケースなし"
        note = "（新しい要求に置き換え）" if r in replaced else ""
        L.append("| %s %s%s | %s | %s | %s |" % (r, n["title"], note, ", ".join(n.get("tags") or []), ", ".join(vs) or "—", st))

    L += ["", "## 抜け", ""]
    gaps = ["- 要求 %s に評価ケースがない" % r for r in sorted(req) if not vc_of[r] and r not in replaced]
    gaps += ["- 評価ケース %s に結果がない" % v for v in sorted(vc) if not res_of[v]]
    L += gaps or ["なし"]

    L += ["", "## シミュレーターの範囲外で評価しようとしているケース", ""]
    out = []
    for v, n in sorted(vc.items()):
        have = set()
        for s in link(n, "uses"):
            have |= set(split(sim.get(s, {}).get("scope")))
        miss = [x for x in split(n.get("needs_scope")) if x not in have]
        if miss:
            out.append("- %s（%s）：%s が使うシミュレーター %s では %s を扱えない"
                       % (v, n["title"], v, ", ".join(link(n, "uses")), ", ".join(miss)))
    L += out or ["なし"]

    L += ["", "## 不合格・古い・版の記録がない結果", ""]
    bad = ["- %s（%s）：%s、%s" % (x, ", ".join(link(n, "result_of")), n["outcome"], n["stale"])
           for x, n in sorted(res.items()) if n["outcome"] == "fail" or n["stale"] != "最新"]
    L += bad or ["なし"]

    L += ["", "## 影響調査：新しい要求が壊す前提と、その先", ""]
    tags = sorted({t for n in req.values() for t in (n.get("tags") or []) if t != "ベースライン"})
    for t in tags:
        rs = [r for r, n in req.items() if t in (n.get("tags") or [])]
        asm = sorted({a for r in rs for a in link(req[r], "invalidates")})
        users = sorted(k for k, n in list(des.items()) + list(sim.items()) if set(link(n, "assumes")) & set(asm))
        hit = [v for v, n in vc.items() if set(link(n, "tests")) & set(users) or set(link(n, "uses")) & set(users)]
        mine = lambda v: any(t in (req.get(r, {}).get("tags") or []) for r in link(vc[v], "verifies"))
        cases = sorted(v for v in hit if not mine(v))              # cases of earlier requirements: their results do not carry over
        new_cases = sorted(v for v in hit if mine(v))              # cases of this competition that rest on a broken assumption
        results = sorted(x for v in cases for x in res_of[v])
        L += ["### %s" % t, "",
              "| 段階 | 影響を受けるもの |", "|---|---|",
              "| 新しい要求 | %s |" % ", ".join(sorted(rs)),
              "| 壊れる前提 | %s |" % ", ".join(asm),
              "| 前提にしている設計・シミュレーター | %s |" % ", ".join(users),
              "| 流用できない評価ケース（前の要求のもの） | %s |" % ", ".join(cases),
              "| 壊れた前提の上にある、%s の評価ケース | %s |" % (t, ", ".join(new_cases) or "—"),
              "| %s には使えない評価結果 | %s |" % (t, ", ".join(results) or "—"), ""]
    L += criteria(N)
    L += alternatives(N, res)
    L += strategies(N, link)
    import os
    import viz
    req_state = {}
    for r, n in req.items():
        vs = vc_of[r]
        sts = [state(v, r) for v in vs]
        sts = [x for x in sts if x != "未評価"] or sts
        req_state[r] = min(sts, key=order.get) if vs else "評価ケースなし"
    with open(os.path.join(os.path.dirname(out_md), "matrix_body.md"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(viz.page(N, req_state))
    bdir = os.path.join(os.path.dirname(out_md), "board")
    os.makedirs(bdir, exist_ok=True)
    with open(os.path.join(bdir, "board.html"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(viz.board(N, req_state))
    with open(out_md, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])


def alternatives(N, res):
    """design alternatives: the requirements each one meets, and the compliance before and after"""
    des = sorted(k for k, n in N.items() if n["type"] == "des" and n.get("alternative_of"))
    if not des:
        return []
    L = ["", "## 設計案の比較", "",
         "採用中の設計の代わりに作った案と、その評価です（採用中の設計の合否には入れない）。遵守率は、プラットフォームの 12 要求のうち満たす数です。", "",
         "| 案 | 代わりの対象 | 評価結果 | 要求ごとの判定 | 遵守率 | 状態 |", "|---|---|---|---|---|---|"]
    for d in des:
        vcs = [k for k, n in N.items() if n["type"] == "vc" and d in split(n.get("tests"))]
        for v in sorted(vcs):
            for x in sorted(k for k, r in res.items() if v in split(r.get("result_of"))):
                L.append("| %s %s | %s | %s：%s | %s | %s | %s |" % (d, N[d]["title"], ", ".join(x for x in split(N[d].get("alternative_of")) if x.startswith("DES_PFV_") or x.startswith("DES_D_")), x,
                         res[x].get("outcome"), res[x].get("verdicts") or "—", res[x].get("compliance") or "—", res[x].get("stale")))
    return L


def criteria(N):
    """every target value of a requirement must appear in the criterion of each case that verifies it"""
    import re
    import tracelib
    bad = []
    for k, n in sorted(N.items()):
        if n["type"] != "vc" or not n.get("criterion"):
            continue
        nums = set()
        for m in re.finditer(r"(\d+(?:\.\d+)?)\s*(%)?", n["criterion"]):
            nums.add(round(float(m.group(1)) / (100 if m.group(2) else 1), 6))
        for r in split(n.get("verifies")):
            for metric, op, v in tracelib.targets(r):
                if metric != "ran" and round(v, 6) not in nums:
                    bad.append("- %s の合格基準「%s」に、%s の目標 %s %s %g がない" % (k, n["criterion"], r, metric, op, v))
    return ["", "## 要求の目標値と、評価ケースの合格基準の食い違い", "",
            "要求の `target` の値が、それを検証する評価ケースの `criterion` に書いてあるかを見ます。", ""] + (bad or ["なし"]) + [""]


def strategies(N, link):
    """専用設計とプラットフォーム：工程ごとの成果物の数、つながりの抜け、ルールが変わったときに見直す成果物"""
    tags = ("専用設計", "プラットフォーム")
    has = lambda n, t: t in (n.get("tags") or [])
    back = {}
    for k, n in N.items():
        for name in ("derives", "satisfies", "implements", "verifies", "result_of", "tests", "contributes"):
            for x in link(n, name):
                back.setdefault((x, name), []).append(k)
    rules = sorted(k for k, n in N.items() if n["type"] == "rule")
    L = ["", "## 専用設計とプラットフォーム", "", "### 工程ごとの成果物の数", "",
         "| 工程 | " + " | ".join(tags) + " |", "|---|---|---|"]
    vc_of = lambda t: [k for k, n in N.items() if n["type"] == "vc" and has(n, t)]
    for typ, nm in (("req", "システム要求"), ("des", "設計"), ("impl", "実装"), ("vc", "評価ケース")):
        L.append("| %s | %s |" % (nm, " | ".join(str(sum(1 for n in N.values() if n["type"] == typ and has(n, t))) for t in tags)))
    L.append("| 評価結果 | %s |" % " | ".join(str(sum(1 for v in vc_of(t) for _ in back.get((v, "result_of"), []))) for t in tags))
    L += ["", "### つながりの抜け", ""]
    gaps = []
    for t in tags:
        for r in rules:
            if not any(has(N[x], t) for x in back.get((r, "derives"), [])):
                gaps.append("- %s：ルール %s から導いたシステム要求がない" % (t, r))
        for k, n in sorted(N.items()):
            if not has(n, t):
                continue
            if n["type"] == "req" and not back.get((k, "satisfies")):
                gaps.append("- %s：要求 %s を満たす設計がない" % (t, k))
            if n["type"] == "req" and not back.get((k, "verifies")):
                gaps.append("- %s：要求 %s を検証する評価ケースがない" % (t, k))
            if n["type"] == "des" and not back.get((k, "implements")):
                gaps.append("- %s：設計 %s の実装がない" % (t, k))
            if n["type"] == "vc" and not back.get((k, "result_of")):
                gaps.append("- %s：評価ケース %s に結果がない" % (t, k))
    L += gaps or ["なし（ルール → 要求 → 設計 → 実装、要求 → 評価ケース → 結果が、すべてつながっている）"]
    L += ["", "### ルールの値が 1 つ変わったときに見直す成果物", "",
          "ルールから、導いた要求 → それを満たす設計 → 実装 → 評価ケース → 結果をたどった数です。"
          "プラットフォームの共通の要求のうち、`absorbs`（値の変更をバリアントで吸収する）と書いたものは、そこで止めます（共通の設計と実装は見直さない）。", "",
          "設計の (+n) は、要求に寄与する共通の設計の数です。値の変更だけなら直さなくてよいが、目標の数字が厳しくなったときは確かめる候補です。", "",
          "| ルール | 専用設計：要求 / 設計 / 実装 / ファイル / 評価 | プラットフォーム：要求 / 設計 / 実装 / ファイル / 評価 |", "|---|---|---|"]
    for r in rules:
        cells = []
        for t in tags:
            reqs = [x for x in back.get((r, "derives"), []) if has(N[x], t)]
            go = [x for x in reqs if not N[x].get("absorbs")]
            des = sorted({d for q in go for d in back.get((q, "satisfies"), [])})
            if t == "プラットフォーム":                         # the variant of the same competition is always looked at
                comps = [c for c in (N[r].get("tags") or [])]
                des = sorted(set(des) | {k for k, n in N.items() if n["type"] == "des" and k.startswith("DES_PFV_") and any(has(n, c) for c in comps)})
            impl = sorted({i for d in des for i in back.get((d, "implements"), [])})
            files = sorted({N[i].get("source") for i in impl})
            con = sorted({d for q in reqs for d in back.get((q, "contributes"), [])} - set(des))
            comps = N[r].get("tags") or []
            vcs = sorted({v for q in reqs for v in back.get((q, "verifies"), [])
                          if (not N[q].get("absorbs") or any(has(N[v], c) for c in comps)) and not has(N[v], "設計案")})   # absorbed: only this competition
            cells.append("%d / %d%s / %d / %d / %d" % (len(reqs), len(des), " (+%d)" % len(con) if con else "", len(impl), len(files), len(vcs)))
        L.append("| %s %s | %s |" % (r, N[r]["title"], " | ".join(cells)))
    L += ["", "### 不合格の要求と、原因の候補になる設計", "",
          "要求を満たす設計（●）と、寄与する共通の設計（○）を、その実装とあわせて並べます。", "",
          "| 要求 | 満たす設計 | 寄与する共通の設計 | 実装のファイル |", "|---|---|---|---|"]
    rows = 0
    for k, n in sorted(N.items()):
        if n["type"] != "req" or not any(has(n, t) for t in tags):
            continue
        rs = [x for v in back.get((k, "verifies"), []) for x in back.get((v, "result_of"), [])]
        verd = [dict(p.split("=") for p in split(N[x].get("verdicts"))).get(k) for x in rs]
        if "fail" not in verd:
            continue
        sat = sorted(back.get((k, "satisfies"), []))
        con = sorted(back.get((k, "contributes"), []))
        files = sorted({N[i].get("source") for d in sat + con for i in back.get((d, "implements"), [])})
        L.append("| %s %s | %s | %s | %s |" % (k, n["title"], ", ".join(sat) or "—", ", ".join(con) or "—", ", ".join("`%s`" % f for f in files)))
        rows += 1
    if not rows:
        L.append("| なし | | | |")
    return L
