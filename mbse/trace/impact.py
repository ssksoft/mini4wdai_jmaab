# -*- coding: utf-8 -*-
"""Impact of a change, from the built ledger (needs.json) only: no judgement, the same answer every time.

  impact.py ID [ID ...]        what depends on these artifacts (rule, requirement, assumption, design, sim, ...)
  impact.py --git [REF]        artifacts touched by the changed files (uncommitted changes, or the diff from REF),
                               and the evaluations to run again
  impact.py FILE [FILE ...]    the same for the given files
  impact.py --save-base        keep the built ledger as the baseline (before you change requirements or design)
  impact.py --base             after editing and build.py: what changed since the baseline (field by field), and its impact

Build the ledger first (build.py). Downstream follows every link that points at a changed artifact
(satisfies, realizes, implements, verifies, tests, uses, assumes, derives, result_of). A requirement that
`absorbs` rule changes stops a rule's impact (the variant of that competition is looked at instead).
`contributes` (a common design that helps a variant requirement) is listed apart, as candidates to check."""
import argparse
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import tracelib  # noqa: E402

DEP = ("satisfies", "realizes", "implements", "verifies", "tests", "uses", "assumes", "derives", "result_of")
ORDER = [("rule", "大会のルール"), ("req", "システム要求"), ("asm", "前提"), ("des", "設計"), ("impl", "実装"),
         ("sim", "シミュレーター仕様"), ("vc", "評価ケース"), ("res", "評価結果")]
# how to produce each results file again
PRODUCERS = {
    "strategy_dedicated": "3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/evaluate.py",
    "strategy_platform": "3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/evaluate.py",
    "run_sim_Mini4WDAI": "3dsim/MiniAI_PySim/.venv/Scripts/python mbse/capella/run_sim.py",
    "alt_f25_stop": "3dsim/MiniAI_PySim/.venv/Scripts/python mbse/strategies/alternatives/evaluate_alt.py",
    "u9_aift_light": "3dsim/MiniAI_PySim/.venv/Scripts/python mbse/education/u9_aift_light.py --trace",
    "capella/real_link.py check": "実機で走らせ直してから 3dsim/MiniAI_PySim/.venv/Scripts/python mbse/capella/real_link.py check"
                                  "（走らせる前に人の了承を得る）",
}


def split(s):
    return [x.strip() for x in (s or "").split(",") if x.strip()] if isinstance(s, str) else list(s or [])


def load():
    path = os.path.join(HERE, "_build", "html", "needs.json")
    if not os.path.exists(path):
        sys.exit("台帳がまだビルドされていません：mbse/trace/.venv/Scripts/python mbse/trace/build.py")
    d = json.load(open(path, encoding="utf-8"))
    N = d["versions"][d["current_version"]]["needs"]
    newest = max(os.path.getmtime(os.path.join(dp, f)) for dp, _, fs in os.walk(HERE) for f in fs
                 if f.endswith(".md") and "_build" not in dp and ".venv" not in dp)
    if newest > os.path.getmtime(path):
        print("注意：台帳の Markdown がビルドより新しい。build.py をやり直すと正確になります。\n")
    return N


def index(N):
    back = {}                                                     # (target, link) -> sources
    for k, n in N.items():
        for name in DEP + ("contributes", "invalidates"):
            for t in split(n.get(name)):
                back.setdefault((t, name), []).append(k)
    return back


def downstream(N, back, start):
    """everything that depends on the start artifacts; candidates via contributes; where absorbs stopped it"""
    hit, cand, stopped = {}, set(), []
    todo = [(s, None) for s in start]
    while todo:
        k, via = todo.pop()
        if k in hit or k not in N:
            continue
        hit[k] = via
        n = N[k]
        if n["type"] == "req" and n.get("absorbs") and via and N[via]["type"] == "rule":
            stopped.append(k)                                     # rule change absorbed by the variant
            comps = N[via].get("tags") or []
            for d, m in N.items():
                if m["type"] == "des" and d.startswith("DES_PFV_") and any(c in (m.get("tags") or []) for c in comps):
                    todo.append((d, k))
            for v in back.get((k, "verifies"), []):              # only the cases of that competition
                if any(c in (N[v].get("tags") or []) for c in comps):
                    todo.append((v, k))
            continue
        if n["type"] == "req":
            cand |= set(back.get((k, "contributes"), []))
        for name in DEP:
            todo += [(x, k) for x in back.get((k, name), [])]
        for a in split(n.get("invalidates")):                     # a new requirement breaks an assumption
            todo += [(x, k) for x in back.get((a, "assumes"), [])]
    return hit, sorted(cand - set(hit)), stopped


def upstream(N, start):
    seen, todo = set(), list(start)
    while todo:
        k = todo.pop()
        for name in DEP + ("contributes",):
            for t in split(N.get(k, {}).get(name)):
                if t in N and t not in seen and t not in start:
                    seen.add(t)
                    todo.append(t)
    return seen


def show(N, ids, title):
    by = {}
    for k in ids:
        by.setdefault(N[k]["type"], []).append(k)
    print("## " + title)
    if not ids:
        print("なし\n")
        return
    for t, name in ORDER:
        if t in by:
            print("- %s（%d）" % (name, len(by[t])))
            for k in sorted(by[t]):
                n = N[k]
                extra = ""
                if t == "impl":
                    extra = "  `%s`" % n.get("source")
                if t == "res":
                    extra = "  %s、%s" % (n.get("outcome"), n.get("stale"))
                print("    - %s %s%s" % (k, n["title"], extra))
    print()


def rerun(N, res_ids, keys=()):
    """results to produce again: reached in the ledger, or recorded with a version of a changed source"""
    prods = {}
    for r in tracelib.load_results():
        if r["id"] in res_ids or set(keys) & set(r.get("versions", {})):
            prods.setdefault(r["producer"], set()).add(r["id"])
    print("## やり直す評価")
    if not prods:
        print("なし\n")
        return
    cmds = {}
    for p, rs in prods.items():
        cmds.setdefault(PRODUCERS.get(p, "（%s の実行方法が未登録：impact.py の PRODUCERS に足す）" % p), set()).update(rs)
    for c, rs in sorted(cmds.items()):
        print("- %s（%s）" % (c, ", ".join(sorted(rs))))
    print("- そのあと：mbse/trace/.venv/Scripts/python mbse/trace/build.py\n")


def changed_files(ref):
    git = lambda *a: subprocess.run(["git", "-C", ROOT] + list(a), capture_output=True, text=True, encoding="utf-8").stdout
    if ref:
        names = git("diff", "--name-only", ref).split()
        diff = git("diff", "-U0", ref)
    else:
        names = git("diff", "--name-only", "HEAD").split() + git("ls-files", "--others", "--exclude-standard").split()
        diff = git("diff", "-U0", "HEAD")
    lines, cur = {}, None                                          # file -> changed line numbers (new side)
    for ln in diff.splitlines():
        if ln.startswith("+++ "):
            cur = ln[6:] if ln.startswith("+++ b/") else None
        m = re.match(r"@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@", ln)
        if m and cur:
            a, c = int(m.group(1)), int(m.group(2) or 1)
            lines.setdefault(cur, set()).update(range(a, a + max(c, 1)))
    return sorted(set(names)), lines


def artifacts_of(N, files, lines):
    """changed artifacts: needs written in a changed Markdown (by line when known), implementations of a changed
    source file, sims and designs whose source files changed"""
    hit, keys = set(), set()
    md = {}
    for k, n in N.items():
        md.setdefault(n.get("docname"), []).append((n.get("lineno") or 0, k))
    for f in files:
        rel = f.replace("\\", "/")
        if rel.startswith("mbse/trace/") and rel.endswith(".md") and "/generated/" not in rel:
            doc = rel[len("mbse/trace/"):-3]
            blocks = sorted(md.get(doc, []))
            ch = lines.get(rel)
            for i, (ln, k) in enumerate(blocks):
                end = blocks[i + 1][0] if i + 1 < len(blocks) else 10 ** 9
                if ch is None or any(ln - 1 <= x < end - 1 for x in ch):  # whole file when the lines are unknown
                    hit.add(k)
        for key, srcs in tracelib.SOURCES.items():
            if rel in srcs:
                keys.add(key)
                if key in N:
                    hit.add(key)
        for k, n in N.items():
            if n["type"] == "impl" and n.get("source") == rel:
                hit.add(k)
    return hit, keys


BASE = os.path.join(HERE, "_build", "needs_base.json")
META = {"docname", "lineno", "lineno_content", "external_url", "doctype", "section_name", "sections", "signature",
        "parent_needs", "parent_needs_back", "is_modified", "modifications", "content_id", "target_id", "id_complete",
        "id_parent", "jinja_content", "stale", "date", "version", "outcome", "verdicts", "parts", "arch", "constraints_results"}


def diff_base(N):
    """needs added, removed or changed since the baseline, with the changed fields"""
    if not os.path.exists(BASE):
        sys.exit("基準がありません。変更の前に impact.py --save-base を実行してください。")
    d = json.load(open(BASE, encoding="utf-8"))
    B = d["versions"][d["current_version"]]["needs"]
    out = {}
    for k in sorted(set(N) | set(B)):
        if k not in B:
            out[k] = ["追加"]
        elif k not in N:
            out[k] = ["削除"]
        else:
            ch = []
            for f in sorted(set(N[k]) | set(B[k])):
                if f in META or f.endswith("_back"):
                    continue
                a, b = B[k].get(f), N[k].get(f)
                if (a or None) != (b or None):
                    ch.append("%s：%s → %s" % (f, str(a)[:60], str(b)[:60]))
            if ch:
                out[k] = ch
    return out, B


def code_refs(ids):
    """lines of code that name a changed artifact's ID (hidden copies of a requirement, e.g. verdict tables)"""
    hits = []
    for dp, dn, fs in os.walk(os.path.join(ROOT, "mbse")):
        dn[:] = [x for x in dn if x not in (".venv", "_build", "__pycache__", "generated", "results")]
        for f in fs:
            if f.endswith(".py"):
                path = os.path.join(dp, f)
                for i, ln in enumerate(open(path, encoding="utf-8", errors="replace"), 1):
                    for k in ids:
                        if re.search(r"\b%s\b" % re.escape(k), ln):
                            hits.append("`%s:%d` %s" % (os.path.relpath(path, ROOT).replace("\\", "/"), i, k))
    return hits


def rejudge(N, reqs, base=None):
    """judge the stored measured values of the existing results against the requirements as written now: does the
    change need a design change, or only a new evaluation record?  "before" is the same values judged against the
    baseline's target when there is a baseline (--base), else the verdict stored with the result"""
    rows = []
    for r in tracelib.load_results():
        for q, old in (r.get("verdicts") or {}).items():
            if q not in reqs:
                continue
            vals = r.get("values")
            new = tracelib.judge(q, vals) if vals else None
            if base and q in base and vals:
                old = tracelib.judge(q, vals, base[q].get("target", "")) or old
            if new is None:
                act = "測った値が結果にない：評価をやり直して判断"
            elif old == "pass" and new == "pass":
                act = "今の設計で満たす：設計変更は不要（評価の記録だけ更新）"
            elif new == "pass":
                act = "今の設計で満たすようになった：設計変更は不要"
            elif old == "pass":
                act = "**今の設計では満たさない：設計変更が必要**"
            else:
                act = "前から満たしていない：設計変更が必要（変更前から）"
            shown = ", ".join("%s=%s" % (k, vals[k]) for k, _, _ in tracelib.targets(q) if vals and k in vals)
            rows.append("| %s | %s | %s | %s → %s | %s |" % (q, r["id"], shown or "—", old, new or "?", act))
    print("## 今の評価結果で、変更後の要求を判定（設計変更が必要か）")
    if not rows:
        print("対象の評価結果なし\n")
        return
    print("| 要求 | 評価結果 | 測った値 | 判定（変更前 → 変更後） | 判断 |\n|---|---|---|---|---|")
    print("\n".join(rows) + "\n")


def main():
    ap = argparse.ArgumentParser(description="変更の影響を台帳からたどる")
    ap.add_argument("items", nargs="*", help="成果物の ID、またはファイル")
    ap.add_argument("--git", nargs="?", const="", default=None, metavar="REF",
                    help="変更したファイルから（REF を省くとコミット前の変更、例：--git main）")
    ap.add_argument("--save-base", action="store_true", help="今の台帳を基準として保存する")
    ap.add_argument("--base", action="store_true", help="基準から変わった成果物とその影響")
    a = ap.parse_args()
    N = load()
    if a.save_base:
        import shutil
        shutil.copy(os.path.join(HERE, "_build", "html", "needs.json"), BASE)
        print("基準を保存しました（%d 個の成果物）。変更して build.py のあと、impact.py --base" % len(N))
        return
    back = index(N)
    ids = [x for x in a.items if x in N]
    B = None
    if a.base:
        ch, B = diff_base(N)
        print("## 基準からの変更")
        if not ch:
            print("なし")
            return
        for k, c in ch.items():
            print("- %s %s" % (k, (N.get(k) or B[k])["title"]))
            for x in c:
                print("    - " + x)
        print()
        ids += [k for k in ch if k in N and k not in ids]
        gone = [k for k in ch if k not in N]
        if gone:                                                  # what pointed at a removed artifact
            back_b = index(B)
            hit_b, _, _ = downstream(B, back_b, gone)
            show(B, sorted(set(hit_b) - set(gone)), "削除した成果物に依存していたもの（基準の台帳から）")
    files = [x.replace("\\", "/") for x in a.items if x not in N]
    keys = set()
    if a.git is not None or files:
        lines = {}
        if a.git is not None:
            gf, lines = changed_files(a.git or None)
            files += gf
        bad = [f for f in files if not os.path.exists(os.path.join(ROOT, f)) and a.git is None]
        if bad:
            sys.exit("台帳にない ID か、ないファイル：" + ", ".join(bad))
        print("変更したファイル：" + (", ".join(files) or "なし") + "\n")
        got, keys = artifacts_of(N, files, lines)
        ids += sorted(got - set(ids))
    if not ids and not keys:
        print("台帳の成果物にかかわる変更はありません。")
        return
    show(N, ids, "変更した成果物")
    up = upstream(N, ids)
    show(N, sorted(x for x in up if N[x]["type"] in ("rule", "req", "des")), "整合を確かめる上流（元になったルール、要求、設計）")
    hit, cand, stopped = downstream(N, back, ids)
    down = sorted(set(hit) - set(ids))
    show(N, down, "見直す下流（変更した成果物に依存するもの）")
    if stopped:
        print("バリアントで吸収して止めた共通の要求：" + ", ".join(stopped) + "\n")
    if cand:
        files_c = sorted({N[i].get("source") for d in cand for i in back.get((d, "implements"), [])})
        print("## 確かめる候補（要求に寄与する共通の設計。目標が厳しくなる変更なら見る）")
        for d in cand:
            print("    - %s %s" % (d, N[d]["title"]))
        print("    - 実装：" + ", ".join("`%s`" % f for f in files_c) + "\n")
    rejudge(N, {k for k in ids if N[k]["type"] == "req"}, B)
    refs = code_refs([k for k in ids if N[k]["type"] in ("req", "vc", "des")])
    print("## ID をコードに書いている箇所（要求の値の写しがないか確かめる）")
    print("\n".join("    - " + r for r in refs) if refs else "なし")
    print()
    rerun(N, {k for k in hit if N[k]["type"] == "res"}, keys)


if __name__ == "__main__":
    main()
