# -*- coding: utf-8 -*-
"""Traceability ledger: requirements -> design -> evaluation cases -> simulator specs -> results (Sphinx-needs).

Written by hand (Markdown in this folder): requirements of the competitions, assumptions, simulator specs, evaluation cases.
Made by this file at every build (generated/):
  design.md   - baseline requirements and the design, from the Capella tables (capella/build_model.py), same ids
  results.md  - every result in results/*.json (written by the simulation scripts through record()) and capella/real_check.csv;
                a result is "stale" when a simulator or design file it depended on has changed since it was made.

Simulation scripts call record(...) to leave a result:

    import tracelib
    tracelib.record("u9_aift_light", [dict(id="RES_U9_V7", case="VC_F26_MAP", outcome="fail", value="...")],
                    depends=["SIM_LIGHT", "DES_CTRL_V7"])
"""
import csv
import datetime
import hashlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RESULTS = os.path.join(HERE, "results")
GEN = os.path.join(HERE, "generated")

_MJ = ["3dsim/mini4wd_course/mjsim/m4wd_mj.py", "3dsim/mini4wd_course/fbx/parts_manifest.json",
       "3dsim/MiniAI_PySim/sil/sil_core.py", "3dsim/MiniAI_PySim/sil/run_headless.py"]
# files whose content is the version of a simulator (SIM_*) or of a design element (DES_*)
SOURCES = {
    "SIM_M1": _MJ,
    "SIM_LAP": _MJ + ["mbse/speed_control.py", "mbse/suction_optimize.py", "mbse/charge_settings.py", "mbse/capella/run_sim.py"],
    "SIM_LIGHT": ["mbse/education/u9_aift_light.py"],
    "DES_CTRL_V4": ["3dsim/MiniAI_PySim/controllers/real_v4.py"],
    "DES_CTRL_V7": ["3dsim/MiniAI_PySim/controllers/real_v7_map.py"],
    "DES_CASES": ["mbse/capella/build_model.py"],
    "SIM_AIFT_EVAL": ["mbse/strategies/aift_eval.py"],
    "IMPL_D_GAT2026": ["mbse/strategies/dedicated/gat2026.py"],
    "IMPL_D_FSS2026": ["mbse/strategies/dedicated/fss2026.py"],
    "IMPL_D_FSS2025": ["mbse/strategies/dedicated/fss2025.py"],
    "IMPL_PF": ["mbse/strategies/pf/core.py", "mbse/strategies/pf/modes.py", "mbse/strategies/pf/variants.py",
                "mbse/strategies/pf/controller.py"],
    "IMPL_ALT": ["mbse/strategies/alternatives/f25_stop.py"],
}


_SRC = None


def needs_src():
    """needs written by hand in this folder's Markdown, read straight from the files (no build needed):
    id -> dict(type, title, text, fields). Used for versions of requirements and cases, and their targets."""
    global _SRC
    if _SRC is None:
        import re
        _SRC = {}
        for dp, dn, fs in os.walk(HERE):
            dn[:] = [x for x in dn if x not in ("_build", ".venv", "generated", "results")]
            for f in fs:
                if f.endswith(".md"):
                    txt = open(os.path.join(dp, f), encoding="utf-8").read().replace("\r\n", "\n")
                    for m in re.finditer(r"^```\{(\w+)\} ?([^\n]*)\n(.*?)^```", txt, re.M | re.S):
                        fields = dict(re.findall(r"^:(\w+): ?([^\n]*)$", m.group(3), re.M))
                        if "id" in fields:
                            _SRC[fields["id"]] = dict(type=m.group(1), title=m.group(2), text=m.group(0), fields=fields)
    return _SRC


TARGET_OPS = {">=": lambda a, b: a >= b, "<=": lambda a, b: a <= b}


def targets(nid, text=None):
    """machine-readable targets of a requirement: [(metric, op, value)], from ':target: laps >= 28; outs <= 0.5'
    (text: another version of the target, e.g. the baseline's; default: the requirement as written now)"""
    import re
    t = needs_src().get(nid, {}).get("fields", {}).get("target", "") if text is None else text
    out = []
    for term in [x.strip() for x in t.split(";") if x.strip()]:
        m = re.fullmatch(r"(\w+)\s*(>=|<=)\s*([-\d.]+)", term)
        if not m:
            raise ValueError("%s の target が読めません：%s" % (nid, term))
        out.append((m.group(1), m.group(2), float(m.group(3))))
    return out


def judge(nid, values, text=None):
    """verdict of one requirement from measured values; None when the requirement has no target that was measured"""
    terms = [(k, op, v) for k, op, v in targets(nid, text) if values.get(k) is not None]
    if not terms:
        return None
    return "pass" if all(TARGET_OPS[op](values[k], v) for k, op, v in terms) else "fail"


def version(key):
    """short hash of the files of a simulator or design element (works for files not committed yet); for a need
    written by hand (requirement, case, ...) the hash of its block, so editing it makes its results stale"""
    if key not in SOURCES and key in needs_src() and not os.path.exists(os.path.join(ROOT, key)):
        return hashlib.sha1(needs_src()[key]["text"].encode("utf-8")).hexdigest()[:8]
    h = hashlib.sha1()
    for rel in SOURCES.get(key) or [key]:
        with open(os.path.join(ROOT, rel), "rb") as fh:
            h.update(fh.read().replace(b"\r\n", b"\n"))
    return h.hexdigest()[:8]


def split_ids(s):
    return [x.strip() for x in (s or "").split(",") if x.strip()]


def record(producer, results, depends):
    """write the results of one script (replacing its earlier ones) with the versions they depend on"""
    os.makedirs(RESULTS, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    ver = {k: version(k) for k in depends}
    out = []
    for r in results:
        # the case and the requirements it checks are versioned too: changing a requirement makes the result stale
        own = [r["case"]] + split_ids(needs_src().get(r["case"], {}).get("fields", {}).get("verifies")) + list(r.get("verdicts") or {})
        v = dict(ver, **{k: version(k) for k in own if k in needs_src()})
        out.append(dict(r, date=stamp, producer=producer, versions=v))
    path = os.path.join(RESULTS, producer + ".json")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(out, fh, ensure_ascii=False, indent=1)
    return path


# ---------------------------------------------------------------- generation
def need(kind, title, nid, body="", **opts):
    lines = ["```{%s} %s" % (kind, title), ":id: %s" % nid]
    lines += [":%s: %s" % (k, ", ".join(v) if isinstance(v, (list, tuple)) else v) for k, v in opts.items() if v not in (None, "", [])]
    return "\n".join(lines + ["", body, "```", ""]) if body else "\n".join(lines + ["```", ""])


def design_md():
    sys.path.insert(0, os.path.join(ROOT, "mbse", "capella"))
    sys.dont_write_bytecode = True
    import build_model as B
    B.use("Mini4WDAI")
    out = ["# 設計（Capella のモデルから自動生成）", "",
           "`mbse/capella/build_model.py` の表から作っています。手で直さないでください（ビルドのたびに作り直します）。", "",
           "## ベースラインの要求", ""]
    sat = {}
    for name, text, targets in B.REQS:
        rid = "REQ_" + name.split()[0]
        out.append(need("req", name.split(None, 1)[1], rid, text, tags="ベースライン"))
        for t in targets:
            sat.setdefault(("SA_F_" if t[0] == "f" else "SA_C_") + t[2:], []).append(rid)
    out += ["## システムの機能（SA）", ""]
    for k, (n, comp, _) in B.SA["funcs"].items():
        out.append(need("des", n, "DES_SA_F_" + k, "担当：%s" % B.SA["comps"][comp][0], satisfies=sat.get("SA_F_" + k), tags="SA"))
    for k, v in B.SA["comps"].items():
        if v[1] == "system":
            out.append(need("des", v[0], "DES_SA_C_" + k, "システム全体", satisfies=sat.get("SA_C_" + k), tags="SA"))
    out += ["## 論理構成（LA）", ""]
    for k, (n, comp, sa) in B.LA["funcs"].items():
        if B.LA["comps"][comp][1] == "part":
            out.append(need("des", n, "DES_LA_F_" + k, "論理部品：%s" % B.LA["comps"][comp][0], realizes="DES_SA_F_" + sa, tags="LA"))
    out += ["## 物理構成（PA）", ""]
    for k, v in B.PA["comps"].items():
        if v[1] == "soft":
            las = [f for f, (n, comp, sa) in B.LA["funcs"].items() if comp in v[2].split()]
            out.append(need("des", v[0], "DES_PA_" + k, "載る部品：%s" % B.PA["comps"][v[3]][0],
                            realizes=["DES_LA_F_" + f for f in las], tags="PA"))
    out += ["## 設計案（値）", ""]
    for c, (n, p) in B.CASES.items():
        body = "| 値 | |\n|---|---|\n" + "\n".join("| %s | %s |" % (B.PARAMS[k][0], v) for k, v in p.items() if k in B.PARAMS)
        out.append(need("des", n, "DES_CASE_" + c.upper(), body, tags="設計案", source="DES_CASES"))
    return "\n".join(out)


def load_results():
    res = []
    for f in sorted(os.listdir(RESULTS)) if os.path.isdir(RESULTS) else []:
        if f.endswith(".json"):
            with open(os.path.join(RESULTS, f), encoding="utf-8") as fh:
                res += json.load(fh)
    path = os.path.join(ROOT, "mbse", "capella", "real_check.csv")       # real runs against the prediction (no versions kept)
    with open(path, encoding="utf-8-sig") as fh:
        for i, r in enumerate(csv.DictReader(fh), 1):
            gap = float(r["gap_pct"])
            res.append(dict(id="RES_REAL_%02d" % i, case="VC_BASE_REAL", date=r["checked"], producer="capella/real_link.py check",
                            outcome="pass" if abs(gap) <= 5.0 else "fail", versions={},
                            value="実走 %s 秒、予測 %s 秒、差 %+.1f%%（%s）" % (r["real_two_laps_s"], r["sim_two_laps_s"], gap, r["run"][16:31])))
    return res


def results_md():
    cur = {}
    out = ["# 評価結果（自動生成）", "",
           "`results/*.json`（シミュレーションのスクリプトが `tracelib.record()` で書く）と `capella/real_check.csv` から作っています。", "",
           "「古い」は、結果を出したあとで、使ったシミュレーターか設計のファイルが変わったことを示します。", ""]
    for r in load_results():
        for k in r["versions"]:
            if k not in cur:
                try:
                    cur[k] = version(k)
                except OSError:
                    cur[k] = None                                    # the file is gone
        changed = [k for k, v in r["versions"].items() if cur.get(k) != v]
        stale = "版の記録なし" if not r["versions"] else ("古い（%s が変更）" % ", ".join(changed) if changed else "最新")
        ver = ", ".join("%s=%s" % kv for kv in r["versions"].items()) or "なし"
        body = "%s\n\n出した日時：%s ／ 出したもの：%s ／ 版：%s" % (r["value"], r["date"], r["producer"], ver)
        verd = ", ".join("%s=%s" % kv for kv in (r.get("verdicts") or {}).items())
        out.append(need("res", r.get("title") or r["value"][:40], r["id"], body, result_of=r["case"], outcome=r["outcome"],
                        stale=stale, date=r["date"], verdicts=verd, compliance=r.get("compliance")))
    return "\n".join(out)


IMPL_DIRS = {"mbse/strategies/dedicated": "専用設計", "mbse/strategies/pf": "プラットフォーム", "mbse/strategies/alternatives": "設計案"}


def impl_md():
    """implementation units: every class or function whose docstring says 'Implements: DES_...'"""
    import ast
    out = ["# 実装（コードから自動生成）", "",
           "docstring に `Implements: DES_...` と書いたクラスと関数です。版はファイルの中身から数えます。", ""]
    for d, tag in IMPL_DIRS.items():
        out += ["## " + tag, ""]
        for f in sorted(os.listdir(os.path.join(ROOT, d))):
            if not f.endswith(".py") or f.startswith("__"):
                continue
            rel = d + "/" + f
            tree = ast.parse(open(os.path.join(ROOT, rel), encoding="utf-8").read())
            for node in ast.walk(tree):
                if isinstance(node, (ast.ClassDef, ast.FunctionDef)):
                    doc = ast.get_docstring(node) or ""
                    des = [x.strip() for ln in doc.splitlines() if ln.strip().startswith("Implements:")
                           for x in ln.split(":", 1)[1].split(",")]
                    if des:
                        nid = "IMPL_%s_%s_%s" % ("D" if "dedicated" in d else "ALT" if "alternatives" in d else "PF", f[:-3].upper(), node.name)
                        body = "`%s` の `%s`（%d 行目）\n\n%s" % (rel, node.name, node.lineno, doc.splitlines()[0])
                        out.append(need("impl", "%s.%s" % (f[:-3], node.name), nid, body, implements=des, tags=tag,
                                        source=rel, version=version(rel)))
    return "\n".join(out)


def generate():
    os.makedirs(GEN, exist_ok=True)
    for name, text in (("design.md", design_md()), ("results.md", results_md()), ("impl.md", impl_md())):
        with open(os.path.join(GEN, name), "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
