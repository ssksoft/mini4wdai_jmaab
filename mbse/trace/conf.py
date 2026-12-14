# -*- coding: utf-8 -*-
"""Sphinx-needs settings of the traceability ledger.  Build: python mbse/trace/build.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tracelib  # noqa: E402

tracelib.generate()                       # design from the Capella tables, results from results/*.json

project = "ミニ四駆AI トレーサビリティ（試作）"
language = "ja"
extensions = ["myst_parser", "sphinx_needs"]
source_suffix = {".md": "markdown"}
exclude_patterns = ["_build", ".venv", "README.md", "generated/check_body.md", "generated/matrix_body.md"]
myst_enable_extensions = ["colon_fence"]
html_theme = "alabaster"

needs_types = [
    dict(directive="req", title="要求", prefix="REQ_", color="#DCE9F5", style="node"),
    dict(directive="asm", title="前提", prefix="ASM_", color="#F5EBD6", style="node"),
    dict(directive="des", title="設計", prefix="DES_", color="#E3F0DA", style="node"),
    dict(directive="vc", title="評価ケース", prefix="VC_", color="#EADCF0", style="node"),
    dict(directive="sim", title="シミュレーター仕様", prefix="SIM_", color="#F0DCDC", style="node"),
    dict(directive="res", title="評価結果", prefix="RES_", color="#EEEEEE", style="node"),
    dict(directive="rule", title="大会のルール", prefix="RULE_", color="#FFF3C4", style="node"),
    dict(directive="impl", title="実装", prefix="IMPL_", color="#D9EAD3", style="node"),
]
needs_links = {
    "satisfies": dict(outgoing="満たす", incoming="満たされる"),       # des -> req
    "realizes": dict(outgoing="実現する", incoming="実現される"),       # des -> des (lower level -> upper level)
    "assumes": dict(outgoing="前提にする", incoming="前提にされる"),     # des / sim -> asm
    "replaces": dict(outgoing="置き換える", incoming="置き換えられる"),   # new req -> baseline req
    "invalidates": dict(outgoing="前提を壊す", incoming="壊される"),     # req -> asm
    "verifies": dict(outgoing="検証する", incoming="検証される"),       # vc -> req
    "tests": dict(outgoing="評価対象", incoming="評価される"),          # vc -> des
    "uses": dict(outgoing="使う", incoming="使われる"),                 # vc -> sim
    "result_of": dict(outgoing="結果", incoming="結果がある"),          # res -> vc
    "derives": dict(outgoing="導出元", incoming="導出される"),          # req -> rule
    "implements": dict(outgoing="実装する", incoming="実装される"),     # impl -> des
    "alternative_of": dict(outgoing="の代わりの案", incoming="代わりの案"),   # alternative des -> adopted des
    "proposes": dict(outgoing="満たすための案", incoming="案"),              # alternative des -> req
    "contributes": dict(outgoing="寄与する", incoming="寄与される"),    # common des -> variant req
}
needs_fields = {
    "scope": dict(description="シミュレーターが扱える範囲（カンマ区切り）", nullable=True),
    "needs_scope": dict(description="評価ケースが必要とする範囲（カンマ区切り）", nullable=True),
    "criterion": dict(description="合格の基準", nullable=True),
    "outcome": dict(description="pass / fail", nullable=True),
    "stale": dict(description="最新 / 古い / 版の記録なし", nullable=True),
    "date": dict(description="結果を出した日時", nullable=True),
    "target": dict(description="目標値（機械が読む形：指標 >= 値; …。指標は laps, outs, dnf, score, fails, ran（走れた）, map_err（地図の長さの誤差の比）", nullable=True),
    "compliance": dict(description="要求の遵守率（満たす要求の数 / 全体）", nullable=True),
    "verdicts": dict(description="要求ごとの判定（要求 ID=pass/fail）", nullable=True),
    "absorbs": dict(description="共通の要求が吸収するルールの変化（ここで影響が止まる）", nullable=True),
    "version": dict(description="実装のファイルの版（中身のハッシュ）", nullable=True),
    "source": dict(description="版を数えるファイルの組（tracelib.SOURCES のキー）", nullable=True),
}
needs_id_regex = r"^[A-Za-z0-9_]{5,}"
needs_build_json = True

import os as _os
_os.makedirs(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "generated", "board"), exist_ok=True)
html_extra_path = ["generated/board"]      # board.html: the roomy pan/zoom diagram (made by check_trace.py)
