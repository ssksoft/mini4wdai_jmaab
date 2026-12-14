# ミニ四駆AI トレーサビリティ（試作）

システム要求、設計、評価ケース、評価用シミュレーターの仕様、評価結果を、ID とリンクでつないだ台帳です。

```
要求 REQ ←満たす── 設計 DES ──前提にする→ 前提 ASM ←前提を壊す── 新しい要求（大会のルール）
  ↑                    ↑
 検証する            評価対象
  │                    │
評価ケース VC ──使う→ シミュレーター仕様 SIM
  ↑
 結果
  │
評価結果 RES（シミュレーターと設計の版つき）
```

| 種類 | 書き方 |
|---|---|
| 要求（大会ごと）、前提、シミュレーター仕様、評価ケース | このフォルダの Markdown に手で書く |
| ベースラインの要求、設計 | Capella の表（`mbse/capella/build_model.py`）から自動で作る |
| 評価結果 | シミュレーションのスクリプトが `tracelib.record()` で `results/` に書く。実走との照合は `capella/real_check.csv` から |

ビルド：`mbse/trace/.venv/Scripts/python mbse/trace/build.py`（HTML と、抜けや古い結果の点検）

変更の影響（ビルドした台帳をたどるだけで、毎回同じ答えが出ます）：

| 使い方 | 出るもの |
|---|---|
| `mbse/trace/.venv/Scripts/python mbse/trace/impact.py RULE_F26_POWER` | その成果物の上流（元のルール、要求、設計）と下流（設計 → 実装 → 評価ケース → 結果）、寄与する共通の設計、やり直す評価のコマンド |
| `… impact.py --git` | コミット前に変えたファイルから、変えた成果物（Markdown は変えた行の成果物だけ）と、その影響、やり直す評価 |
| `… impact.py --git main` | ブランチの差分から、同じもの |
| `… impact.py mbse/strategies/pf/core.py` | 指定したファイルから、同じもの |

中身を読んで「本当に影響があるか」「どう直すか」を決めるのは人（または Claude）です。このツールの出力を渡すと、読む範囲を絞れます。

```{toctree}
:maxdepth: 1

check
matrix
requirements
assumptions
simulators
cases
generated/design
generated/impl
generated/results
strategy/index
