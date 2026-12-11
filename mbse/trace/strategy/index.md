# 専用設計とプラットフォーム：要求から評価まで

3 つの大会（GAT2026、FSS2026、FSS2025）について、2 つの戦略で、システム要求、設計、実装、評価までを行いました。
比べた結果の説明は [platform_vs_dedicated_trial.md](../../platform_vs_dedicated_trial.md) にあります。

```
大会のルール RULE ←導出元── システム要求（DSR：専用設計 ／ PSR：プラットフォーム）
                               ↑満たす
                             設計 DES ←実装する── 実装 IMPL（コードの docstring から自動）
                               ↑評価対象
評価ケース VC ──検証する→ システム要求、──使う→ SIM_AIFT_EVAL
  ↑結果
評価結果 RES（evaluate.py が自動で書く。シミュレーターと実装の版つき）
```

```{toctree}
:maxdepth: 1

rules
dedicated
platform
cases
alternatives
