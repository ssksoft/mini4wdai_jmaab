# 要求（大会ごと）

ベースラインの要求 R1〜R5 は Capella のモデルから作っています（[設計](generated/design.md)）。
ここには、大会のルールから翻訳した要求を書きます（[rule_change_impact.md](../rule_change_impact.md) の 4 章）。

## FSS2026

```{req} 3 分間に 26 周以上
:id: REQ_F26_R1
:tags: FSS2026
:replaces: REQ_R1
:invalidates: ASM_A1, ASM_A6

AI-FT コースで、3 分間の周回数が 26 周以上（1 周 約 23 m、平均 3.3 m/s 以上を 3 分保つ）。
```

```{req} 転倒・引っかかりで 3 秒止まらない
:id: REQ_F26_R2A
:tags: FSS2026
:replaces: REQ_R2
:invalidates: ASM_A2, ASM_A3

3 秒以上動けないと失格になるため、転倒・引っかかりはほぼ 0 回にする。
```

```{req} コースアウトは時間の損として評価する
:id: REQ_F26_R2B
:tags: FSS2026
:replaces: REQ_R2
:invalidates: ASM_A5

コースアウトしても、その場所から再走できる。置き直す時間を含めた周回数の期待値で評価する。
```

```{req} モーターは FA-130 と同じ形
:id: REQ_F26_R4
:tags: FSS2026
:replaces: REQ_R4
:invalidates: ASM_A8

タミヤの公認競技会規則に合う。電子部品を外せば普通のミニ四駆に戻せる。
```

```{req} 摩擦が変わっても転倒しない
:id: REQ_F26_R6
:tags: FSS2026

決勝の直前に公開される、スロープ上の摩擦の変化でも REQ_F26_R2A を満たす。
```

```{req} 置き直された場所から走れる
:id: REQ_F26_R9
:tags: FSS2026
:invalidates: ASM_A5

コースアウトした場所に置き直されても、位置を見つけ直して走れる。
```
