# プラットフォーム：共通の土台＋大会ごとのバリアント

共通の要求は、複数の大会のルールから導いた、全バリアントに必要なものです。バリアントの要求は大会ごとです。
実装は [pf/](../../strategies/pf)（`core.py`、`modes.py`、`controller.py` が共通、`variants.py` がバリアント）。

## 共通の要求

```{req} コースを決め打ちしない
:id: PSR_C_01
:tags: プラットフォーム, 共通
:target: map_err <= 0.03
:absorbs: ルールの値の変更（バリアントで吸収）
:derives: RULE_AIFT_COURSE

練習走行 1 回（30 秒）で地図を作り、保存して使う。1 周の長さの誤差は 3% 以内。
```

```{req} 場所ごとの上限
:id: PSR_C_02
:tags: プラットフォーム, 共通
:target: dnf <= 0; outs <= 0.5
:absorbs: ルールの値の変更（バリアントで吸収）
:derives: RULE_G26_RERUN, RULE_F26_RERUN, RULE_F25_OUT

カーブは半径から、機首が上がる場所は高さの区分（高・中・小）から上限を決める。値はバリアントで与える。
```

```{req} 車両モデルを切り替えられる
:id: PSR_C_03
:tags: プラットフォーム, 共通
:target: ran >= 1
:absorbs: ルールの値の変更（バリアントで吸収）
:derives: RULE_G26_POWER, RULE_F26_POWER, RULE_F26_MOTOR, RULE_F25_POWER

電源（3.2 V／4.3 V）とモーターの違いを、バリアントの車両モデルで吸収する。
```

```{req} 走り方のモードを選べる
:id: PSR_C_04
:tags: プラットフォーム, 共通
:target: ran >= 1
:absorbs: ルールの値の変更（バリアントで吸収）
:derives: RULE_G26_SCORE, RULE_F26_SCORE, RULE_F25_STOP, RULE_F25_RALLY

耐久、定位置停止、タイムラリーを、バリアントで選ぶ。
```

```{req} 再走のあとも走り続ける
:id: PSR_C_05
:tags: プラットフォーム, 共通
:target: dnf <= 0; outs <= 0.5
:absorbs: ルールの値の変更（バリアントで吸収）
:derives: RULE_G26_RERUN, RULE_F26_RERUN

コースアウトして置き直されたら、止まった状態から走り直し、その場所の上限を下げる。
```

## バリアントの要求

```{req} GAT2026：3 分間に平均 26 周以上
:id: PSR_V_G26_01
:tags: プラットフォーム, GAT2026
:target: laps >= 26
:derives: RULE_G26_SCORE, RULE_G26_POWER

ニッケル水素 2 本、MA シャーシ＋マッハダッシュPRO。
```

```{req} GAT2026：転倒しない、コースアウトは少なく
:id: PSR_V_G26_02
:tags: プラットフォーム, GAT2026
:target: dnf <= 0; outs <= 0.5
:derives: RULE_G26_RERUN

40 回で転倒 0 回、コースアウトは平均 0.5 回以下。
```

```{req} FSS2026：予選で 3 分間に平均 28 周以上
:id: PSR_V_F26_01
:tags: プラットフォーム, FSS2026
:target: laps >= 28; outs <= 0.5
:derives: RULE_F26_SCORE, RULE_F26_POWER, RULE_F26_MOTOR

LiPo 1 セル、片軸シャーシ＋FA-130 形モーター。
予選のコースアウトは平均 0.5 回以下（再走で周回を失うため）。
```

```{req} FSS2026：摩擦が変わっても転倒しない
:id: PSR_V_F26_02
:tags: プラットフォーム, FSS2026
:target: dnf <= 0
:derives: RULE_F26_RERUN, RULE_F26_FRICTION

予選と決勝の両方で、40 回で転倒 0 回。予選のコースアウトは平均 0.5 回以下。
```

```{req} FSS2025：種目 1 で平均 80 点以上
:id: PSR_V_F25_01
:tags: プラットフォーム, FSS2025
:target: score >= 80
:derives: RULE_F25_STOP, RULE_F25_POWER

3 周してスタートの線に止まる。
```

```{req} FSS2025：種目 2 で平均 80 点以上
:id: PSR_V_F25_02
:tags: プラットフォーム, FSS2025
:target: score >= 80
:derives: RULE_F25_RALLY, RULE_F25_POWER

3 周を 21.212 秒に合わせる。
```

```{req} FSS2025：コースアウトしない
:id: PSR_V_F25_03
:tags: プラットフォーム, FSS2025
:target: fails <= 0
:derives: RULE_F25_OUT

両種目とも、40 回でコースアウト 0 回。
```

## 共通の設計

`contributes`（寄与する）は、共通の設計が、大会ごとの要求の達成に効いていることを示します。大会ごとの要求が不合格のとき、原因の候補になる共通の設計です。

```{des} 地図（練習走行で作り、保存する）
:id: DES_PF_MAP
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_01
:contributes: PSR_V_G26_01, PSR_V_F26_01, PSR_V_F25_01, PSR_V_F25_02
```

```{des} 速度と位置の推定（地図に合わせる）
:id: DES_PF_EST
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_01, PSR_C_03
:contributes: PSR_V_G26_01, PSR_V_F26_01, PSR_V_F25_01, PSR_V_F25_02
```

```{des} 場所ごとの上限とブレーキ（半径と高さの区分から）
:id: DES_PF_PLAN
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_02
:contributes: PSR_V_G26_01, PSR_V_G26_02, PSR_V_F26_01, PSR_V_F26_02, PSR_V_F25_03
```

```{des} 再走のあと、コースアウトした場所の上限を下げる
:id: DES_PF_RECOVER
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_05
:contributes: PSR_V_G26_02, PSR_V_F26_02
```

```{des} 目標速度からの出力
:id: DES_PF_DRIVE
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_03
:contributes: PSR_V_G26_01, PSR_V_F26_01, PSR_V_F25_01, PSR_V_F25_02
```

```{des} モード：耐久
:id: DES_PF_MODE_ENDURANCE
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_04
:contributes: PSR_V_G26_01, PSR_V_F26_01
```

```{des} モード：定位置停止
:id: DES_PF_MODE_STOP
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_04
:contributes: PSR_V_F25_01
```

```{des} モード：タイムラリー
:id: DES_PF_MODE_RALLY
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_04
:contributes: PSR_V_F25_02
```

```{des} バリアントのしくみ（車両モデル、上限の表、モード）
:id: DES_PF_VARIANT
:tags: プラットフォーム, 共通
:absorbs: ルールの値の変更（バリアントで吸収）
:satisfies: PSR_C_03, PSR_C_04
```

## バリアントの設計

```{des} GAT2026 のバリアント
:id: DES_PFV_G26
:tags: プラットフォーム, GAT2026
:satisfies: PSR_V_G26_01, PSR_V_G26_02
:realizes: DES_PF_VARIANT
```

```{des} FSS2026 のバリアント（FA-130 の車両モデル、決勝の摩擦の設定）
:id: DES_PFV_F26
:tags: プラットフォーム, FSS2026
:satisfies: PSR_V_F26_01, PSR_V_F26_02
:realizes: DES_PF_VARIANT
```

```{des} FSS2025 のバリアント（安全側の上限、停止とタイムラリー）
:id: DES_PFV_F25
:tags: プラットフォーム, FSS2025
:satisfies: PSR_V_F25_01, PSR_V_F25_02, PSR_V_F25_03
:realizes: DES_PF_VARIANT
```
