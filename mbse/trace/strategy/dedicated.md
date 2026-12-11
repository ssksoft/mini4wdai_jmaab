# 専用設計：3 台の車

大会ごとに別の車（システム）を作りました。コースは AI-FT の図から作った表、制御は大会ごとのファイルです。
2 台目以降は、GAT2026 のファイルを写して変えました（[dedicated/](../../strategies/dedicated)）。

## GAT2026 用の車（`gat2026.py`）

### システム要求

```{req} 3 分間に平均 26 周以上
:id: DSR_G26_01
:tags: 専用設計, GAT2026
:target: laps >= 26
:derives: RULE_G26_SCORE, RULE_G26_POWER, RULE_AIFT_COURSE

ニッケル水素 2 本、MA シャーシ＋マッハダッシュPRO で、AI-FT コースを 3 分間走り、平均 26 周以上。
```

```{req} 転倒しない、コースアウトは少なく
:id: DSR_G26_02
:tags: 専用設計, GAT2026
:target: dnf <= 0; outs <= 0.5
:derives: RULE_G26_RERUN

40 回で転倒 0 回、コースアウトは平均 0.5 回以下。
```

### 設計

```{des} コースの表（AI-FT の図から）
:id: DES_D_G26_COURSE
:tags: 専用設計, GAT2026
:satisfies: DSR_G26_01
```

```{des} 速度と位置の推定（表に合わせる）
:id: DES_D_G26_EST
:tags: 専用設計, GAT2026
:satisfies: DSR_G26_01, DSR_G26_02
```

```{des} 場所ごとの上限とブレーキ
:id: DES_D_G26_PLAN
:tags: 専用設計, GAT2026
:satisfies: DSR_G26_01, DSR_G26_02
```

```{des} 再走のあと、コースアウトした場所の上限を下げる
:id: DES_D_G26_RECOVER
:tags: 専用設計, GAT2026
:satisfies: DSR_G26_02
```

```{des} 目標速度からの出力（ニッケル水素用の車両モデル）
:id: DES_D_G26_DRIVE
:tags: 専用設計, GAT2026
:satisfies: DSR_G26_01
```

## FSS2026 用の車（`fss2026.py`）

### システム要求

```{req} 予選で 3 分間に平均 28 周以上
:id: DSR_F26_01
:tags: 専用設計, FSS2026
:target: laps >= 28; outs <= 0.5
:derives: RULE_F26_SCORE, RULE_F26_POWER, RULE_F26_MOTOR, RULE_AIFT_COURSE

LiPo 1 セル、片軸シャーシ＋FA-130 形モーターで、AI-FT コースを 3 分間走り、平均 28 周以上（摩擦の変化なし）。
予選のコースアウトは平均 0.5 回以下（再走で周回を失うため）。
```

```{req} 摩擦が変わっても転倒しない
:id: DSR_F26_02
:tags: 専用設計, FSS2026
:target: dnf <= 0
:derives: RULE_F26_RERUN, RULE_F26_FRICTION

予選と決勝（摩擦の変化あり）の両方で、40 回で転倒 0 回。予選のコースアウトは平均 0.5 回以下。
```

### 設計

```{des} コースの表（AI-FT の図から）
:id: DES_D_F26_COURSE
:tags: 専用設計, FSS2026
:satisfies: DSR_F26_01
```

```{des} 速度と位置の推定（FA-130 の車両モデル）
:id: DES_D_F26_EST
:tags: 専用設計, FSS2026
:satisfies: DSR_F26_01, DSR_F26_02
```

```{des} 場所ごとの上限とブレーキ
:id: DES_D_F26_PLAN
:tags: 専用設計, FSS2026
:satisfies: DSR_F26_01, DSR_F26_02
```

```{des} 決勝の設定（スロープの上限とブレーキを下げる）
:id: DES_D_F26_FRICTION
:tags: 専用設計, FSS2026
:satisfies: DSR_F26_02
```

```{des} 再走のあと、コースアウトした場所の上限を下げる
:id: DES_D_F26_RECOVER
:tags: 専用設計, FSS2026
:satisfies: DSR_F26_02
```

```{des} 目標速度からの出力（LiPo）
:id: DES_D_F26_DRIVE
:tags: 専用設計, FSS2026
:satisfies: DSR_F26_01
```

## FSS2025 用の車（`fss2025.py`）

### システム要求

```{req} 種目 1 で平均 80 点以上
:id: DSR_F25_01
:tags: 専用設計, FSS2025
:target: score >= 80
:derives: RULE_F25_STOP, RULE_F25_POWER, RULE_AIFT_COURSE

ニッケル水素 2 本、MA シャーシ＋マッハダッシュPRO で、3 周してスタートの線に止まり、平均 80 点以上。
```

```{req} 種目 2 で平均 80 点以上
:id: DSR_F25_02
:tags: 専用設計, FSS2025
:target: score >= 80
:derives: RULE_F25_RALLY, RULE_F25_POWER

3 周を 21.212 秒に合わせ、平均 80 点以上。
```

```{req} コースアウトしない
:id: DSR_F25_03
:tags: 専用設計, FSS2025
:target: fails <= 0
:derives: RULE_F25_OUT

両種目とも、40 回でコースアウト 0 回。
```

### 設計

```{des} コースの表（AI-FT の図から）
:id: DES_D_F25_COURSE
:tags: 専用設計, FSS2025
:satisfies: DSR_F25_01, DSR_F25_02
```

```{des} 速度と位置の推定（表に合わせる）
:id: DES_D_F25_EST
:tags: 専用設計, FSS2025
:satisfies: DSR_F25_01, DSR_F25_02
```

```{des} 場所ごとの上限とブレーキ（安全側）
:id: DES_D_F25_PLAN
:tags: 専用設計, FSS2025
:satisfies: DSR_F25_03
```

```{des} 3 周のあと線に止まるブレーキ
:id: DES_D_F25_STOP
:tags: 専用設計, FSS2025
:satisfies: DSR_F25_01
```

```{des} 目標時間に合わせる速度の調整
:id: DES_D_F25_RALLY
:tags: 専用設計, FSS2025
:satisfies: DSR_F25_02
```

```{des} 目標速度からの出力
:id: DES_D_F25_DRIVE
:tags: 専用設計, FSS2025
:satisfies: DSR_F25_01, DSR_F25_02
```
