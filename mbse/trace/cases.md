# 評価ケース

## ベースライン

```{vc} 5 周のタイム（設計案ごと）
:id: VC_BASE_R1
:verifies: REQ_R1
:tests: DES_CASE_NOW, DES_CASE_TUNED, DES_CASE_LIPOFAN, DES_CTRL_V4
:uses: SIM_LAP
:needs_scope: course_oval2, ramp_lc
:criterion: 満充電で 5 周の中央値 7.0 秒以下
```

```{vc} 完走率（設計案ごと）
:id: VC_BASE_R2
:verifies: REQ_R2, REQ_R3
:tests: DES_CASE_NOW, DES_CASE_TUNED, DES_CASE_LIPOFAN, DES_CTRL_V4
:uses: SIM_LAP
:needs_scope: course_oval2, ramp_lc, battery
:criterion: 満充電と残り少ないの両方で完走 95% 以上
```

```{vc} 実走と予測の照合
:id: VC_BASE_REAL
:verifies: REQ_R1
:tests: DES_CASE_NOW, DES_CTRL_V4
:uses: SIM_REAL, SIM_M1
:needs_scope: course_oval2, real_car
:criterion: 2 周分のタイムの、実走と予測の差が ±5% 以内
```

## FSS2026

```{vc} AI-FT で地図ができ、スロープを上限内で通る
:id: VC_F26_MAP
:verifies: REQ_F26_R2A
:tests: DES_CTRL_V7
:uses: SIM_LIGHT
:needs_scope: course_aift, multi_pitch
:criterion: 180 秒、コースアウトなし（スロープの頂上から 0.55 m 以上飛ばない）
```

```{vc} スロープのジャンプと着地
:id: VC_F26_JUMP
:verifies: REQ_F26_R2A
:tests: DES_CTRL_V7, DES_BODY
:uses: SIM_LIGHT
:needs_scope: course_aift, jump_landing
:criterion: スロープを 40 回通って、着地での転倒 0 回
```

```{vc} 3 分耐久の周回数
:id: VC_F26_LAPS
:verifies: REQ_F26_R1, REQ_F26_R2B
:tests: DES_CTRL_V7
:uses: SIM_M1
:needs_scope: course_aift, endurance_180s, restart_anywhere
:criterion: 周回数の期待値 26 周以上（コースアウトは 1 回 7 秒の損）
```

```{vc} 摩擦の変化
:id: VC_F26_FRICTION
:verifies: REQ_F26_R6
:tests: DES_CTRL_V7
:uses: SIM_M1
:needs_scope: course_aift, friction_change
:criterion: 摩擦を 0.5〜1.5 倍に振って、転倒 0 回
```
