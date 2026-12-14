# 設計案：FSS2025 種目 1（定位置停止）

プラットフォームの FSS2025 の車は、要求 PSR_V_F25_01（種目 1 で平均 80 点以上）を満たしません（止まる位置のずれ 中央値 49 mm。80 点には約 5 mm が要る）。
`impact.py` の判定は「設計変更が必要」で、値の探し直し（案 A）だけでは届かない見込みのため、構成を変える案（B、C、D）を作りました。
採用中の設計（DES_PFV_F25）は変えていません。案は `mbse/strategies/alternatives/` にあり、`evaluate_alt.py` が同じ手順で評価し、要求の遵守率を採用中の設計と比べます。

設計案の評価結果は、要求の状態（点検ページの合否）には入れません。採用すると決めたら、採用中の設計に取り込み、評価し直します。

## 案が置く前提

```{asm} スタートの線を反射型センサーで見分けられる
:id: ASM_ALT_LINE

AI-FT コースのスタートの線が、周りと色（反射）が違うこと。実物のコースで確かめていない。
```

```{asm} 大会のルールでセンサーを足せる
:id: ASM_ALT_PARTS

FSS2025 の車両規定で、センサーの追加が認められること。規定の原文で確かめていない。
```

## 設計案

```{des} 案 A：値の探し直し（部品は足さない）
:id: DES_ALT_F25_A
:tags: 設計案, FSS2025
:alternative_of: DES_PFV_F25, DES_PF_MODE_STOP, DES_PF_EST
:proposes: PSR_V_F25_01

止まる減速度と、場所ごとの上限を、広い範囲で探し直す。
```

```{des} 案 B：スタートの線のセンサーを足す
:id: DES_ALT_F25_B
:tags: 設計案, FSS2025
:alternative_of: DES_PFV_F25, DES_PF_MODE_STOP, DES_PF_EST
:proposes: PSR_V_F25_01
:assumes: ASM_ALT_LINE, ASM_ALT_PARTS

車の先端に反射型センサーを付け、線を見るたびに位置を線に合わせ、1 周の長さを線から線で測る。最後の線の手前で這う速さまで落とし、線を見たら止める。
```

```{des} 案 C：車輪の回転センサーを足す
:id: DES_ALT_F25_C
:tags: 設計案, FSS2025
:alternative_of: DES_PFV_F25, DES_PF_MODE_STOP, DES_PF_EST
:proposes: PSR_V_F25_01
:assumes: ASM_ALT_PARTS

距離と速さを車輪の回転から測る（地図も同じ単位で作る）。地図の目印に合わせる処理は残す。
```

```{des} 案 D：線のセンサーと回転センサーの両方を足す（B と C を評価したあとに作った案）
:id: DES_ALT_F25_D
:tags: 設計案, FSS2025
:alternative_of: DES_PFV_F25, DES_PF_MODE_STOP, DES_PF_EST
:proposes: PSR_V_F25_01
:assumes: ASM_ALT_LINE, ASM_ALT_PARTS

B は這うときに本当の速さがわからず、線の手前で止まってしまう走行があった。回転センサーで這う速さを測る。
```

## 設計案の評価ケース

採用中の設計と同じ評価（調整 24 通り、評価 40 通り）です。種目 2 は、同じ車（センサーつき）で悪くならないかを見ます。

```{vc} 案 A：FSS2025 種目 1
:id: VC_ALT_A_F25_STOP
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_01, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_A
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, stop_position
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 A：FSS2025 種目 2
:id: VC_ALT_A_F25_RALLY
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_02, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_A
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 B：FSS2025 種目 1
:id: VC_ALT_B_F25_STOP
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_01, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_B
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, stop_position, line_sensor
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 B：FSS2025 種目 2
:id: VC_ALT_B_F25_RALLY
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_02, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_B
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, line_sensor
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 C：FSS2025 種目 1
:id: VC_ALT_C_F25_STOP
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_01, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_C
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, stop_position, wheel_encoder
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 C：FSS2025 種目 2
:id: VC_ALT_C_F25_RALLY
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_02, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_C
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, wheel_encoder
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 D：FSS2025 種目 1
:id: VC_ALT_D_F25_STOP
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_01, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_D
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, stop_position, line_sensor, wheel_encoder
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 案 D：FSS2025 種目 2
:id: VC_ALT_D_F25_RALLY
:tags: 設計案, FSS2025
:verifies: PSR_V_F25_02, PSR_V_F25_03, PSR_C_04
:tests: DES_ALT_F25_D
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, line_sensor, wheel_encoder
:criterion: 平均 80 点以上、コースアウト 0 回
```
