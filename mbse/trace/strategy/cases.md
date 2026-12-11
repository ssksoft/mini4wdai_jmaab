# 評価ケース（両方の戦略）

評価は [aift_eval.py](../../strategies/aift_eval.py)（SIM_AIFT_EVAL）で、調整に使っていない 40 通りの車の状態で行います（`evaluate.py`）。

```{vc} 専用設計 GAT2026：3 分耐久
:id: VC_D_G26
:tags: 専用設計, GAT2026
:verifies: DSR_G26_01, DSR_G26_02
:tests: DES_D_G26_COURSE, DES_D_G26_EST, DES_D_G26_PLAN, DES_D_G26_RECOVER, DES_D_G26_DRIVE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, endurance_180s, restart_anywhere, multi_pitch
:criterion: 平均 26 周以上、転倒 0 回、コースアウト平均 0.5 回以下
```

```{vc} 専用設計 FSS2026：予選
:id: VC_D_F26
:tags: 専用設計, FSS2026
:verifies: DSR_F26_01, DSR_F26_02
:tests: DES_D_F26_COURSE, DES_D_F26_EST, DES_D_F26_PLAN, DES_D_F26_RECOVER, DES_D_F26_DRIVE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, endurance_180s, restart_anywhere, multi_pitch
:criterion: 平均 28 周以上、転倒 0 回、コースアウト平均 0.5 回以下
```

```{vc} 専用設計 FSS2026：決勝（摩擦の変化）
:id: VC_D_F26_FINAL
:tags: 専用設計, FSS2026
:verifies: DSR_F26_02
:tests: DES_D_F26_FRICTION, DES_D_F26_PLAN
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, endurance_180s, restart_anywhere, multi_pitch, friction_change
:criterion: 転倒 0 回
```

```{vc} 専用設計 FSS2025：種目 1
:id: VC_D_F25_STOP
:tags: 専用設計, FSS2025
:verifies: DSR_F25_01, DSR_F25_03
:tests: DES_D_F25_COURSE, DES_D_F25_EST, DES_D_F25_PLAN, DES_D_F25_STOP, DES_D_F25_DRIVE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, stop_position
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} 専用設計 FSS2025：種目 2
:id: VC_D_F25_RALLY
:tags: 専用設計, FSS2025
:verifies: DSR_F25_02, DSR_F25_03
:tests: DES_D_F25_COURSE, DES_D_F25_EST, DES_D_F25_PLAN, DES_D_F25_RALLY, DES_D_F25_DRIVE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} プラットフォーム：練習走行で地図ができる
:id: VC_P_MAP
:tags: プラットフォーム, GAT2026, FSS2026, FSS2025
:verifies: PSR_C_01
:tests: DES_PF_MAP, DES_PF_EST
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch
:criterion: 3 つのバリアントすべてで地図ができ、1 周の長さの誤差 3% 以内
```

```{vc} プラットフォーム GAT2026：3 分耐久
:id: VC_P_G26
:tags: プラットフォーム, GAT2026
:verifies: PSR_V_G26_01, PSR_V_G26_02, PSR_C_02, PSR_C_03, PSR_C_04, PSR_C_05
:tests: DES_PFV_G26, DES_PF_EST, DES_PF_PLAN, DES_PF_RECOVER, DES_PF_DRIVE, DES_PF_MODE_ENDURANCE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, endurance_180s, restart_anywhere, multi_pitch
:criterion: 平均 26 周以上、転倒 0 回、コースアウト平均 0.5 回以下
```

```{vc} プラットフォーム FSS2026：予選
:id: VC_P_F26
:tags: プラットフォーム, FSS2026
:verifies: PSR_V_F26_01, PSR_V_F26_02, PSR_C_02, PSR_C_03, PSR_C_04, PSR_C_05
:tests: DES_PFV_F26, DES_PF_EST, DES_PF_PLAN, DES_PF_RECOVER, DES_PF_DRIVE, DES_PF_MODE_ENDURANCE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, endurance_180s, restart_anywhere, multi_pitch
:criterion: 平均 28 周以上、転倒 0 回、コースアウト平均 0.5 回以下
```

```{vc} プラットフォーム FSS2026：決勝（摩擦の変化）
:id: VC_P_F26_FINAL
:tags: プラットフォーム, FSS2026
:verifies: PSR_V_F26_02
:tests: DES_PFV_F26, DES_PF_PLAN
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, endurance_180s, restart_anywhere, multi_pitch, friction_change
:criterion: 転倒 0 回
```

```{vc} プラットフォーム FSS2025：種目 1
:id: VC_P_F25_STOP
:tags: プラットフォーム, FSS2025
:verifies: PSR_V_F25_01, PSR_V_F25_03, PSR_C_04
:tests: DES_PFV_F25, DES_PF_EST, DES_PF_PLAN, DES_PF_MODE_STOP, DES_PF_DRIVE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch, stop_position
:criterion: 平均 80 点以上、コースアウト 0 回
```

```{vc} プラットフォーム FSS2025：種目 2
:id: VC_P_F25_RALLY
:tags: プラットフォーム, FSS2025
:verifies: PSR_V_F25_02, PSR_V_F25_03, PSR_C_04
:tests: DES_PFV_F25, DES_PF_EST, DES_PF_PLAN, DES_PF_MODE_RALLY, DES_PF_DRIVE
:uses: SIM_AIFT_EVAL
:needs_scope: course_aift, multi_pitch
:criterion: 平均 80 点以上、コースアウト 0 回
```
