# 評価用シミュレーターの仕様

`scope` は、そのシミュレーターで確かめられる範囲です。評価ケースの `needs_scope` がこの範囲に入っていないと、[点検](check.md)で「範囲外」になります。
版は、`tracelib.SOURCES` に書いたファイルの中身から数えます。

```{sim} 3D 物理シミュレーター（MuJoCo、家庭用オーバル）
:id: SIM_M1
:scope: course_oval2, ramp_lc, battery, car_variation
:assumes: ASM_A1, ASM_A8
:source: SIM_M1

家庭用オーバル（2 レーン、立体レーンチェンジ）。車はマッドレイザーを実走 17 回に合わせたもの。
扱えないもの：3 レーンのコース、スロープ区間、ウェーブ、摩擦の変わる区間、2 台同時。
```

```{sim} 5 周シミュレーション（設計案の判定用）
:id: SIM_LAP
:scope: course_oval2, ramp_lc, battery, car_variation
:assumes: ASM_A1, ASM_A6, ASM_A8
:source: SIM_LAP

SIM_M1 の上で、設計案の値で 5 周を、ばらつきを入れた車で 120 回ずつ走らせる（`capella/run_sim.py`）。
```

```{sim} AI-FT 簡易モデル
:id: SIM_LIGHT
:scope: course_aift, multi_pitch, endurance_180s
:source: SIM_LIGHT

3 レーン、レーンチェンジ、ウェーブ、スロープを並べたコース。車はレーンに沿って走ると仮定し、IMU の値を計算する。
扱えないもの：ジャンプと着地の物理、摩擦、壁との接触。
```

```{sim} 実走（家庭用オーバル）
:id: SIM_REAL
:scope: course_oval2, ramp_lc, real_car
:assumes: ASM_A1

実車を家庭用オーバルで走らせる。走行は最大 20 秒（実走の安全ルール）。
```

```{sim} AI-FT 評価用シミュレーター（戦略の比較用）
:id: SIM_AIFT_EVAL
:scope: course_aift, multi_pitch, endurance_180s, restart_anywhere, friction_change, stop_position, line_sensor, wheel_encoder
:source: SIM_AIFT_EVAL

`mbse/strategies/aift_eval.py`。3 レーンの AI-FT コース、電池の電圧低下、モーターのブレーキ、坂の重力、IMU の雑音。
コースアウトの条件（車ごとにばらつく）：スロープの頂上で約 9 km/h より速い（大会ページの記述から）、登るレーンチェンジ、ウェーブ、カーブ。
大会の採点（3 分の周回数と再走、定位置停止、タイムラリー）を含む。
センサーの追加（設計案の評価のために足した）：スタートの線のセンサー（取り付けの誤差 0.5 mm、見落とし 0.5 %）、車輪の回転センサー（1.7 mm / カウント、練習からの縮尺の変化 0.1 %、ブレーキでの滑り 最大 4 %）。
扱えないもの：ジャンプと着地の物理、壁との接触、2 台同時、モーターの低速での引っかかり（這う速さで走れると仮定）。コースの寸法は図からの推定。
```
