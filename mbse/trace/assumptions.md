# 設計の前提

要求の表には書かれていないが、設計とシミュレーターが置いている前提です。新しい要求が前提を壊すと、その前提に依存する設計と評価に影響が広がります（[点検](check.md)の影響調査）。

```{asm} 家庭用オーバル（2 レーン）で、事前にわかっている
:id: ASM_A1
```

```{asm} 2 周（720°）で元のレーンに戻る
:id: ASM_A2
```

```{asm} 機首が上がる場所（登り口）は 2 周に 1 か所
:id: ASM_A3
```

```{asm} コースアウトしたら、その走行は終わり
:id: ASM_A5
```

```{asm} 1 回の走行は 10〜20 秒
:id: ASM_A6
```

```{asm} モーターは PRO（両軸）、シャーシは MA
:id: ASM_A8
```

## 前提に依存する設計（手で書く分）

Capella のモデルにない、ファームウェアの制御です。

```{des} 地図を作る制御（v7、SPEED_CTRL=3）
:id: DES_CTRL_V7
:realizes: DES_LA_F_limit, DES_LA_F_ramp
:assumes: ASM_A2, ASM_A3, ASM_A6
:source: DES_CTRL_V7

ゆっくり約 2 周して地図を作り、場所ごとの上限で走る。登り口は前の登り口から 720° ごとだけ受け付ける。
```

```{des} 車両モデルを使う速度制御（v4、SPEED_CTRL=2）
:id: DES_CTRL_V4
:realizes: DES_LA_F_speed, DES_LA_F_limit, DES_LA_F_ramp
:assumes: ASM_A1, ASM_A3, ASM_A8
:source: DES_CTRL_V4

家庭用オーバルの登り口の位置を決め打ちし、電圧と IMU から速度を推定して上限を守る。
```

```{des} 車体（マッドレイザー、マッハダッシュPRO）
:id: DES_BODY
:realizes: DES_PA_s_body, DES_PA_s_mot
:assumes: ASM_A8
```
