# Capella のシステムモデル

ミニ四駆AI の要求、機能、部品とそのつながりを、[Capella](https://mbse-capella.org/)（7.1.1）のモデルにしたものです。走行シミュレーション、実走の記録、GitHub の CI とつながっています。

| モデル | 中身 |
|---|---|
| `Mini4WDAI/` | 今の車体（ニッケル水素 2 本）。設計案「今の車体（既定の設定）」「今の車体（調整した設定）」「LiPo + 吸引」 |
| `Mini4WDAI_LiPoFan/` | LiPo + 吸引ファンの車体。吸引ファン、ファン用 LiPo、ファン用スイッチ回路、スカートを追加 |

どちらにも、運用・システム・論理・物理の 4 段階と、要求 R1〜R5（[../requirements_and_design.md](../requirements_and_design.md)）、図 4 枚が入っています。

| 図 | 内容 |
|---|---|
| [SAB] 全体像 | 走らせる人、コース、ミニ四駆AI の関係 |
| [LAB] 制御の構成 | 計測、速度推定、上限の判断、出力の制御などのつながり |
| [LDFB] 信号の流れ | 機能どうしの信号（今の制御 `real_v4.py` と同じ流れ） |
| [PAB] 部品とソフトの配置 | XIAO、ドライバー、モーター、電池と、それぞれに載るソフト |

## ファイル

| ファイル | 役割 |
|---|---|
| `build_model.py` | 表からモデル（`.capella`）を作る。モデルの中身はこのファイルの表で管理する |
| `run_sim.py` | 設計案の値で走行シミュレーションを回し、要求 R1〜R3 の判定をモデルに書き戻す |
| `real_link.py` | 設計案どおりの `runFastest(...)` を作る（`command`）。実走の記録をモデルと予測に照らす（`check`） |
| `real_check.csv` | `real_link.py check` の履歴（予測との差の推移） |

## Capella で開く

1. Capella 7.1.1 を入れる（[ダウンロード](https://mbse-capella.org/download.html)、Windows は zip を展開するだけ。Java は同梱）
2. `capella.exe` を起動する
3. File → Import → General → Existing Projects into Workspace で、`mbse\capella\Mini4WDAI`（と `Mini4WDAI_LiPoFan`）を選ぶ。「Copy projects into workspace」はオフのまま
4. `Mini4WDAI.aird` を開くと図が並ぶ

- **2 つの案の違いを見る**：2 つの `.capella` を選び、右クリック → Compare With → Each Other。共通の要素は同じ ID なので、違う所だけが並ぶ
- **検査**：モデルの一番上の要素を右クリック → Validate Model。結果は Information ビュー。警告の多くは段階間の対応付けの細かさの指摘（ルール ID が TJ_ で始まるもの）

## シミュレーションで要求を判定する

1. Capella で Physical Architecture →「設計案とシミュレーション」→ 設計案を開き、重さ、電池、吸引力、速度の上限などを変えて保存する
2. Capella でプロジェクトを閉じ、リポジトリのフォルダで実行する（約 2 分）
   ```
   3dsim\MiniAI_PySim\.venv\Scripts\python mbse\capella\run_sim.py
   3dsim\MiniAI_PySim\.venv\Scripts\python mbse\capella\run_sim.py --model Mini4WDAI_LiPoFan
   ```
3. Capella で開き直すと、設計案にタイムと完走率、要求 R1〜R3 に判定が入っている

- 判定：R1 = 満充電で 5 周の合計が目標以下、R2 = 満充電で完走率が目標以上、R3 = 満充電と残り少ないの両方で R2 を満たす。目標値（7.0 秒、95%）は要求 R1、R2 の値として Capella で変えられる
- 各条件 120 回（`--runs` で変更）。合格ラインぎりぎりの案は、回数が少ないと判定がぶれる
- **反映されるのは、シミュレーションが知っている値だけ**：重さ、電池の電圧と内部抵抗、吸引力、制御の設定。充電器や固定方法などを変えても結果は変わらない

## 実車と照合する

```
3dsim\MiniAI_PySim\.venv\Scripts\python mbse\capella\real_link.py command
3dsim\MiniAI_PySim\.venv\Scripts\python mbse\capella\real_link.py check [走行の CSV ...]
```

- `command`：設計案（`--case`、`--model` で選ぶ）どおりに走らせる `runFastest(...)` を表示する。ファームウェアの書き込みは要らない
- `check`：走行の記録（既定は最新）について、①車が使った設定と設計案の値、②静止時の電池電圧と設計案の電池、③実走の 2 周分のタイムと、その走行の設定・電圧でのシミュレーション予測を比べる。予測との差が 5% を超えたら「← 大きい」と表示する

## モデルを変える

- 部品、機能、信号、設計案は `build_model.py` の表で変え、`python mbse/capella/build_model.py [モデル名]` で作り直す。キーが同じ要素は ID が変わらないので、図はそのまま使える
- Capella の画面で値を変えたモデルは、上書きしないように止まる（`--force` で上書き。画面で変えた値は表の値に戻る）
- 新しい案は `build_model.py` の `MODELS` に追加する（例：`lipofan()`）。新しいモデルの `.aird` は図なしで作られる。図は Capella の画面で作る（このリポジトリの図は、Capella の Java の仕組みを使った補助ツールで自動作成したもので、補助ツールはリポジトリに入っていない）

## CI

main へのプルリクエストで `.github/workflows/mbse.yml` が動く。

- コミットされたモデルが `build_model.py` の表と一致するか（`build_model.py --check`。一致しなければ失敗）
- 要求 R1〜R3 の判定（各条件 40 回、ジョブの Summary に表示。失敗にはしない）
- プルリクエストで追加された走行記録の照合（ずれは警告）

Capella 本体での検査は CI では行わない（Capella が大きいため）。PC で行う。
