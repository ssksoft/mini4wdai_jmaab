# -*- coding: utf-8 -*-
"""analyze_run.py - runFastest の CSV（optimize_running.ino の記録）を短い要約にする

    python analyze_run.py <CSV> [<CSV> ...]            要約を表示
    python analyze_run.py <CSV> --append trials.csv    要約を trials.csv に 1 行追記（試行の記録）
    python analyze_run.py <CSV> --json                 要約を JSON 1 行で表示

必要なもの：Python 3.9 以上、numpy（3dsim/MiniAI_PySim/.venv の Python で動く）

要約の中身
  - 実際の記録間隔、欠けたサンプル数
  - 静止中の基板の傾き（重力の向き）
  - 各周の時間：走り出してからの向き（ジャイロ Z を積分）が 360° 回るごとに 1 周とみなす
    （スタート位置に関係なく使える。右回りは向きがマイナス、逆走はプラスに進む。どちらかは最後の向きで決める）
  - 登り口ブレーキ（モード 4）・手前ブレーキ（モード 3）の時刻と向き
  - 終わり方：planned（予定どおり時間で停止）／ courseout（大きな衝撃のあと転覆・停止）／
    stalled（全力の指示なのに 1.2 秒間ほとんど曲がらない＝止まっている）／ early_stop（予定より早く記録が終わった）
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

WAIT_S = 2.0           # optimize_running.ino の START_WAIT_S
MODE_NAMES = {1: "WAIT", 2: "RUN", 3: "EARLY", 4: "BRAKE", 5: "AFTER", 6: "STOP"}


def load(path):
    with open(path, encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    cols = ["time_s", "gx_dps", "gy_dps", "gz_dps", "ax_g", "ay_g", "az_g", "duty", "mode"]
    a = np.array([[float(r[c]) if r[c] not in ("", "NaN", "nan") else np.nan for c in cols] for r in rows])
    return a


def leveling(acc):
    n = np.linalg.norm(acc)
    u = acc / n
    v = np.cross(u, [0.0, 0.0, 1.0])
    s = np.linalg.norm(v)
    c = u[2]
    if s < 1e-6 or c < 0.5:
        return np.eye(3)
    V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + V + V @ V * ((1 - c) / s ** 2)


def analyze(path, run_s=None):
    raw = load(path)
    n_all = len(raw)
    missing = int(np.isnan(raw).any(axis=1).sum())
    d = raw[~np.isnan(raw).any(axis=1)]
    t, g, a, duty, mode = d[:, 0], d[:, 1:4], d[:, 4:7], d[:, 7], d[:, 8].astype(int)
    if run_s is None:                                   # ファイル名の _runXXs から読む
        base = os.path.basename(path)
        run_s = float(base.split("_run")[-1].split("s")[0]) if "_run" in base else None

    still = mode == 1
    gb = g[still].mean(axis=0) if still.any() else np.zeros(3)
    am = a[still].mean(axis=0) if still.any() else np.array([0, 0, 1.0])
    R = leveling(am)
    gl = (g - gb) @ R.T
    pitch, yaw = -gl[:, 1], gl[:, 2]

    running = (mode >= 2) & (mode <= 5)
    psi = np.zeros(len(t))
    for i in range(1, len(t)):
        psi[i] = psi[i - 1] + (yaw[i] * (t[i] - t[i - 1]) if running[i] else 0.0)

    # 周の時間：向きが 360° 回るごと（右回りは向きがマイナス、逆走＝左回りはプラスに進む）
    t_run0 = t[np.argmax(running)] if running.any() else None
    turn = -1.0 if psi[-1] <= 0 else 1.0
    laps, next_b, t_prev = [], 360.0, t_run0
    for i in np.where(running)[0]:
        if turn * psi[i] >= next_b:
            laps.append(round(float(t[i] - t_prev), 3))
            t_prev, next_b = t[i], next_b + 360.0

    # ブレーキの記録
    events = []
    for i in range(1, len(mode)):
        if mode[i] != mode[i - 1] and mode[i] in (3, 4):
            events.append({"t": round(float(t[i]), 3), "mode": MODE_NAMES[mode[i]], "heading": round(float(psi[i]))})

    # 終わり方
    dt = np.diff(t)
    shock = np.abs(a[:, 2] - 1.0) > 3.0                 # 3 g を超える上下の衝撃
    full = duty > 0.5
    end_reason, end_t = "planned", float(t[-1])
    # 動けなくなった：全力の指示なのに、1.2 秒間で向きが 15° も変わらない
    #   （このコースの直線は 0.5 秒もかからないので、走っていれば必ず曲がる）
    STUCK_WIN = 1.2
    stuck_t = None
    j = 0
    for i in range(len(t)):
        while t[i] - t[j] > STUCK_WIN:
            j += 1
        if t[i] - t[j] >= STUCK_WIN - 0.05 and running[j:i + 1].all() and full[j:i + 1].mean() > 0.9 \
                and abs(psi[i] - psi[j]) < 15.0:
            stuck_t = float(t[j]); break
    # 転覆：az < -0.55 g が 0.3 秒続いた
    inv_t = None
    k0 = None
    for i in range(len(t)):
        if running[i] and a[i, 2] < -0.55:
            k0 = i if k0 is None else k0
            if t[i] - t[k0] > 0.3:
                inv_t = float(t[k0]); break
        else:
            k0 = None
    cands = [x for x in (stuck_t, inv_t) if x is not None]
    if cands:
        end_t = min(cands)
        recent_shock = shock[(t > end_t - 1.5) & (t <= end_t + 0.2)].any()
        end_reason = "courseout" if (recent_shock or end_t == inv_t) else "stalled"
    elif run_s is not None and t[-1] < WAIT_S + run_s - 0.2:
        end_reason, end_t = "early_stop", float(t[-1])

    ramps = [e["t"] for e in events if e["mode"] == "BRAKE"]
    ok_laps = [x for x, tb in zip(laps, np.cumsum(laps) + (t_run0 or 0)) if tb <= end_t]
    res = {
        "file": os.path.basename(path),
        "run_s": run_s,
        "samples": n_all, "missing": missing,
        "dt_ms": round(float(np.median(dt)) * 1000, 2),
        "tilt_deg": {"roll": round(math.degrees(math.atan2(am[1], am[2])), 1),
                     "pitch": round(math.degrees(math.atan2(-am[0], math.hypot(am[1], am[2]))), 1)},
        "gyro_bias_dps": [round(float(x), 2) for x in gb],
        "end": end_reason, "end_t": round(end_t, 2),
        "laps_s": ok_laps,
        "best_lap_s": min(ok_laps[1:]) if len(ok_laps) > 1 else (ok_laps[0] if ok_laps else None),
        "heading_end_deg": round(float(psi[t <= end_t][-1])) if (t <= end_t).any() else 0,
        "brakes": events,
        # 登り口から次の登り口まで（2 周分）。区切りがはっきりしているので、速さの比較はこれが正確
        "two_laps_s": [round(b - a, 2) for a, b in zip(ramps, ramps[1:]) if b <= end_t],
        "max_shock_g": round(float(np.max(np.abs(a[:, 2] - 1.0))), 1),
    }
    return res


def text(r):
    lines = [f"{r['file']}  走行 {r['run_s']} s  記録 {r['samples']} 個（欠け {r['missing']}）  間隔 {r['dt_ms']} ms",
             f"  傾き roll {r['tilt_deg']['roll']}° pitch {r['tilt_deg']['pitch']}°",
             f"  終わり方: {r['end']}（{r['end_t']} s、向き {r['heading_end_deg']}°）  最大衝撃 {r['max_shock_g']} g",
             f"  周の時間 [s]: {r['laps_s']}  （1 周目は発進を含む。最速 {r['best_lap_s']}）",
             f"  登り口から次の登り口まで（2 周分）[s]: {r['two_laps_s']}  ← 速さの比較はこちら",
             "  ブレーキ: " + (", ".join(f"{e['t']}s {e['mode']} {e['heading']}°" for e in r["brakes"]) or "なし")]
    if r["params"]:
        lines.append(f"  設定: {r['params']}")
    return "\n".join(lines)


def params_text(csv_path):
    """runFastest が CSV の横に残した設定（_params.json）を 1 行にする。なければ空"""
    p = os.path.splitext(csv_path)[0] + "_params.json"
    if not os.path.exists(p):
        return ""
    with open(p, encoding="utf-8") as fh:
        s = json.load(fh)
    return (", ".join(f"{k}={v}" for k, v in s["changed"].items()) or "既定値") + f"（停止: {s['stop_reason']}）"


def rest_voltage(csv_path):
    """走り出す前（モード 1）の電池電圧の平均 [V]。記録がなければ None"""
    with open(csv_path, encoding="utf-8-sig") as fh:
        v = [float(x["vbat_V"]) for x in csv.DictReader(fh) if x.get("vbat_V") not in (None, "", "NaN") and float(x["mode"] or 0) == 1]
    return round(sum(v) / len(v), 2) if v else None


def append(path, r):
    new = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(["file", "run_s", "end", "end_t", "n_laps", "laps_s", "best_lap_s", "n_brake", "n_early",
                        "missing", "dt_ms", "roll_deg", "pitch_deg", "params", "note"])
        w.writerow([r["file"], r["run_s"], r["end"], r["end_t"], len(r["laps_s"]), " ".join(map(str, r["laps_s"])),
                    r["best_lap_s"], sum(e["mode"] == "BRAKE" for e in r["brakes"]),
                    sum(e["mode"] == "EARLY" for e in r["brakes"]), r["missing"], r["dt_ms"],
                    r["tilt_deg"]["roll"], r["tilt_deg"]["pitch"], r["params"], ""])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--run-s", type=float, default=None, help="走行時間（ファイル名から読めないとき）")
    ap.add_argument("--append", default=None, help="要約を追記する試行記録の CSV")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    for p in a.csv:
        r = analyze(p, a.run_s)
        r["params"] = params_text(p)
        r["rest_V"] = rest_voltage(p)
        if r["rest_V"]:                                 # 電池の残量で速さが変わるので、設定と一緒に残す
            r["params"] = (r["params"] + " " if r["params"] else "") + f"静止 {r['rest_V']} V"
        print(json.dumps(r, ensure_ascii=False) if a.json else text(r))
        if a.append:
            append(a.append, r)


if __name__ == "__main__":
    main()
