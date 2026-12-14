"""Build the video version of the MBSE guide from scenes.py: slides (PIL + matplotlib), narration (Windows speech,
Japanese voice), captions, and one MP4 per video (ffmpeg from imageio-ffmpeg), plus all of them joined.
Usage (from mbse/education/video, with the simulator venv):  python make_video.py [video id prefix ...]
env: VOICE (default "Microsoft Haruka Desktop"), RATE (-10..10, default 1), ONLY_SLIDES=1 (PNG only, no audio/video).
Output: out/*.mp4 (not in git); build/ holds slides, figures and the narration cache."""
import hashlib, json, math, os, re, subprocess, sys, wave
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from scenes import VIDEOS

BUILD, OUT = os.path.join(HERE, "build"), os.path.join(HERE, "out")
W, H = 1920, 1080
HEAD, CAP = 140, 190                       # title band and caption band heights
FONT_R = r"C:\Windows\Fonts\BIZ-UDGothicR.ttc"
FONT_B = r"C:\Windows\Fonts\BIZ-UDGothicB.ttc"
VOICE = os.environ.get("VOICE", "Microsoft Haruka Desktop")
RATE = int(os.environ.get("RATE", "1"))
GAP, SLIDE_GAP, LEAD = 0.35, 0.7, 0.6      # silence after a sentence, extra after a slide, before the first sentence
# colors: text inks + the validated reference categorical palette (light mode), slots in fixed order
INK, INK2, RULE, BG, PANEL = "#191919", "#666666", "#d9d9d9", "#ffffff", "#f3f5f8"
ACC = "#1d5fae"                            # emphasis in slide text (bold, dark blue)
S1, S2, S3, S4 = "#257de0", "#f47230", "#00b894", "#f2a600"

FONT_FIG = r"C:\Windows\Fonts\meiryo.ttc"
font_manager.fontManager.addfont(FONT_FIG)
plt.rcParams.update({"font.family": font_manager.FontProperties(fname=FONT_FIG).get_name(), "font.size": 20,
                     "axes.edgecolor": RULE, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.spines.top": False, "axes.spines.right": False, "text.color": INK})


def F(size, bold=False):
    return _font(size, bold)


from functools import lru_cache


@lru_cache(None)
def _font(size, bold):
    return ImageFont.truetype(FONT_B if bold else FONT_R, size, index=1)     # index 1: BIZ UDPGothic (proportional)


# ---------------------------------------------------------------- text layout (Japanese: wrap by character)
def runs(text, bold_color=ACC):
    """'a **b** c' -> [(char, bold)]"""
    out, bold = [], False
    for i, part in enumerate(text.split("**")):
        out += [(ch, i % 2 == 1) for ch in part]
    return out


NO_START = set("、。，．）」』】・ー％%）:：")


def _ascii(ch):
    return ch.isascii() and not ch.isspace()


def wrap(chars, size, width):
    lines, cur, w = [], [], 0
    for ch, b in chars:
        cw = F(size, b).getlength(ch)
        if cur and w + cw > width and ch not in NO_START:
            k = len(cur)
            if _ascii(ch):
                while k > 0 and _ascii(cur[k - 1][0]):
                    k -= 1
                if k == 0:
                    k = len(cur)
            lines.append(cur[:k]); cur = cur[k:]
            w = sum(F(size, bb).getlength(c) for c, bb in cur)
        cur.append((ch, b)); w += cw
    if cur:
        lines.append(cur)
    return lines


def draw_lines(d, lines, x, y, size, color=INK, bold_color=ACC, gap=1.45, center_w=None):
    for ln in lines:
        lx = x
        if center_w:
            lx = x + (center_w - sum(F(size, b).getlength(c) for c, b in ln)) / 2
        for ch, b in ln:
            d.text((lx, y), ch, font=F(size, b), fill=bold_color if b else color)
            lx += F(size, b).getlength(ch)
        y += size * gap
    return y


# ---------------------------------------------------------------- figures
def fig_save(fig, name):
    p = os.path.join(BUILD, "fig_" + name + ".png")
    fig.savefig(p, dpi=100, facecolor=BG)
    plt.close(fig)
    return p


def bar_labels(ax, bars, fmt, inside=False):
    for b in bars:
        v = b.get_height()
        ax.annotate(fmt(v), (b.get_x() + b.get_width() / 2, v), xytext=(0, 6), textcoords="offset points",
                    ha="center", va="bottom", fontsize=20, color=INK)


def hbar_labels(ax, bars, fmt):
    for b in bars:
        v = b.get_width()
        ax.annotate(fmt(v), (v, b.get_y() + b.get_height() / 2), xytext=(8, 0), textcoords="offset points",
                    ha="left", va="center", fontsize=20, color=INK)


def figure(name):
    fig = plt.figure(figsize=(17.4, 7.0))
    if name == "u1_formats":
        ax = fig.add_subplot(111)
        x = ["3周のタイムアタック", "5分・コースアウトで10秒失って再スタート", "10分・1回コースアウトしたら終了"]
        bars = ax.bar(x, [29.0, 5.5, 1.2], color=S1, width=0.5)
        bar_labels(ax, bars, lambda v: "%.1f 通り" % v)
        ax.set_ylabel("優勝を分け合う組み合わせの実質の数")
        ax.set_ylim(0, 34); ax.grid(axis="y", color="#eeeeee"); ax.set_axisbelow(True)
        ax.text(0.99, 0.95, "72通りの組み合わせ × 300レース", transform=ax.transAxes, ha="right", color=INK2)
    elif name == "u1_scoring":
        ax = fig.add_subplot(111)
        meth = ["順位で点", "タイム合計\n（コースアウトは30秒）", "タイム合計\n＋予測とのずれ"]
        team = [("モデル＋実測", [52, 50, 74], S1), ("モデルのみ", [9, 14, 12], S2),
                ("経験だけ", [8, 13, 5], S3), ("勘", [32, 24, 9], S4)]
        xs = np.arange(3); wd = 0.19
        for i, (t, v, c) in enumerate(team):
            bars = ax.bar(xs + (i - 1.5) * (wd + 0.01), v, wd, color=c, label=t)
            if t in ("モデル＋実測", "勘"):
                bar_labels(ax, bars, lambda v: "%d%%" % v)
        ax.set_xticks(xs); ax.set_xticklabels(meth)
        ax.set_ylabel("優勝した割合（%）"); ax.set_ylim(0, 85)
        ax.legend(frameon=False, ncol=4, loc="upper left"); ax.grid(axis="y", color="#eeeeee"); ax.set_axisbelow(True)
    elif name == "u3_band":
        ax = fig.add_subplot(111)
        rows = ["わかっていないこと全部", "電池の電圧だけ", "重心だけ"]
        ser = [("一定の出力", [0.19, 0.15, 0.12], S1), ("速度を測る", [0.09, 0.06, 0.05], S2),
               ("モデルを使う", [0.09, 0.06, 0.05], S3)]
        ys = np.arange(3)[::-1]; hh = 0.25
        for i, (t, v, c) in enumerate(ser):
            bars = ax.barh(ys + (1 - i) * (hh + 0.02), v, hh, color=c, label=t)
            hbar_labels(ax, bars, lambda v: "%.2f 秒" % v)
        ax.set_yticks(ys); ax.set_yticklabels(rows)
        ax.set_xlabel("2〜3周目の合計タイムの、9割が入る範囲の幅（秒）　48台、電池の電圧は同じ"); ax.set_xlim(0, 0.23)
        ax.legend(frameon=False, ncol=3, loc="lower right", bbox_to_anchor=(1.0, 1.0))
        ax.grid(axis="x", color="#eeeeee"); ax.set_axisbelow(True)
    elif name == "u3_robust":
        lv = [("ノイズなし", S1), ("実機に合わせたノイズ", S2), ("大きすぎるノイズ（2倍）", S3)]
        data = [("モデルを使う制御（つまみ：速度上限の倍率）", [(91, 2.58), (94, 2.63), (100, 2.91)]),
                ("一定の出力の制御（つまみ：出力）", [(82, 2.58), (96, 2.71), (95, 2.91)])]
        for k, (ttl, vals) in enumerate(data):
            ax = fig.add_subplot(1, 2, k + 1)
            for i, ((nm, c), (fin, t)) in enumerate(zip(lv, vals)):
                b = ax.bar(i, fin, 0.6, color=c, label=nm)
                ax.annotate("%d%%\n%.2f 秒" % (fin, t), (i, fin), xytext=(0, 6), textcoords="offset points",
                            ha="center", va="bottom", fontsize=20)
            ax.set_xticks([]); ax.set_ylim(0, 125); ax.set_yticks([0, 25, 50, 75, 100])
            ax.set_title(ttl, fontsize=21, color=INK, pad=12)
            ax.grid(axis="y", color="#eeeeee"); ax.set_axisbelow(True)
            if k == 0:
                ax.set_ylabel("本番の代わり（80台）での完走率（%）")
        fig.legend([plt.Rectangle((0, 0), 1, 1, color=c) for _, c in lv], [n for n, _ in lv], frameon=False,
                   ncol=3, loc="lower center")
        fig.subplots_adjust(bottom=0.12, wspace=0.18)
        return fig_save(fig, name)
    elif name == "u4_runs":
        ax = fig.add_subplot(111)
        R = [("19:53", 2.96, (2.80, 2.91), (2.77, 2.97)), ("20:09", 2.84, (2.73, 2.82), (2.71, 2.84)),
             ("20:14", 2.73, (2.69, 2.79), (2.65, 2.81)), ("20:19", 2.68, (2.64, 3.81), (2.61, 3.83)),
             ("20:24", 2.69, (2.62, 2.74), (2.59, 2.76)), ("20:31", 2.67, (2.65, 2.74), (2.62, 2.78)),
             ("21:30", 2.77, (2.72, 2.80), (2.69, 2.82)), ("21:36", 2.71, (2.69, 2.79), (2.66, 2.81)),
             ("21:41", 2.66, (2.66, 2.75), (2.63, 2.78))]
        for i, (nm, act, a, b) in enumerate(R):
            y = len(R) - 1 - i
            ax.plot([b[0], min(b[1], 3.05)], [y, y], color=S1, alpha=0.35, lw=16, solid_capstyle="butt",
                    label="＋測り方の誤差" if i == 0 else None)
            ax.plot([a[0], min(a[1], 3.05)], [y, y], color=S1, lw=5, solid_capstyle="butt",
                    label="シミュレーションのばらつきだけ" if i == 0 else None)
            if b[1] > 3.05:
                ax.annotate("→ 3.8", (3.05, y), xytext=(4, 0), textcoords="offset points", va="center", color=INK2, fontsize=17)
            inside = a[0] <= act <= a[1]
            ax.plot(act, y, "o", ms=13, color=INK, mec="white", mew=2, label="実測" if i == 0 else None, zorder=5)
            if not inside:
                ax.annotate("幅の外", (act, y), xytext=(14, 0), textcoords="offset points", va="center", fontsize=18, color=INK)
        ax.set_yticks(range(len(R))); ax.set_yticklabels(["12/4 " + r[0] for r in R][::-1], fontsize=17)
        ax.set_xlim(2.55, 3.15); ax.set_xlabel("坂の登り口から登り口まで（2周）のタイムの中央値（秒）")
        ax.legend(frameon=False, ncol=3, loc="lower right", bbox_to_anchor=(1.0, 1.0))
        ax.grid(axis="x", color="#eeeeee"); ax.set_axisbelow(True)
        ax.text(0.99, 0.03, "幅に入った回数\nばらつきだけ 7/9\n＋測り方の誤差 9/9", transform=ax.transAxes, ha="right", va="bottom", fontsize=20,
                bbox=dict(boxstyle="round,pad=0.4", fc="white", ec=RULE))
        fig.subplots_adjust(left=0.1, bottom=0.13, top=0.88)
        return fig_save(fig, name)
    elif name == "u5_completion":
        ax = fig.add_subplot(111)
        x = ["丸暗記した制御", "位置を見つける制御", "坂の速度を学習する制御"]
        v = [35, 255, 277]
        bars = ax.bar(x, v, 0.5, color=S1)
        bar_labels(ax, bars, lambda v: "%d / 280" % v)
        ax.set_ylim(0, 320); ax.set_ylabel("完走した回数（280回中）")
        ax.text(0.01, 0.95, "スタート条件 28通り（位置7 × レーン2 × 向き2） × 車10台", transform=ax.transAxes, color=INK2)
        ax.grid(axis="y", color="#eeeeee"); ax.set_axisbelow(True)
    elif name == "u6_bars":
        ax = fig.add_subplot(111)
        D = [("電池の残量低下", 30), ("モーターの劣化", 30), ("重量増 +15 g", 22), ("タイヤのグリップ低下", 20),
             ("ローラーの摩擦増", 17), ("正常", 17), ("駆動系の摩擦増", 16), ("重心が高い +4 mm", 9)]
        ys = np.arange(len(D))[::-1]
        bars = ax.barh(ys, [d[1] for d in D], 0.6, color=S1)
        hbar_labels(ax, bars, lambda v: "%d / 30" % v)
        ax.axvline(30 / 8, color=INK2, ls="--", lw=1.5)
        ax.text(30 / 8 + 0.3, len(D) - 0.45, "でたらめに答えたとき（12%）", color=INK2, fontsize=18)
        ax.set_ylim(-0.6, len(D) - 0.1)
        ax.set_yticks(ys); ax.set_yticklabels([d[0] for d in D]); ax.set_xlim(0, 34)
        ax.set_xlabel("当てた回数（各30回）"); ax.grid(axis="x", color="#eeeeee"); ax.set_axisbelow(True)
        fig.subplots_adjust(left=0.2)
        return fig_save(fig, name)
    elif name == "u7_counts":
        ax = fig.add_subplot(111)
        D = [("重心が 8 mm 高い", 21, "20/21 を当てた"), ("コースの組み替え\n（坂の前に直線）", 10, "すべて坂から橋の上"),
             ("グリップが半分", 4, "2/4 を当てた"), ("ローラーの摩擦が2倍", 3, "1/3 を当てた"), ("変化なし", 1, "偶然と区別できない")]
        ys = np.arange(len(D))[::-1]
        bars = ax.barh(ys, [d[1] for d in D], 0.6, color=S1)
        for b, d in zip(bars, D):
            ax.annotate("%d / 40　%s" % (d[1], d[2]), (b.get_width(), b.get_y() + b.get_height() / 2), xytext=(8, 0),
                        textcoords="offset points", va="center", fontsize=20)
        ax.set_yticks(ys); ax.set_yticklabels([d[0] for d in D]); ax.set_xlim(0, 40)
        ax.set_xlabel("本番でコースアウトした回数（各40回）。開発の試験では 0/10"); ax.grid(axis="x", color="#eeeeee"); ax.set_axisbelow(True)
        fig.subplots_adjust(left=0.2)
        return fig_save(fig, name)
    elif name in ("course_limits", "u5_ovals"):
        return course_figure(fig, name)
    else:
        raise KeyError(name)
    fig.tight_layout()
    return fig_save(fig, name)


def course_path(spec, S=1.0, R=1.25):
    """centerline points per piece; R pieces turn 45 deg right (clockwise)"""
    x, y, h = 0.0, 0.0, 0.0
    pieces = []
    for p in spec.split(","):
        pts = [(x, y)]
        if p == "R":
            cx, cy = x + R * math.sin(h), y - R * math.cos(h)
            a0 = h + math.pi / 2
            for k in range(1, 11):
                a = a0 - (math.pi / 4) * k / 10
                pts.append((cx + R * math.cos(a), cy + R * math.sin(a)))
            h -= math.pi / 4
        else:
            pts.append((x + S * math.cos(h), y + S * math.sin(h)))
        x, y = pts[-1]
        pieces.append((p, pts))
    return pieces


def draw_course(ax, spec, title):
    pieces = course_path(spec)
    for p, pts in pieces:
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color="#c9ced6", lw=34, solid_capstyle="butt", zorder=1)
    for p, pts in pieces:
        xs, ys = zip(*pts)
        if p == "LC_UP":
            ax.plot(xs, ys, color=S2, lw=34, solid_capstyle="butt", zorder=2)
        elif p == "LC_DOWN":
            ax.plot(xs, ys, color="#f8b38f", lw=34, solid_capstyle="butt", zorder=2)
    # direction arrow on the first straight after the ramp
    (x0, y0), (x1, y1) = pieces[0][1][0], pieces[0][1][-1]
    ax.annotate("", xy=(x0 + 0.75 * (x1 - x0), y0 + 0.75 * (y1 - y0)), xytext=(x0 + 0.25 * (x1 - x0), y0 + 0.25 * (y1 - y0)),
                arrowprops=dict(arrowstyle="-|>", color=INK, lw=2.5, mutation_scale=28), zorder=4)
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=24, color=INK, pad=14)
    return pieces


def mid(pts):
    return pts[len(pts) // 2]


def course_figure(fig, name):
    USUAL = "LC_UP,LC_DOWN,R,R,R,R,S,S,R,R,R,R"
    LAY_A = "LC_UP,LC_DOWN,S,R,R,R,R,S,S,S,S,R,R,R,R,S"
    lab = dict(fontsize=19, color=INK, ha="center", va="center",
               bbox=dict(boxstyle="round,pad=0.35", fc="white", ec=RULE))
    if name == "course_limits":
        ax = fig.add_subplot(111)
        pc = draw_course(ax, USUAL, "")
        x, y = pc[0][1][0]
        ax.annotate("① 坂の登り口　V_RAMP", (x, y), xytext=(x - 0.2, y + 0.9), arrowprops=dict(arrowstyle="-", color=INK2), **lab)
        x, y = pc[1][1][-1]
        ax.annotate("③ 地面の交差　V_X", (x, y), xytext=(x + 0.6, y + 0.9), arrowprops=dict(arrowstyle="-", color=INK2), **lab)
        x, y = mid(pc[4][1])
        ax.text(x + 1.9, y, "② 外側レーンのカーブ　V_OUT\n④ 内側レーンのカーブ　V_IN\n（周ごとにレーンが入れ替わる）", **lab)
        x, y = mid(pc[6][1])
        ax.text(x, y - 0.75, "直線：上限なし（次の上限に間に合うように減速）", **lab)
        ax.set_xlim(-2.2, 5.6); ax.margins(0.05)
        ax.text(0.0, 0.97, "■", transform=ax.transAxes, color=S2, fontsize=22)
        ax.text(0.025, 0.97, "坂（レーンチェンジ）", transform=ax.transAxes, color=INK, fontsize=20)
    else:
        ax = fig.add_subplot(1, 2, 1)
        draw_course(ax, USUAL, "いつものコース")
        ax.text(0.5, -0.08, "固定値の戦略：完走 73/80\n優勝 40%（事前に調べた固定値）", transform=ax.transAxes, ha="center", va="top", fontsize=20)
        ax2 = fig.add_subplot(1, 2, 2)
        pc = draw_course(ax2, LAY_A, "当日発表のコース（例：長円A）")
        x, y = mid(pc[-1][1])
        ax2.annotate("坂の手前に直線\n→ 全速で坂に入る", (x, y), xytext=(x + 0.6, y - 1.1), arrowprops=dict(arrowstyle="-", color=INK2), **lab)
        ax2.text(0.5, -0.08, "固定値の戦略：完走 3/80\n優勝 47%（学習する強気の戦略、長円A・B）", transform=ax2.transAxes, ha="center", va="top", fontsize=20)
        fig.subplots_adjust(bottom=0.2, top=0.9, wspace=0.1)
        return fig_save(fig, name)
    fig.tight_layout()
    return fig_save(fig, name)


# ---------------------------------------------------------------- slides
def base(title, unit, page):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    if title:
        d.rectangle([0, 0, W, HEAD], fill=PANEL)
        d.rectangle([0, 0, 14, HEAD], fill=S1)
        d.text((70, HEAD / 2), title, font=F(56, True), fill=INK, anchor="lm")
        d.text((W - 60, HEAD / 2), "%s　%s" % (unit, page), font=F(28), fill=INK2, anchor="rm")
    return im, d


def caption(im, text):
    if not text:
        return im
    im = im.copy()
    ov = Image.new("RGBA", (W, CAP), (25, 30, 38, 235))
    im.paste(ov, (0, H - CAP), ov)
    d = ImageDraw.Draw(im)
    size = 40
    lines = wrap(runs(text), size, W - 200)
    while len(lines) > 3:
        size -= 3
        lines = wrap(runs(text), size, W - 200)
    y = H - CAP + (CAP - len(lines) * size * 1.35) / 2
    draw_lines(d, lines, 100, y, size, color="white", bold_color="white", gap=1.35, center_w=W - 200)
    return im


def render(sl, unit, page, step):
    k = sl["kind"]
    if k == "title":
        im, d = base(None, unit, page)
        d.rectangle([0, 0, W, H - CAP], fill=PANEL)
        d.rectangle([160, 330, 175, 610], fill=S1)
        d.text((220, 400), sl["title"], font=F(84, True), fill=INK, anchor="lm")
        d.text((222, 530), sl.get("sub", ""), font=F(40), fill=INK2, anchor="lm")
        return im
    im, d = base(sl["title"], unit, page)
    top, bottom = HEAD + 50, H - CAP - 30
    if k == "bullets":
        items = sl["items"][:step]
        size = 46
        while True:
            blocks = [wrap(runs(t), size, W - 260) for t in sl["items"]]
            total = sum(len(b) * size * 1.45 + size * 0.75 for b in blocks)
            if total <= bottom - top or size <= 30:
                break
            size -= 2
        y = top + max(0, (bottom - top - total) / 2) * 0.4
        for i, b in enumerate(blocks):
            if i >= step:
                break
            sub = sl["items"][i].startswith("　") or sl["items"][i].startswith("→")
            x = 200 if sub else 150
            if not sub:
                d.ellipse([x - 40, y + size * 0.35, x - 22, y + size * 0.35 + 18], fill=S1)
            y = draw_lines(d, b, x, y, size, color=INK2 if sub else INK) + size * 0.75
    elif k == "table":
        cols, rows, wts = sl["cols"], sl["rows"], sl["widths"]
        x0, x1 = 120, W - 120
        cw = [(x1 - x0) * w / sum(wts) for w in wts]
        size = 38
        while True:
            hs = []
            for r in [cols] + rows:
                hs.append(max(len(wrap(runs(c), size, cw[j] - 40)) for j, c in enumerate(r)) * size * 1.35 + size * 0.9)
            note_h = (len(wrap(runs(sl["note"]), 30, x1 - x0)) * 30 * 1.4 + 30) if sl.get("note") else 0
            if sum(hs) + note_h <= bottom - top or size <= 26:
                break
            size -= 2
        y = top
        for i, r in enumerate([cols] + rows):
            if i > step and i > 0:
                break
            h = hs[i]
            if i == 0:
                d.rectangle([x0, y, x1, y + h], fill=PANEL)
            x = x0
            for j, c in enumerate(r):
                lines = wrap(runs(c if i else "**" + c + "**"), size, cw[j] - 40)
                draw_lines(d, lines, x + 20, y + size * 0.45, size, bold_color=INK if i == 0 else ACC, gap=1.35)
                x += cw[j]
            y += h
            d.line([x0, y, x1, y], fill=RULE, width=2)
        if sl.get("note"):
            yy = top + sum(hs) + 24
            draw_lines(d, wrap(runs(sl["note"]), 30, x1 - x0), x0, yy, 30, color=INK2)
    elif k == "figure":
        p = figure(sl["fig"])
        fi = Image.open(p)
        fi.thumbnail((W - 120, bottom - HEAD - 20))
        im.paste(fi, ((W - fi.width) // 2, HEAD + 15 + (bottom - HEAD - 20 - fi.height) // 2))
    elif k == "stats":
        n = len(sl["stats"])
        bw = (W - 240 - 60 * (n - 1)) / n
        for i, (big, small) in enumerate(sl["stats"]):
            x = 120 + i * (bw + 60)
            d.rounded_rectangle([x, top + 20, x + bw, top + 330], 24, fill=PANEL)
            d.text((x + bw / 2, top + 150), big, font=F(96, True), fill=ACC, anchor="mm")
            d.text((x + bw / 2, top + 265), small, font=F(34), fill=INK2, anchor="mm")
            if i < n - 1:
                d.text((x + bw + 30, top + 175), "→", font=F(50, True), fill=INK2, anchor="mm")
        if sl.get("note"):
            draw_lines(d, wrap(runs(sl["note"]), 36, W - 300), 150, top + 400, 36, color=INK)
    elif k == "flow":
        boxes = ["要求を決める", "モデルを作る", "設計する", "予測の幅を出す", "実走で照合する"]
        bw, bh, gap = 290, 130, 62
        x0 = (W - (5 * bw + 4 * gap)) / 2
        yb = top + 110
        for i, t in enumerate(boxes):
            x = x0 + i * (bw + gap)
            d.rounded_rectangle([x, yb, x + bw, yb + bh], 20, fill=PANEL, outline=S1, width=4)
            d.text((x + bw / 2, yb + bh / 2), t, font=F(36, True), fill=INK, anchor="mm")
            if i < 4:
                ax_ = x + bw + 8
                d.line([ax_, yb + bh / 2, ax_ + gap - 20, yb + bh / 2], fill=INK2, width=5)
                d.polygon([(ax_ + gap - 16, yb + bh / 2), (ax_ + gap - 34, yb + bh / 2 - 12), (ax_ + gap - 34, yb + bh / 2 + 12)], fill=INK2)
        xl, xr, yr = x0 + bw / 2, x0 + 4 * (bw + gap) + bw / 2, yb + bh + 170
        d.line([xr, yb + bh, xr, yr], fill=S2, width=5)
        d.line([xr, yr, xl, yr], fill=S2, width=5)
        d.line([xl, yr, xl, yb + bh + 12], fill=S2, width=5)
        d.polygon([(xl, yb + bh + 6), (xl - 13, yb + bh + 28), (xl + 13, yb + bh + 28)], fill=S2)
        d.rounded_rectangle([W / 2 - 430, yr - 46, W / 2 + 430, yr + 46], 20, fill="white", outline=S2, width=4)
        d.text((W / 2, yr), "説明する（ずれ・不具合・事故の原因）", font=F(38, True), fill=INK, anchor="mm")
    return im


# ---------------------------------------------------------------- narration
# words the voice misreads (checked with its phoneme output); captions keep the kanji, the voice gets these
READ = [("実走", "じっそう"), ("実機", "じっき"), ("測れる", "はかれる"), ("当たり外れ", "当たりはずれ"),
        ("跳ね返され", "はね返され"), ("回中", "回のうち"), ("跳ね方", "はねかた"), ("落ち方", "落ちかた"),
        ("走らせ方", "走らせかた"), ("測り方", "はかりかた"), ("区切り方", "区切りかた"), ("効き方", "効きかた"),
        ("比べ方", "比べかた"), ("選び方", "選びかた"), ("教員の方", "教員のかた")]


def spoken(text):
    for k, v in READ:
        text = text.replace(k, v)
    return text


def tts(sentences):
    sentences = [spoken(t) for t in sentences]
    """sentences -> wav paths (cached by text + voice + rate)"""
    todo, paths = [], []
    os.makedirs(os.path.join(BUILD, "tts"), exist_ok=True)
    for s in sentences:
        h = hashlib.sha1(("%s|%d|%s" % (VOICE, RATE, s)).encode("utf-8")).hexdigest()[:16]
        p = os.path.join(BUILD, "tts", h + ".wav")
        paths.append(p)
        if not os.path.exists(p):
            todo.append({"text": s, "path": p})
    if todo:
        job = os.path.join(BUILD, "tts_job.json")
        json.dump(todo, open(job, "w", encoding="utf-8"), ensure_ascii=False)
        ps = (
            "Add-Type -AssemblyName System.Speech;"
            "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer;"
            "$s.SelectVoice('%s'); $s.Rate = %d;"
            "$fmt = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(24000, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono);"
            "$items = Get-Content -Raw -Encoding UTF8 '%s' | ConvertFrom-Json;"
            "foreach ($it in $items) { $s.SetOutputToWaveFile($it.path, $fmt); $s.Speak($it.text); $s.SetOutputToNull() }"
        ) % (VOICE, RATE, job)
        subprocess.run(["powershell", "-NoProfile", "-Command", ps], check=True)
    return paths


def wav_len(p):
    with wave.open(p) as w:
        return w.getnframes() / w.getframerate()


# ---------------------------------------------------------------- assemble
def build(v):
    vid = v["id"]
    d = os.path.join(BUILD, vid)
    os.makedirs(d, exist_ok=True)
    frames, sents = [], []          # (png, sentence index or None, silence after)
    n = len(v["slides"])
    for si, sl in enumerate(v["slides"]):
        page = "%d/%d" % (si + 1, n)
        cache = {}
        for k, item in enumerate(sl["say"]):
            text, step = (item if isinstance(item, tuple) else (item, 99))
            if step not in cache:
                cache[step] = render(sl, v["unit"], page, step)
            png = os.path.join(d, "s%02d_%02d.png" % (si, k))
            caption(cache[step], text).save(png)
            frames.append((png, len(sents), GAP + (SLIDE_GAP if k == len(sl["say"]) - 1 else 0)))
            sents.append(text)
    if os.environ.get("ONLY_SLIDES"):
        print(vid, len(frames), "frames"); return None
    wavs = tts(sents)
    # one audio track: lead silence, then each sentence + its gap
    rate = 24000
    audio = [np.zeros(int(LEAD * rate), np.int16)]
    durs = []
    for (png, i, gap) in frames:
        with wave.open(wavs[i]) as w:
            assert w.getframerate() == rate and w.getsampwidth() == 2
            a = np.frombuffer(w.readframes(w.getnframes()), np.int16)
        audio += [a, np.zeros(int(gap * rate), np.int16)]
        durs.append(len(a) / rate + int(gap * rate) / rate)
    durs[0] += LEAD
    wav_out = os.path.join(d, "audio.wav")
    with wave.open(wav_out, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(np.concatenate(audio).tobytes())
    lst = os.path.join(d, "frames.txt")
    with open(lst, "w", encoding="utf-8") as f:
        for (png, _, _), du in zip(frames, durs):
            f.write("file '%s'\nduration %.3f\n" % (png.replace("\\", "/"), du))
        f.write("file '%s'\n" % frames[-1][0].replace("\\", "/"))
    os.makedirs(OUT, exist_ok=True)
    mp4 = os.path.join(OUT, "%s.mp4" % vid)
    import imageio_ffmpeg
    ff = imageio_ffmpeg.get_ffmpeg_exe()
    subprocess.run([ff, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-i", wav_out,
                    "-vf", "fps=30,format=yuv420p", "-c:v", "libx264", "-tune", "stillimage", "-crf", "20",
                    "-c:a", "aac", "-b:a", "128k", "-shortest", "-movflags", "+faststart", mp4], check=True)
    total = sum(durs)
    print("%s  %d slides  %d sentences  %d:%02d  %s" % (vid, n, len(sents), total // 60, total % 60, mp4), flush=True)
    return mp4


def join(mp4s):
    import imageio_ffmpeg
    lst = os.path.join(BUILD, "all.txt")
    with open(lst, "w", encoding="utf-8") as f:
        for p in mp4s:
            f.write("file '%s'\n" % p.replace("\\", "/"))
    out = os.path.join(OUT, "mbse_education_all.mp4")
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "concat", "-safe", "0",
                    "-i", lst, "-c", "copy", "-movflags", "+faststart", out], check=True)
    print("all:", out)


if __name__ == "__main__":
    os.makedirs(BUILD, exist_ok=True)
    want = sys.argv[1:]
    sel = [v for v in VIDEOS if not want or any(v["id"].startswith(w) for w in want)]
    mp4s = [build(v) for v in sel]
    if not want and all(mp4s):
        join(mp4s)
