"""Capella の .aird の図を並べ直す。

- 箱の位置: 下の LAYOUT 表（図ごとに 列, 行 で指定）。入れ子の外箱は中の箱を囲む大きさにする
- ポート: 相手のいる側の辺に寄せ、相手の並び順に並べる
- 線: 直角に折れる経路（Capella の Rectilinear / manhattan）。箱を通らず、ほかの線と重ならない経路を選ぶ
- モデル本体 (.capella) には触れず、.aird の座標だけを書き換える

使い方: python relayout.py 入力.aird 出力.aird
"""
import sys
from collections import defaultdict

import capellambse
from lxml import etree

X = "{http://www.omg.org/XMI}"
TYPE, ID = X + "type", X + "id"
W, H = 170, 70            # 箱の大きさ
COL, ROW = 300, 175       # 列と行の間隔
X0, Y0 = 60, 70
PORT = 10
PAD, HEADER = 20, 30      # 外箱の余白と名前の分

# 図ごとの配置（列, 行）。名前は箱の表示名
LAYOUT = {
    "[SAB] 全体像": {
        "走らせる人（PC）": (0, 0), "ミニ四駆AI": (1.2, 0.5), "コース": (2.4, 0),
    },
    "[LAB] 制御の構成": {
        "走らせる人（PC）": (0, 0), "通信と記録": (1, 0),
        "計測": (1, 1), "上限の判断": (2, 1), "出力の制御": (3, 1), "駆動": (4, 1), "コース": (5, 1),
        "電源": (0, 2), "速度推定": (2, 2),
    },
    "[LDFB] 信号の流れ": {
        "設定と走行の指示を送る": (1, 0), "設定を受け取る": (2, 0), "走行を記録して送る": (4, 0), "走行記録を解析する": (5, 0),
        "車の回転を測る": (0, 1), "登り口を検出する": (1, 1), "場所ごとの上限を決める": (2, 1),
        "速度を推定する": (1, 2), "モーターの出力を計算する": (3, 2), "車を進める": (4, 2), "路面と壁で車を支える": (5, 2),
        "電力を供給する": (0, 3), "電池の電圧を測る": (1, 3),
    },
    "[PAB] 部品とソフトの配置": {
        "通信と記録ソフト": (1, 0), "計測ソフト": (0, 1), "走行制御ソフト": (1, 1), "走らせる人（PC）": (2.3, 0),
        "給電": (0, 2.6), "モーター駆動回路": (1, 2.6), "回転の発生": (2, 2.6), "ギアと車輪での推進": (3, 2.6), "コース": (4, 2.6),
    },
}


def kids(n, types=None):
    return [c for c in n if c.get(TYPE) in ("notation:Node", "notation:Shape")
            and (types is None or c.get("type") in types)]


def setb(n, **kv):
    b = n.find("layoutConstraint")
    if b is None:
        b = etree.SubElement(n, "layoutConstraint")
        b.set(TYPE, "notation:Bounds")
    for k, v in kv.items():
        b.set(k, str(int(round(v))))


class Router:
    """箱をよけて直角に折れる経路を選ぶ"""

    def __init__(self, rects, xs, ys):
        self.rects = rects            # 箱 -> (x0, y0, x1, y1)
        self.xs, self.ys = xs, ys     # 線を通してよい縦の通路 (x) と横の通路 (y)
        self.used = []                # 引いた線の線分

    def hits(self, seg, skip):
        (ax, ay), (bx, by) = seg
        x0, x1, y0, y1 = min(ax, bx), max(ax, bx), min(ay, by), max(ay, by)
        n = 0
        for b, (rx0, ry0, rx1, ry1) in self.rects.items():
            if b in skip:
                continue
            if x1 > rx0 - 6 and x0 < rx1 + 6 and y1 > ry0 - 6 and y0 < ry1 + 6:
                n += 1
        return n

    def clash(self, seg):
        """ほかの線と重なる (同じ向きで近い) 本数と、交わる本数"""
        (ax, ay), (bx, by) = seg
        over = cross = 0
        for (cx, cy), (dx, dy) in self.used:
            if ay == by and cy == dy:          # どちらも横
                if abs(ay - cy) < 8 and min(bx, ax) < max(cx, dx) and max(bx, ax) > min(cx, dx):
                    over += 1
            elif ax == bx and cx == dx:        # どちらも縦
                if abs(ax - cx) < 8 and min(ay, by) < max(cy, dy) and max(ay, by) > min(cy, dy):
                    over += 1
            else:
                h, v = (((ax, ay), (bx, by)), ((cx, cy), (dx, dy))) if ay == by else (((cx, cy), (dx, dy)), ((ax, ay), (bx, by)))
                hy, vx = h[0][1], v[0][0]
                if min(h[0][0], h[1][0]) < vx < max(h[0][0], h[1][0]) and min(v[0][1], v[1][1]) < hy < max(v[0][1], v[1][1]):
                    cross += 1
        return over, cross

    def candidates(self, s, ss, t, ts):
        (sx, sy), (tx, ty) = s, t
        out = []
        lanes = [0, -12, 12, -24, 24, -36, 36]
        xs = [x + d for x in self.xs for d in lanes]
        ys = [y + d for y in self.ys for d in lanes]
        sh, th = ss in "LR", ts in "LR"

        def ok_x(x):   # 横に出る/入る向きが合っているか
            return ((ss != "R" or x > sx) and (ss != "L" or x < sx) and (ts != "L" or x < tx) and (ts != "R" or x > tx))

        def ok_y(y):
            return ((ss != "B" or y > sy) and (ss != "T" or y < sy) and (ts != "T" or y < ty) and (ts != "B" or y > ty))

        if sh and th:
            if sy == ty and ok_x((sx + tx) / 2):
                out.append([s, t])
            for x in xs + [(sx + tx) / 2]:
                if ok_x(x):
                    out.append([s, (x, sy), (x, ty), t])
            for x1 in xs:
                for x2 in xs:
                    if (ss != "R" or x1 > sx) and (ss != "L" or x1 < sx) and (ts != "L" or x2 < tx) and (ts != "R" or x2 > tx):
                        for y in ys:
                            out.append([s, (x1, sy), (x1, y), (x2, y), (x2, ty), t])
        elif not sh and not th:
            if sx == tx and ok_y((sy + ty) / 2):
                out.append([s, t])
            for y in ys + [(sy + ty) / 2]:
                if ok_y(y):
                    out.append([s, (sx, y), (tx, y), t])
            for y1 in ys:
                for y2 in ys:
                    if (ss != "B" or y1 > sy) and (ss != "T" or y1 < sy) and (ts != "T" or y2 < ty) and (ts != "B" or y2 > ty):
                        for x in xs:
                            out.append([s, (sx, y1), (x, y1), (x, y2), (tx, y2), t])
        else:
            if sh and (ss != "R" or tx > sx) and (ss != "L" or tx < sx) and (ts != "T" or sy < ty) and (ts != "B" or sy > ty):
                out.append([s, (tx, sy), t])
            if th and (ss != "B" or ty > sy) and (ss != "T" or ty < sy) and (ts != "L" or sx < tx) and (ts != "R" or sx > tx):
                out.append([s, (sx, ty), t])
            if sh:
                for x in xs:
                    for y in ys:
                        if (ss != "R" or x > sx) and (ss != "L" or x < sx) and (ts != "T" or y < ty) and (ts != "B" or y > ty):
                            out.append([s, (x, sy), (x, y), (tx, y), t])
            else:
                for y in ys:
                    for x in xs:
                        if (ss != "B" or y > sy) and (ss != "T" or y < sy) and (ts != "L" or x < tx) and (ts != "R" or x > tx):
                            out.append([s, (sx, y), (x, y), (x, ty), t])
        return out

    def route(self, s, ss, t, ts, skip):
        best = None
        for pts in self.candidates(s, ss, t, ts):
            segs = [(a, b) for a, b in zip(pts, pts[1:]) if a != b]
            length = sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b in segs)
            hit = sum(self.hits(sg, skip) for sg in segs)
            over = cross = 0
            for sg in segs:
                o, c = self.clash(sg)
                over += o; cross += c
            score = length + 120 * (len(segs) - 1) + 5000 * hit + 3000 * over + 250 * cross
            if best is None or score < best[0]:
                best = (score, pts, segs)
        self.used += best[2]
        return best[1]


def layout_diagram(diag, dname, label, dedges):
    grid = LAYOUT[dname]
    tops = [c for c in kids(diag) if c.get("type") != "3012" and c.get("element")]
    inner = {t: [b for comp in kids(t) if comp.get("type", "").startswith("7")
                 for b in kids(comp) if b.get("type") != "3012" and b.get("element")] for t in tops}
    boxes = tops + [b for t in tops for b in inner[t]]
    parent = {b: t for t in tops for b in inner[t]}
    ports, owner = [], {}
    for b in boxes:
        for p in kids(b, {"3012"}):
            ports.append(p); owner[p] = b
    byid = {n.get(ID): n for n in boxes + ports}
    edges = [e for e in diag if e.get(TYPE) == "notation:Edge" and e.get("source") in byid and e.get("target") in byid]
    name = {b: label.get(b.get("element"), "") for b in boxes}

    # ---- 箱の位置
    hgt = defaultdict(lambda: H)

    def place():
        rect.clear()
        for b in boxes:
            if not inner.get(b):
                c, r = grid[name[b]]
                x, y = X0 + c * COL, Y0 + r * ROW
                rect[b] = (x, y, x + W, y + hgt[b])
        for t in tops:
            if inner[t]:
                x0 = min(rect[b][0] for b in inner[t]) - PAD
                y0 = min(rect[b][1] for b in inner[t]) - PAD - HEADER
                x1 = max(rect[b][2] for b in inner[t]) + PAD
                y1 = max(rect[b][3] for b in inner[t]) + PAD
                rect[t] = (x0, y0, x1, y1)
    rect = {}
    place()

    def box_of(n):
        return owner.get(n, n)

    def center(b):
        x0, y0, x1, y1 = rect[b]
        return (x0 + x1) / 2, (y0 + y1) / 2

    # ---- ポートの辺: 相手が横にずれていれば左右、真上・真下なら上下
    other = defaultdict(list)
    for e in edges:
        s, t = byid[e.get("source")], byid[e.get("target")]
        other[s].append(box_of(t)); other[t].append(box_of(s))
    side, key = {}, {}
    for p in ports:
        b = owner[p]
        bx0, by0, bx1, by1 = rect[b]
        cx, cy = center(b)
        if not other[p]:
            side[p], key[p] = "L", cy
            continue
        o = other[p][0]
        ox0, oy0, ox1, oy1 = rect[o]
        ocx, ocy = center(o)
        if parent.get(o) is b or parent.get(b) is o:      # 外箱と中の箱
            side[p], key[p] = ("L", ocy) if ocx < cx else ("R", ocy)
        elif ox0 >= bx1 - 1:
            side[p], key[p] = "R", ocy
        elif ox1 <= bx0 + 1:
            side[p], key[p] = "L", ocy
        else:
            side[p], key[p] = ("B", ocx) if ocy > cy else ("T", ocx)
    # ポートの多い辺は箱を伸ばす
    for b in boxes:
        if not inner.get(b):
            n = max(sum(1 for p in ports if owner[p] is b and side[p] == sd) for sd in "LR")
            hgt[b] = max(H, 22 * (n + 1))
    place()
    for b in boxes:
        x0, y0, x1, y1 = rect[b]
        if b in parent:
            px, py = rect[parent[b]][:2]
            setb(b, x=x0 - px, y=y0 - py - HEADER, width=x1 - x0, height=y1 - y0)
        else:
            setb(b, x=x0, y=y0, width=x1 - x0, height=y1 - y0)
    pabs = {}
    for b in boxes:
        x0, y0, x1, y1 = rect[b]
        w, h = x1 - x0, y1 - y0
        for sd in "LRTB":
            ps = sorted([p for p in ports if owner[p] is b and side[p] == sd], key=lambda p: key[p])
            for i, p in enumerate(ps):
                f = (i + 1) / (len(ps) + 1)
                if inner.get(b) and sd in "LR":          # 外箱のポートは下寄せ (中の線と重ねない)
                    f = 1 - (len(ps) - i) * 16 / h
                elif inner.get(b):
                    f = 0.6 + 0.35 * f
                elif b in parent and sd in "TB":         # 中の箱は名前が上にあるので右寄せ
                    f = 0.6 + 0.35 * f
                if sd in "LR":
                    rx, ry = (-PORT / 2 if sd == "L" else w - PORT / 2), round(h * f / 2) * 2 - PORT / 2
                else:
                    rx, ry = round(w * f / 2) * 2 - PORT / 2, (-PORT / 2 if sd == "T" else h - PORT / 2)
                setb(p, x=rx, y=ry, width=PORT, height=PORT)
                pabs[p] = (x0 + rx + PORT / 2, y0 + ry + PORT / 2)

    # ---- 通路: 箱の列と行のすき間
    def gaps(lo_hi):
        iv = sorted(lo_hi)
        g, cur_hi = [iv[0][0] - 40], iv[0][1]
        for lo, hi in iv[1:]:
            if lo > cur_hi + 30:
                g.append((cur_hi + lo) / 2)
            cur_hi = max(cur_hi, hi)
        return g + [cur_hi + 40]
    leaf = [b for b in boxes if not inner.get(b)]
    xs = gaps([(rect[b][0], rect[b][2]) for b in boxes])
    ys = gaps([(rect[b][1], rect[b][3]) for b in boxes])
    xs += [(rect[a][2] + rect[b][0]) / 2 for a in leaf for b in leaf
           if parent.get(a) is not None and parent.get(a) is parent.get(b) and rect[b][0] > rect[a][2]]
    ys += [(rect[a][3] + rect[b][1]) / 2 for a in leaf for b in leaf
           if parent.get(a) is not None and parent.get(a) is parent.get(b) and rect[b][1] > rect[a][3]]
    router = Router(rect, sorted(set(xs)), sorted(set(ys)))

    def skip(n):
        b = box_of(n)
        return {b, parent.get(b)}

    # 短い線から先に引く
    order = sorted(edges, key=lambda e: sum(abs(a - b) for a, b in zip(pabs[byid[e.get("source")]], pabs[byid[e.get("target")]])))
    for e in order:
        s, t = byid[e.get("source")], byid[e.get("target")]
        sp, tp = pabs[s], pabs[t]
        pts = router.route(sp, side[s], tp, side[t], skip(s) | skip(t))
        (sx, sy), (tx, ty) = sp, tp
        e.find("bendpoints").set("points", "$".join(
            "[%d, %d, %d, %d]" % (round(px - sx), round(py - sy), round(px - tx), round(py - ty)) for px, py in pts))
        for a in e.findall("sourceAnchor") + e.findall("targetAnchor"):
            e.remove(a)
        for st in e.findall("styles"):
            if st.get(TYPE) == "notation:ConnectorStyle":
                st.set("routing", "Rectilinear")
        de = dedges.get(e.get("element"))
        if de is not None:
            for st in de:
                if st.tag == "ownedStyle":
                    st.set("routingStyle", "manhattan")
    return len(boxes), len(ports), len(edges)


def main(src, dst):
    m = capellambse.MelodyModel(src)
    label = {}
    dnames = {}
    for d in m.diagrams:
        dnames[d.uuid] = d.name
        for e in d.render(None):
            if type(e).__name__ == "Box" and not e.port:
                label[e.uuid] = str(e.label) if e.label else ""
    tree = etree.parse(src)
    root = tree.getroot()
    dedges = {n.get("uid"): n for n in root.iter() if n.get(TYPE) == "diagram:DEdge"}
    rep = {n.get("repPath", "").lstrip("#"): n.get("name") for n in root.iter()
           if n.get(TYPE) == "viewpoint:DRepresentationDescriptor"}
    for d in [n for n in root.iter() if n.get(TYPE) == "notation:Diagram"]:
        dname = rep[d.get("element")]
        print(dname, "boxes/ports/edges:", layout_diagram(d, dname, label, dedges))
    body = etree.tostring(root, encoding="UTF-8").decode("utf-8")
    nl = "\r\n" if b"\r\n" in open(src, "rb").read(4096) else "\n"      # 元の改行に合わせる
    with open(dst, "w", encoding="utf-8", newline=nl) as fh:
        fh.write('<?xml version="1.0" encoding="UTF-8"?>\n' + body + "\n")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
