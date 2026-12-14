# -*- coding: utf-8 -*-
"""Visualise the links between requirements and design (from the built needs.json): for each strategy, a layered
diagram (rule -> system requirement -> design -> implementation) and a requirement x design matrix."""
import html
import json

TAGS = ("専用設計", "プラットフォーム", "ベースライン")
STATE = {"合格": ("#2e7d32", "#e8f5e9"), "不合格": ("#c62828", "#ffebee"), "要再評価": ("#b26a00", "#fff8e1"),
         "未評価": ("#616161", "#f5f5f5"), "評価ケースなし": ("#616161", "#f5f5f5")}


def split(s):
    return [x.strip() for x in (s or "").split(",") if x.strip()] if isinstance(s, str) else list(s or [])


def load(path):
    d = json.load(open(path, encoding="utf-8"))
    return d["versions"][d["current_version"]]["needs"]


def in_tag(n, t):
    tags = n.get("tags") or []
    return t in tags if t != "ベースライン" else ("ベースライン" in tags or n["id"].startswith(("DES_SA", "DES_LA", "DES_PA", "DES_CASE", "DES_CTRL", "DES_BODY")))


COMPS = ("GAT2026", "FSS2026", "FSS2025")
GROUPS = ["共通", "バリアント：GAT2026", "バリアント：FSS2026", "バリアント：FSS2025", "設計案",
          "車：GAT2026", "車：FSS2026", "車：FSS2025"]
BAND = {"共通": "#e8f0fe", "バリアント": "#f3f3f3", "設計案": "#fff3e0", "車": "#f3f3f3"}


def group_of(N, k, t, des_group=None):
    """band of a design or implementation: platform common / variant per competition / alternatives; dedicated: per car"""
    n = N[k]
    tags = n.get("tags") or []
    if t == "ベースライン":
        return None
    if n["type"] == "impl":
        gs = [des_group[d] for d in split(n.get("implements")) if d in des_group]
        for pref in ("設計案", "バリアント", "車"):
            for g in gs:
                if g and g.startswith(pref):
                    return g
        return gs[0] if gs else None
    if n.get("alternative_of"):
        return "設計案"
    comp = next((c for c in COMPS if c in tags), None)
    if t == "専用設計":
        return "車：" + comp if comp else None
    return "共通" if "共通" in tags else ("バリアント：" + comp if comp else "共通")


def alt_result(N, d):
    """compliance and outcome of an alternative, from its results"""
    vcs = [k for k, n in N.items() if n["type"] == "vc" and d in split(n.get("tests"))]
    rs = [n for n in N.values() if n["type"] == "res" and set(split(n.get("result_of"))) & set(vcs)]
    comp = next((r.get("compliance") for r in rs if r.get("compliance")), None)
    ok = rs and all(r.get("outcome") == "pass" for r in rs)
    return comp, ok


def text_w(txt, size=11):
    """rough width of a label in px (CJK characters are about one em, others about 0.6 em)"""
    return sum(size if ord(c) > 0x2E80 else size * 0.62 for c in txt)


def layered(N, t, state, roomy=False):
    """SVG: columns rule / requirement / design / implementation, links between neighbours; the design and
    implementation columns are split into bands (platform: common, variants, alternatives; dedicated: one per car)"""
    req = [k for k, n in N.items() if n["type"] == "req" and in_tag(n, t)]
    des = [k for k, n in N.items() if n["type"] == "des" and in_tag(n, t)]
    if t == "ベースライン":
        req = [k for k in req if k.startswith("REQ_R")]
        des = [k for k in des if any(r in split(N[k].get("satisfies")) for r in req) or k.startswith(("DES_LA_F", "DES_PA_", "DES_CTRL"))]
    if t == "プラットフォーム":                                   # alternatives to a design of this strategy
        des += [k for k, n in N.items() if n["type"] == "des" and set(split(n.get("alternative_of"))) & set(des) and k not in des]
    impl = [k for k, n in N.items() if n["type"] == "impl" and set(split(n.get("implements"))) & set(des)]
    rules = sorted({r for q in req for r in split(N[q].get("derives"))})
    cols = [("大会のルール", rules), ("システム要求", req), ("設計", des), ("実装", impl)]
    dg = {k: group_of(N, k, t) for k in des}
    gr = {**dg, **{k: group_of(N, k, t, dg) for k in impl}}
    edges = [(q, r, "derives") for q in req for r in split(N[q].get("derives"))]
    edges += [(d, q, "satisfies") for d in des for q in split(N[d].get("satisfies")) if q in req]
    edges += [(d, q, "contributes") for d in des for q in split(N[d].get("contributes")) if q in req]
    edges += [(d, q, "proposes") for d in des for q in split(N[d].get("proposes")) if q in req]
    edges += [(d, u, "realizes") for d in des for u in split(N[d].get("realizes")) if u in des]
    edges += [(d, u, "alternative_of") for d in des for u in split(N[d].get("alternative_of"))
              if u in des and (gr.get(u) or "").startswith("バリアント")]
    edges += [(i, d, "implements") for i in impl for d in split(N[i].get("implements")) if d in des]
    # order: barycentre of the neighbours on the left; design and implementation by band first
    pos = {k: i for i, k in enumerate(rules)}
    for _, nodes in cols[1:]:
        def bary(k):
            nb = [pos[b] for a, b, _ in edges if a == k and b in pos] + [pos[a] for a, b, _ in edges if b == k and a in pos]
            return sum(nb) / len(nb) if nb else 1e9
        nodes.sort(key=lambda k: (GROUPS.index(gr[k]) if gr.get(k) in GROUPS else 99, bary(k)))
        pos.update({k: i for i, k in enumerate(nodes)})
    if t == "ベースライン" and not rules:
        cols = cols[1:]
    fs = 13 if roomy else 11
    H, gap, top, cgap = (34, 16, 50, 190) if roomy else (24, 6, 34, 70)

    def full(k):
        n = N[k]
        txt = "%s %s" % (k, n["title"])
        if gr.get(k) == "設計案" and n["type"] == "des":
            comp, ok = alt_result(N, k)
            txt += "   遵守率 %s%s" % (comp, " ✓" if ok else "") if comp else ""
        return txt + " ✓✗"
    CW = {name: (max([text_w(full(k), fs) for k in nodes] + [200]) + 24 if roomy else 250) for name, nodes in cols}
    xs, x = {}, 10
    for name, _ in cols:
        xs[name], x = x, x + CW[name] + cgap
    xy, bands = {}, []
    for name, nodes in cols[:-2]:
        for i, k in enumerate(nodes):
            xy[k] = (xs[name], top + i * (H + gap))
    y = top
    order = [g for g in GROUPS if g in gr.values()] + ([None] if None in gr.values() else [])
    for g in order:
        d_g, i_g = [k for k in des if gr[k] == g], [k for k in impl if gr[k] == g]
        y0 = y + ((28 if roomy else 18) if g else 0)
        for i, k in enumerate(d_g):
            xy[k] = (xs["設計"], y0 + i * (H + gap))
        for i, k in enumerate(i_g):
            xy[k] = (xs["実装"], y0 + i * (H + gap))
        y1 = y0 + max(len(d_g), len(i_g), 1) * (H + gap)
        if g:
            bands.append((g, y, y1 - 2))
        y = y1 + ((24 if roomy else 8) if g else 0)
    height = max([y] + [xy[k][1] + H for k in xy]) + 10
    width = x - cgap + 20
    colof = {k: name for name, nodes in cols for k in nodes}
    Wof = lambda k: CW[colof[k]]
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="sans-serif" font-size="%d">' % (width, height, fs)]
    for g, a, b in bands:
        x0, x1 = xs["設計"] - 12, xs["実装"] + CW["実装"] + 12
        out.append('<rect x="%d" y="%d" width="%d" height="%d" rx="6" fill="%s" stroke="%s"%s/>'
                   % (x0, a, x1 - x0, b - a, BAND[g.split("：")[0]], "#e65100" if g == "設計案" else "#cfd8dc",
                      ' stroke-dasharray="5 3"' if g == "設計案" else ""))
        out.append('<text x="%d" y="%d" font-weight="bold" fill="#455a64">%s</text>' % (x0 + 10, a + (20 if roomy else 13), g))
    for name, _ in cols:
        out.append('<text x="%d" y="%d" font-weight="bold" font-size="%d">%s</text>' % (xs[name], 30 if roomy else 18, fs + 4, name))
    color = dict(derives="#9e9e9e", satisfies="#1565c0", contributes="#64b5f6", realizes="#6a1b9a", implements="#2e7d32",
                 proposes="#e65100", alternative_of="#e65100")
    bend = 80 if roomy else 35
    for a, b, kind in edges:
        if a in xy and b in xy:
            (x1, y1), (x2, y2) = xy[a], xy[b]
            w1 = Wof(a)
            if x1 > x2:                                       # draw from left to right
                (x1, y1), (x2, y2), w1 = (x2, y2), (x1, y1), Wof(b)
            ends = 'data-a="%s" data-b="%s" class="e"' % (a, b)
            if x1 == x2:
                out.append('<path %s d="M%d %d C%d %d %d %d %d %d" fill="none" stroke="%s" stroke-width="%s" stroke-dasharray="3 2"/>'
                           % (ends, x1 + w1, y1 + H / 2, x1 + w1 + bend, y1 + H / 2, x1 + w1 + bend, y2 + H / 2, x1 + w1, y2 + H / 2,
                              color[kind], "2" if kind == "alternative_of" else "1.2"))
                continue
            sx, ex = x1 + w1, x2
            out.append('<path %s d="M%d %d C%d %d %d %d %d %d" fill="none" stroke="%s" stroke-opacity="%s" stroke-width="%s"%s/>'
                       % (ends, sx, y1 + H / 2, sx + bend, y1 + H / 2, ex - bend, y2 + H / 2, ex, y2 + H / 2, color[kind],
                          "0.9" if kind == "proposes" else "0.55", "1.6" if roomy else "1.2",
                          ' stroke-dasharray="4 3"' if kind in ("contributes", "proposes") else ""))
    for k, (x, y) in xy.items():
        n = N[k]
        st = state.get(k)
        stroke, fill = STATE.get(st, ("#9e9e9e", "#ffffff"))
        sw, dash, extra = 1, "", ""
        if gr.get(k) == "共通" and n["type"] == "des":
            stroke, sw = "#0d47a1", 2.5
        if gr.get(k) == "設計案":
            stroke, dash = "#e65100", ' stroke-dasharray="5 3"'
            if n["type"] == "des":
                comp, ok = alt_result(N, k)
                fill = "#e8f5e9" if ok else "#fff8f0"
                extra = ("遵守率 %s%s" % (comp, " ✓" if ok else "")) if comp else ""
        label = "%s %s" % (k, n["title"])
        lim = 10 ** 6 if roomy else (20 if extra else 34)
        label = label if len(label) <= lim else label[:lim - 1] + "…"
        W = Wof(k)
        mark = {"合格": " ✓", "不合格": " ✗", "要再評価": " !"}.get(st, "")
        out.append('<a class="n" data-id="%s" href="%s"><rect x="%d" y="%d" width="%d" height="%d" rx="4" fill="%s" stroke="%s" stroke-width="%s"%s/>'
                   '<text x="%d" y="%d"><title>%s</title>%s%s</text>%s</a>'
                   % (k, html.escape(n.get("docname", "") + ".html#" + k), x, y, W, H, fill, stroke, sw, dash, x + (10 if roomy else 6), y + (22 if roomy else 16),
                      html.escape("%s %s%s%s" % (k, n["title"], " （%s）" % st if st else "", " " + extra if extra else "")),
                      html.escape(label), mark,
                      '<text x="%d" y="%d" text-anchor="end" font-weight="bold" fill="#bf360c">%s</text>' % (x + W - (10 if roomy else 6), y + (22 if roomy else 16), html.escape(extra)) if extra else ""))
    out.append("</svg>")
    unl = [k for k in des if gr.get(k) != "設計案" and not any(a == k or b == k for a, b, kind in edges if kind in ("satisfies", "contributes"))]
    return "\n".join(out), unl


def matrix(N, t, state):
    req = [k for k, n in N.items() if n["type"] == "req" and in_tag(n, t)]
    des = [k for k, n in N.items() if n["type"] == "des" and in_tag(n, t)]
    if t == "ベースライン":
        req = [k for k in req if k.startswith("REQ_R")]
        des = [k for k in des if any(r in split(N[k].get("satisfies")) for r in req)]
    sat = {(d, q) for d in des for q in split(N[d].get("satisfies"))}
    con = {(d, q) for d in des for q in split(N[d].get("contributes"))}
    h = ['<div style="overflow-x:auto"><table style="border-collapse:collapse;font-size:11px">',
         '<tr><th style="text-align:left;padding:2px 6px">要求 ＼ 設計</th>']
    h += ['<th style="writing-mode:vertical-rl;padding:4px 2px;font-weight:normal" title="%s">%s</th>'
          % (html.escape(N[d]["title"]), html.escape(d.replace("DES_", ""))) for d in des]
    h.append('<th style="padding:2px 6px">設計の数</th><th style="padding:2px 6px">評価</th></tr>')
    for q in req:
        st = state.get(q, "")
        stroke, fill = STATE.get(st, ("#616161", "#fff"))
        cells = "".join('<td style="text-align:center;border:1px solid #e0e0e0;width:18px;%s">%s</td>'
                        % ("background:#1565c0;color:#fff" if (d, q) in sat else "background:#e3f2fd;color:#1565c0" if (d, q) in con else "",
                           "●" if (d, q) in sat else "○" if (d, q) in con else "") for d in des)
        cnt = sum((d, q) in sat for d in des)
        ncon = sum((d, q) in con for d in des)
        h.append('<tr><td style="padding:2px 6px;border:1px solid #e0e0e0;white-space:nowrap" title="%s">%s %s</td>%s'
                 '<td style="text-align:center;border:1px solid #e0e0e0;%s">%s</td>'
                 '<td style="padding:2px 6px;border:1px solid #e0e0e0;color:%s;background:%s">%s</td></tr>'
                 % (html.escape(N[q].get("content", "")[:120]), q, html.escape(N[q]["title"]), cells,
                    "background:#ffebee;color:#c62828;font-weight:bold" if cnt == 0 else "",
                    "%d" % cnt + (" (+%d)" % ncon if ncon else ""), stroke, fill, st or "—"))
    h.append('<tr><td style="padding:2px 6px">満たす要求の数</td>' + "".join(
        '<td style="text-align:center;%s">%s</td>' % ("background:#ffebee;color:#c62828" if not any((d, q) in sat or (d, q) in con for q in req) else "",
                                                      "%d" % sum((d, q) in sat for q in req) + ("+%d" % sum((d, q) in con for q in req) if any((d, q) in con for q in req) else ""))
        for d in des) + "<td></td><td></td></tr>")
    h.append("</table></div>")
    return "\n".join(h)


def page(N, state):
    L = ["凡例：枠の色と記号は要求の評価（✓ 合格、✗ 不合格、! 要再評価、記号なし 未評価）。"
         "線の色は、灰：要求がルールから導かれる、青：設計が要求を満たす、水色（点線）：共通の設計が大会ごとの要求に寄与する、紫（点線）：設計が上位の設計を実現する、緑：実装が設計を実装する。"
         "表の ● は満たす、○ は寄与する（数の (+n) が寄与の数）。"
         "設計と実装の列は帯で分けます。プラットフォームは「共通」（太い青枠の箱）、「バリアント：大会」、「設計案」（橙の点線の箱。右に要求の遵守率、"
         "橙の点線は案が満たそうとする要求、橙の太い点線は代わりの対象の設計）。専用設計は車ごとの帯です。"
         "箱をクリックすると、その成果物へ移ります。", ""]
    for t in TAGS:
        svg, unl = layered(N, t, state)
        L += ["## " + t, "", "### つながりの図", "", "```{raw} html", '<div style="overflow-x:auto">' + svg + "</div>", "```", "",
              "### 要求 × 設計", "", "```{raw} html", matrix(N, t, state), "```", ""]
        if unl:
            L += ["要求とつながっていない設計（上位の設計を実現するもの）：" + "、".join(unl), ""]
    return "\n".join(L)


BOARD = """<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8"><title>トレーサビリティの図（ホワイトボード）</title>
<style>
html, body { margin: 0; height: 100%%; overflow: hidden; font-family: sans-serif; background: #fafafa; }
#bar { position: fixed; top: 0; left: 0; right: 0; z-index: 2; display: flex; gap: 6px; align-items: center; padding: 6px 10px;
       background: #fff; border-bottom: 1px solid #ddd; font-size: 13px; flex-wrap: wrap; }
#bar button { font: inherit; padding: 4px 10px; border: 1px solid #bbb; background: #fff; border-radius: 4px; cursor: pointer; }
#bar button.on { background: #1565c0; color: #fff; border-color: #1565c0; }
#bar .help { color: #666; margin-left: 8px; font-size: 12px; }
#bar a { color: #1565c0; }
#view { position: absolute; top: 44px; left: 0; right: 0; bottom: 0; cursor: grab;
        background-image: radial-gradient(#d9d9d9 1px, transparent 1px); background-size: 24px 24px; }
#view.drag { cursor: grabbing; }
#view svg { position: absolute; top: 0; left: 0; overflow: visible; }
.board { display: none; } .board.on { display: block; }
svg.focus .e { opacity: 0.06; } svg.focus .n { opacity: 0.25; }
svg.focus .e.hi { opacity: 1; stroke-width: 3; } svg.focus .n.hi { opacity: 1; }
</style></head><body>
<div id="bar">%(tabs)s
 <button id="fit">全体を表示</button><button id="zin">＋</button><button id="zout">－</button>
 <span class="help">ドラッグで移動、ホイールで拡大縮小、箱に乗せるとつながりを強調、ダブルクリックで台帳のページへ。
 線の色：灰 ルール→要求、青 満たす、水色点線 寄与、紫点線 実現、緑 実装、橙 設計案。</span>
 <a href="matrix.html">表に戻る</a>
</div>
<div id="view">%(boards)s</div>
<script>
const view = document.getElementById('view');
let cur = null, s = 1, tx = 0, ty = 0;
function apply() { cur.style.transform = `translate(${tx}px,${ty}px) scale(${s})`; cur.style.transformOrigin = '0 0'; }
function place() { view.style.top = document.getElementById('bar').offsetHeight + 'px'; }
function fit() {
  place();
  const w = +cur.getAttribute('width'), h = +cur.getAttribute('height');
  s = Math.min(view.clientWidth / w, view.clientHeight / h) * 0.96;
  tx = (view.clientWidth - w * s) / 2; ty = 10; apply();
}
function show(id) {
  document.querySelectorAll('.board').forEach(b => b.classList.toggle('on', b.id === id));
  document.querySelectorAll('#bar button[data-b]').forEach(b => b.classList.toggle('on', b.dataset.b === id));
  cur = document.getElementById(id); fit(); try { history.replaceState(null, '', '#' + id); } catch (e) {}
}
document.querySelectorAll('#bar button[data-b]').forEach(b => b.onclick = () => show(b.dataset.b));
document.getElementById('fit').onclick = fit;
function zoom(f, cx, cy) { tx = cx - (cx - tx) * f; ty = cy - (cy - ty) * f; s *= f; apply(); }
document.getElementById('zin').onclick = () => zoom(1.25, view.clientWidth / 2, view.clientHeight / 2);
document.getElementById('zout').onclick = () => zoom(0.8, view.clientWidth / 2, view.clientHeight / 2);
view.addEventListener('wheel', e => { e.preventDefault(); const r = view.getBoundingClientRect();
  zoom(e.deltaY < 0 ? 1.12 : 1 / 1.12, e.clientX - r.left, e.clientY - r.top); }, { passive: false });
let drag = null;
view.addEventListener('mousedown', e => { drag = [e.clientX - tx, e.clientY - ty]; view.classList.add('drag'); });
window.addEventListener('mousemove', e => { if (drag) { tx = e.clientX - drag[0]; ty = e.clientY - drag[1]; apply(); } });
window.addEventListener('mouseup', () => { drag = null; view.classList.remove('drag'); });
document.querySelectorAll('a.n').forEach(a => {
  a.addEventListener('click', e => e.preventDefault());
  a.addEventListener('dblclick', () => window.open(a.getAttribute('href'), '_blank'));
  a.addEventListener('mouseenter', () => {
    const svg = a.closest('svg'), id = a.dataset.id, near = new Set([id]);
    svg.querySelectorAll('.e').forEach(p => { if (p.dataset.a === id || p.dataset.b === id) {
      p.classList.add('hi'); near.add(p.dataset.a); near.add(p.dataset.b); } });
    svg.querySelectorAll('a.n').forEach(n => n.classList.toggle('hi', near.has(n.dataset.id)));
    svg.classList.add('focus');
  });
  a.addEventListener('mouseleave', () => { const svg = a.closest('svg'); svg.classList.remove('focus');
    svg.querySelectorAll('.hi').forEach(x => x.classList.remove('hi')); });
});
show(location.hash.slice(1) && document.getElementById(location.hash.slice(1)) ? location.hash.slice(1) : 'b0');
window.addEventListener('resize', fit);
</script></body></html>
"""


def board(N, state):
    """one page, one roomy diagram per strategy, with pan and zoom (whiteboard style)"""
    tabs, boards = [], []
    for i, t in enumerate(TAGS):
        svg, _ = layered(N, t, state, roomy=True)
        svg = svg.replace("<svg ", '<svg class="board" id="b%d" ' % i, 1)
        tabs.append('<button data-b="b%d">%s</button>' % (i, t))
        boards.append(svg)
    return BOARD % dict(tabs="".join(tabs), boards="\n".join(boards))
