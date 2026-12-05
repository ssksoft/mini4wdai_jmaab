# -*- coding: utf-8 -*-
"""Writes the Capella 7.1 project of the Mini 4WD (mbse/capella/Mini4WDAI) from the tables below.  No extra packages needed.

    python mbse/capella/build_model.py [MODEL ...]        (default: every model in MODELS; --force: overwrite one edited in Capella)
    python mbse/capella/build_model.py --check            (CI: fails when a committed model is not what the tables give)

The element ids depend only on the keys in the tables, so diagrams made in Capella keep working after a rebuild, as long
as a key stays the same.  The .aird file (the diagrams) is written once and never touched again.
Logical level = the control of real_v4.py / optimize_running.ino; requirements R1-R5 = mbse/requirements_and_design.md.
"""
import copy
import hashlib
import os
import sys
import uuid
from xml.sax.saxutils import escape, quoteattr

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = "Mini4WDAI"
OUT = os.path.join(HERE, NAME)

# ---------------------------------------------------------------- the content
# components: key: (name, kind[, extra]); kind: system / actor / part (inside the system); physical parts: node / soft
# functions:  key: (name, component, realized function of the level above or None)
# exchanges:  (from function, to function, name)
OA = dict(
    comps={"user": ("走らせる人", "actor"), "course": ("コース", "actor")},
    funcs={"plan": ("走り方の設定を決める", "user", None), "run": ("車を走らせる", "user", None),
           "check": ("結果を確かめる", "user", None), "guide": ("走る道を与える", "course", None)},
    exch=[("plan", "run", "設定"), ("run", "guide", "走る車"), ("guide", "check", "走行の様子"), ("check", "plan", "改善点")])

SA = dict(
    comps={"sys": ("ミニ四駆AI", "system"), "user": ("走らせる人（PC）", "actor", "user"), "course": ("コース", "actor", "course")},
    funcs={"order": ("設定と走行の指示を送る", "user", "run"), "analyze": ("走行記録を解析する", "user", "check"),
           "drive": ("コースアウトせずに速く走る", "sys", "run"), "log": ("走行を記録して送る", "sys", "check"),
           "support": ("路面と壁で車を支える", "course", "guide")},
    exch=[("order", "drive", "設定と走行の指示"), ("drive", "log", "走行中の値"), ("log", "analyze", "走行記録"),
          ("drive", "support", "車が押す力"), ("support", "drive", "路面と壁からの力")])

REQS = [   # name, text, constrained system functions / components
    ("R1 速い", "5 周の合計 7.0 秒以下（案）", ["f:drive"]),
    ("R2 コースアウトしない", "実走 10 回で 0 回、シミュレーションで 5% 以下（案）", ["f:drive"]),
    ("R3 電池が減っても成立する", "満充電から使い終わりまで R2 を満たす", ["f:drive"]),
    ("R4 部品の制約", "市販のミニ四駆部品か、その改造で作れる", ["c:sys"]),
    ("R5 電池と基板を壊さない", "LiPo は 1 セルのみ。過放電の前に止まる", ["c:sys"])]

LA = dict(
    comps={"sys": ("ミニ四駆AI", "system", "sys"), "user": ("走らせる人（PC）", "actor", "user"), "course": ("コース", "actor", "course"),
           "sense": ("計測", "part"), "est": ("速度推定", "part"), "lim": ("上限の判断", "part"), "ctl": ("出力の制御", "part"),
           "move": ("駆動", "part"), "power": ("電源", "part"), "com": ("通信と記録", "part")},
    funcs={"order": ("設定と走行の指示を送る", "user", "order"), "analyze": ("走行記録を解析する", "user", "analyze"),
           "support": ("路面と壁で車を支える", "course", "support"),
           "gyro": ("車の回転を測る", "sense", "drive"), "volt": ("電池の電圧を測る", "sense", "drive"),
           "speed": ("速度を推定する", "est", "drive"), "ramp": ("登り口を検出する", "lim", "drive"),
           "limit": ("場所ごとの上限を決める", "lim", "drive"), "duty": ("モーターの出力を計算する", "ctl", "drive"),
           "push": ("車を進める", "move", "drive"), "feed": ("電力を供給する", "power", "drive"),
           "recv": ("設定を受け取る", "com", "drive"), "log": ("走行を記録して送る", "com", "log")},
    exch=[("order", "recv", "設定と走行の指示"), ("recv", "limit", "上限の設定"), ("gyro", "speed", "曲がる速さ"),
          ("gyro", "limit", "車の向き"), ("gyro", "ramp", "機首上げの速さ"), ("ramp", "limit", "登り口の位置"),
          ("ramp", "duty", "登り口ブレーキの指示"), ("volt", "speed", "静止時の電圧"), ("volt", "duty", "静止時の電圧"),
          ("speed", "duty", "推定速度"), ("limit", "duty", "上限速度"), ("duty", "speed", "現在の出力"),
          ("duty", "push", "出力（0〜100%）"), ("feed", "push", "電力"), ("feed", "volt", "電池の電圧"),
          ("gyro", "log", "IMU の値"), ("duty", "log", "出力の値"), ("log", "analyze", "走行記録"),
          ("push", "support", "車が押す力"), ("support", "gyro", "車の動き")])

PA = dict(
    comps={"sys": ("ミニ四駆AI", "system", "sys"), "user": ("走らせる人（PC）", "actor", "user"), "course": ("コース", "actor", "course"),
           "xiao": ("XIAO MG24 Sense", "node"), "drv": ("モータードライバー KEIMYO-001", "node"),
           "motor": ("マッハダッシュモーターPRO", "node"), "batt": ("ニッケル水素電池 2 本", "node"),
           "body": ("マッドレイザー（MA シャーシ）", "node"),
           "s_sense": ("計測ソフト", "soft", "sense", "xiao"), "s_ctl": ("走行制御ソフト", "soft", "est lim ctl", "xiao"),
           "s_com": ("通信と記録ソフト", "soft", "com", "xiao"), "s_drv": ("モーター駆動回路", "soft", "move", "drv"),
           "s_mot": ("回転の発生", "soft", "move", "motor"), "s_body": ("ギアと車輪での推進", "soft", "move", "body"),
           "s_batt": ("給電", "soft", "power", "batt")},
    funcs={"order": ("設定と走行の指示を送る", "user", "order"), "analyze": ("走行記録を解析する", "user", "analyze"),
           "support": ("路面と壁で車を支える", "course", "support"),
           "gyro": ("IMU で車の回転を測る", "s_sense", "gyro"), "volt": ("電池の電圧を読み取る", "s_sense", "volt"),
           "speed": ("速度を推定する", "s_ctl", "speed"), "ramp": ("登り口を検出する", "s_ctl", "ramp"),
           "limit": ("場所ごとの上限を決める", "s_ctl", "limit"), "duty": ("モーターの出力を計算する", "s_ctl", "duty"),
           "recv": ("BLE で設定を受け取る", "s_com", "recv"), "log": ("記録して BLE で送る", "s_com", "log"),
           "pwm": ("モーターに電流を流す", "s_drv", "push"), "spin": ("回転力を出す", "s_mot", "push"),
           "roll": ("車輪を回して進む", "s_body", "push"), "feed": ("電力を供給する", "s_batt", "feed")},
    exch=[("order", "recv", "設定と走行の指示"), ("recv", "limit", "上限の設定"), ("gyro", "speed", "曲がる速さ"),
          ("gyro", "limit", "車の向き"), ("gyro", "ramp", "機首上げの速さ"), ("ramp", "limit", "登り口の位置"),
          ("ramp", "duty", "登り口ブレーキの指示"), ("volt", "speed", "静止時の電圧"), ("volt", "duty", "静止時の電圧"),
          ("speed", "duty", "推定速度"), ("limit", "duty", "上限速度"), ("duty", "speed", "現在の出力"),
          ("duty", "pwm", "PWM（0〜100%）"), ("feed", "pwm", "電力"), ("feed", "volt", "電池の電圧"), ("pwm", "spin", "モーター電流"),
          ("spin", "roll", "回転力"), ("gyro", "log", "IMU の値"), ("duty", "log", "出力の値"), ("log", "analyze", "走行記録"),
          ("roll", "support", "車が押す力"), ("support", "gyro", "車の動き")])
LINKS = [("user", "xiao", "BLE"), ("xiao", "drv", "制御信号と電圧の測定"), ("batt", "drv", "電源の配線"), ("drv", "motor", "モーターの配線"),
         ("motor", "body", "ギア（3.5:1）"), ("body", "course", "タイヤとローラーの接触")]

# values for the lap simulation (run_sim.py): key: (name shown in Capella, physical component it belongs to)
PARAMS = dict(mass=("車全体の重さ [g]", "sys"), full=("電池電圧 満充電 [V]", "batt"), low=("電池電圧 残り少ない [V]", "batt"), dv=("計算で引く電圧 [V]", "batt"),
              ohm=("電池の内部抵抗 [ohm]", "batt"), suck=("吸引力 [車重の倍数]", "body"), gain=("電圧あたりの加速 137 g のとき [m/s2/V]", "s_ctl"),
              V_RAMP=("V_RAMP 登り口の上限 [m/s]", "s_ctl"), V_OUT=("V_OUT 外側カーブの上限 [m/s]", "s_ctl"), V_X=("V_X 交差の上限 [m/s]", "s_ctl"),
              V_IN=("V_IN 内側カーブの上限 [m/s]", "s_ctl"), BRAKE_S=("BRAKE_S 登り口ブレーキ [s]", "s_ctl"), GAIN=("GAIN 補正の強さ", "s_ctl"),
              V_TARGET=("V_TARGET 出力の上限 [V]（0 = なし）", "s_ctl"))
RESULTS = dict(t_full="結果 5 周 満充電 [s]", t_low="結果 5 周 残り少ない [s]", f_full="結果 完走率 満充電 [%]", f_low="結果 完走率 残り少ない [%]")
VERDICTS = ("R1", "R2", "R3")                                             # judged by run_sim.py, shown on the requirement
TARGETS = dict(R1=("目標 5 周の合計 [s] 以下", 7.0), R2=("目標 完走率 [%] 以上", 95.0))
NIMH = dict(mass=137, full=2.84, low=2.45, dv=0.14, ohm=0.25, suck=0, gain=2.9, V_TARGET=0)
CASES = {   # design options; assumed, not measured: LiPo ohm, mass of the LiPo car (-30 g battery, +20 g fan), suction = 1 x weight
    "now": ("今の車体（既定の設定）", dict(NIMH, V_RAMP=3.2, V_OUT=4.2, V_X=4.4, V_IN=3.8, BRAKE_S=0.12, GAIN=2.5)),
    "tuned": ("今の車体（調整した設定）", dict(NIMH, V_RAMP=3.8, V_OUT=4.09, V_X=4.74, V_IN=3.77, BRAKE_S=0.19, GAIN=2.38)),
    "lipofan": ("LiPo + 吸引", dict(mass=127, full=4.10, low=3.65, dv=0, ohm=0.10, suck=1, gain=3.7, V_RAMP=3.67, V_OUT=4.14, V_X=4.07, V_IN=4.2,
                                  BRAKE_S=0.2, GAIN=1.23, V_TARGET=2.37))}


def lipofan():
    """design option as its own model: LiPo for driving, a suction fan with its own small LiPo switched by the XIAO, and a
    skirt that seals the gap to the track.  Same keys = same ids as the base model, so Capella's compare shows only the change."""
    LA["comps"]["suck"] = ("吸引", "part")
    LA["funcs"].update(fan_cmd=("ファンを入切する", "ctl", "drive"), press=("車を路面に押し付ける", "suck", "drive"),
                       ffeed=("ファンに電力を供給する", "power", "drive"))
    LA["exch"].extend([("recv", "fan_cmd", "走行の開始と終了"), ("fan_cmd", "press", "ファンの入切"), ("ffeed", "press", "ファンの電力"),
                       ("press", "support", "吸引力")])
    PA["comps"]["batt"] = ("LiPo 1 セル（走行用）", "node")
    PA["comps"].update(fan=("吸引ファン（小型ブロワー）", "node"), fbatt=("ファン用 LiPo 1 セル", "node"), sw=("ファン用スイッチ回路", "node"),
                       skirt=("スカート", "node"), s_fan=("空気の吸い出し", "soft", "suck", "fan"), s_sw=("ファンの入切回路", "soft", "suck", "sw"),
                       s_skirt=("すき間の封じ", "soft", "suck", "skirt"), s_fbatt=("ファン用の給電", "soft", "power", "fbatt"))
    PA["funcs"].update(fan_cmd=("ファンの入切を決める", "s_ctl", "fan_cmd"), fan_sw=("ファンの電流を入切する", "s_sw", "press"),
                       blow=("空気を吸い出す", "s_fan", "press"), seal=("床とのすき間をふさぐ", "s_skirt", "press"),
                       ffeed=("ファンに電力を供給する", "s_fbatt", "ffeed"))
    PA["exch"].extend([("recv", "fan_cmd", "走行の開始と終了"), ("fan_cmd", "fan_sw", "入切信号"), ("ffeed", "fan_sw", "ファンの電力"),
                       ("fan_sw", "blow", "ファンの電流"), ("blow", "seal", "負圧"), ("seal", "support", "吸引力")])
    LINKS.extend([("xiao", "sw", "入切信号の配線"), ("fbatt", "sw", "ファン電源の配線"), ("sw", "fan", "ファンの配線"), ("fan", "body", "ファンの取り付け"),
                  ("skirt", "body", "スカートの取り付け"), ("skirt", "course", "床とのすき間")])
    for k in [k for k in CASES if k != "lipofan"]:
        del CASES[k]
    CASES["lipofan"] = ("LiPo + 吸引（ファン用電池は別）", CASES["lipofan"][1])   # mass 127 g does not include the fan battery yet
    PARAMS["suck"] = ("吸引力 [車重の倍数]", "fan")


MODELS = {"Mini4WDAI": None, "Mini4WDAI_LiPoFan": lipofan}
_BASE = copy.deepcopy((OA, SA, LA, PA, LINKS, CASES, PARAMS))


def use(name):
    """switch every table to one of MODELS"""
    global NAME, OUT, OA, SA, LA, PA, LINKS, CASES, PARAMS
    OA, SA, LA, PA, LINKS, CASES, PARAMS = copy.deepcopy(_BASE)
    NAME, OUT = name, os.path.join(HERE, name)
    if MODELS[name]:
        MODELS[name]()

# ---------------------------------------------------------------- XML
D = "org.polarsys.capella.core.data."
NS = [("xmi", "http://www.omg.org/XMI"), ("xsi", "http://www.w3.org/2001/XMLSchema-instance"),
      ("libraries", "http://www.polarsys.org/capella/common/libraries/7.0.0")]
NS += [(D + a, "http://www.polarsys.org/capella/core/%s/7.0.0" % b) for a, b in (
    ("capellacommon", "common"), ("capellacore", "core"), ("capellamodeller", "modeller"), ("cs", "cs"), ("ctx", "ctx"), ("epbs", "epbs"),
    ("fa", "fa"), ("information", "information"), ("information.datavalue", "information/datavalue"), ("interaction", "interaction"),
    ("la", "la"), ("oa", "oa"), ("pa", "pa"), ("pa.deployment", "pa/deployment"))]


def uid(key):
    return str(uuid.uuid5(uuid.UUID("5d0c7a52-4b0e-4c55-9d1b-6d696e693477"), key))


class E:
    """one model element; key -> stable id, refs are written as '#id'"""

    def __init__(self, parent, tag, typ, key, name=None, **at):
        self.tag, self.typ, self.id, self.kids, self.text = tag, typ, uid(key), [], []
        self.at = {} if name is None else {"name": name}
        self.at.update({k: v for k, v in at.items() if v is not None})
        if parent is not None:
            parent.kids.append(self)

    def xml(self, ind=1):
        s = "  " * ind + "<%s xsi:type=%s id=%s" % (self.tag, quoteattr(self.typ if ":" in self.typ and self.typ.startswith("lib") else D + self.typ), quoteattr(self.id))
        s += "".join(" %s=%s" % (k, quoteattr(v)) for k, v in self.at.items())
        if not self.kids and not self.text:
            return s + "/>\n"
        return s + ">\n" + "".join(k.xml(ind + 1) for k in self.kids) + "".join(
            "  " * (ind + 1) + "<%s>%s</%s>\n" % (t, escape(v), t) for t, v in self.text) + "  " * ind + "</%s>\n" % self.tag


def trace(parent, tag, typ, src, dst):
    E(parent, tag, typ, "tr|%s|%s|%s" % (tag, src.id, dst.id), targetElement="#" + dst.id, sourceElement="#" + src.id)


LEVELS = {   # architecture, function package, root function tag / type / name, component package tag / type, component tag / type
    "oa": ("oa:OperationalAnalysis", "Operational Analysis", "oa:OperationalActivityPkg", "Operational Activities", "ownedOperationalActivities",
           "oa:OperationalActivity", "Root Operational Activity", "ownedEntityPkg", "oa:EntityPkg", "Operational Entities", "ownedEntities", "oa:Entity"),
    "sa": ("ctx:SystemAnalysis", "System Analysis", "ctx:SystemFunctionPkg", "System Functions", "ownedSystemFunctions",
           "ctx:SystemFunction", "Root System Function", "ownedSystemComponentPkg", "ctx:SystemComponentPkg", "Structure", "ownedSystemComponents", "ctx:SystemComponent"),
    "la": ("la:LogicalArchitecture", "Logical Architecture", "la:LogicalFunctionPkg", "Logical Functions", "ownedLogicalFunctions",
           "la:LogicalFunction", "Root Logical Function", "ownedLogicalComponentPkg", "la:LogicalComponentPkg", "Structure", "ownedLogicalComponents", "la:LogicalComponent"),
    "pa": ("pa:PhysicalArchitecture", "Physical Architecture", "pa:PhysicalFunctionPkg", "Physical Functions", "ownedPhysicalFunctions",
           "pa:PhysicalFunction", "Root Physical Function", "ownedPhysicalComponentPkg", "pa:PhysicalComponentPkg", "Structure", "ownedPhysicalComponents", "pa:PhysicalComponent"),
}
CAPS = {"oa": "oa:OperationalCapabilityPkg", "sa": "ctx:CapabilityPkg", "la": "la:CapabilityRealizationPkg", "pa": "la:CapabilityRealizationPkg"}


def level(se, lv, T, up):
    """one Arcadia level; up = (functions, components) of the level above"""
    arch_t, arch_n, fpkg_t, fpkg_n, root_tag, f_t, root_n, cpkg_tag, cpkg_t, cpkg_n, c_tag, c_t = LEVELS[lv]
    K = lambda *a: "|".join((lv,) + a)
    arch = E(se, "ownedArchitectures", arch_t, K("arch"), arch_n)
    root = E(E(arch, "ownedFunctionPkg", fpkg_t, K("fpkg"), fpkg_n), root_tag, f_t, K("rootf"), root_n)
    if up:
        trace(root, "ownedFunctionRealizations", "fa:FunctionRealization", root, up[0]["root"])
    cap = E(arch, "ownedAbstractCapabilityPkg", CAPS[lv], K("cappkg"), "Operational Capabilities" if lv == "oa" else "Capabilities")
    E(arch, "ownedInterfacePkg", "cs:InterfacePkg", K("ifpkg"), "Interfaces")
    E(arch, "ownedDataPkg", "information:DataPkg", K("data"), "Data")
    pkg = E(arch, cpkg_tag, cpkg_t, K("cpkg"), cpkg_n)

    comps, parts, inside = {}, {}, {}
    for k, c in T["comps"].items():                                       # actors and the system in the package, the rest in the system
        kind = c[1]
        inside[k] = kind not in ("actor", "system")
        home = comps["sys"] if inside[k] else pkg
        nature = {"node": "NODE", "soft": "BEHAVIOR"}.get(kind) or ("NODE" if lv == "pa" and kind == "actor" else None)
        comps[k] = E(home, c_tag, c_t, K("c", k), c[0], actor="true" if kind == "actor" else None,
                     human="true" if kind == "actor" and k == "user" else None, nature=nature)
        parts[k] = E(home, "ownedFeatures" if inside[k] else "ownedParts", "cs:Part", K("part", k), c[0], abstractType="#" + comps[k].id)
        if len(c) > 2 and up:
            for r in c[2].split():
                trace(comps[k], "ownedComponentRealizations", "cs:ComponentRealization", comps[k], up[1][r])
        if kind == "soft":
            E(parts[c[3]], "ownedDeploymentLinks", "pa.deployment:PartDeploymentLink", K("dep", k), deployedElement="#" + parts[k].id, location="#" + parts[c[3]].id)

    funcs = {}
    for k, (n, c, real) in T["funcs"].items():
        funcs[k] = E(root, "ownedFunctions", f_t, K("f", k), n)
        trace(comps[c], "ownedFunctionalAllocation", "fa:ComponentFunctionalAllocation", comps[c], funcs[k])
        if real and up:
            trace(funcs[k], "ownedFunctionRealizations", "fa:FunctionRealization", funcs[k], up[0][real])

    between = {}
    for a, b, n in T["exch"]:
        key = K("x", a, b, n)
        if lv == "oa":
            E(root, "ownedFunctionalExchanges", "fa:FunctionalExchange", key, n, target="#" + funcs[b].id, source="#" + funcs[a].id)
            continue
        po = E(funcs[a], "outputs", "fa:FunctionOutputPort", key + "|o", "%s → %s" % (n, T["funcs"][b][0]))
        pi = E(funcs[b], "inputs", "fa:FunctionInputPort", key + "|i", "%s ← %s" % (n, T["funcs"][a][0]))
        x = E(root, "ownedFunctionalExchanges", "fa:FunctionalExchange", key, n, target="#" + pi.id, source="#" + po.id)
        ca, cb = T["funcs"][a][1], T["funcs"][b][1]
        if ca != cb:
            between.setdefault((ca, cb), []).append((x, po, pi))
    for (ca, cb), xs in between.items():                                  # one component exchange per pair and direction
        key, n = K("cx", ca, cb), " / ".join(dict.fromkeys(x.at["name"] for x, _, _ in xs))
        ports = []
        for c, way, i in ((ca, "OUT", 1), (cb, "IN", 2)):
            p = E(comps[c], "ownedFeatures", "fa:ComponentPort", key + way, "CP " + n, orientation=way, kind="FLOW")
            for x in xs:
                trace(p, "ownedPortAllocations", "information:PortAllocation", p, x[i])
            ports.append(p)
        home = comps["sys"] if inside[ca] and inside[cb] else pkg
        cx = E(home, "ownedComponentExchanges", "fa:ComponentExchange", key, n, source="#" + ports[0].id, target="#" + ports[1].id, kind="FLOW")
        for x, _, _ in xs:
            trace(cx, "ownedComponentExchangeFunctionalExchangeAllocations", "fa:ComponentExchangeFunctionalExchangeAllocation", cx, x)
    if lv == "pa":
        for a, b, n in LINKS:
            ends = [E(comps[c], "ownedFeatures", "cs:PhysicalPort", K("pp", a, b, c), "PP " + n) for c in (a, b)]
            E(comps["sys"] if inside[a] and inside[b] else pkg, "ownedPhysicalLinks", "cs:PhysicalLink", K("pl", a, b), n, linkEnds=" ".join("#" + p.id for p in ends))
    return arch, funcs, comps, cap


def design_cases(arch, comps, reqs):
    """design options as property values: edit them in Capella, run_sim.py reads them and fills in the results"""
    pkg = E(arch, "ownedPropertyValuePkgs", "capellacore:PropertyValuePkg", "pv|pkg", "設計案とシミュレーション")
    applied = {}
    for c, (name, vals) in CASES.items():
        g = E(pkg, "ownedPropertyValueGroups", "capellacore:PropertyValueGroup", "pv|" + c, name)
        for k, (n, on) in PARAMS.items():
            v = E(g, "ownedPropertyValues", "capellacore:FloatPropertyValue", "pv|%s|%s" % (c, k), n, value=repr(float(vals[k])))
            applied.setdefault(comps[on], []).append(v)
        for k, n in RESULTS.items():
            E(g, "ownedPropertyValues", "capellacore:FloatPropertyValue", "pv|%s|%s" % (c, k), n, value="0.0")
        for k in VERDICTS:
            v = E(g, "ownedPropertyValues", "capellacore:StringPropertyValue", "pv|%s|%s" % (c, k), "%s の判定：%s" % (k, name), value="未実行")
            applied.setdefault(reqs[k], []).append(v)
    for k, (n, v) in TARGETS.items():
        applied.setdefault(reqs[k], []).append(E(reqs[k], "ownedPropertyValues", "capellacore:FloatPropertyValue", "target|" + k, n, value=repr(v)))
    for e, vs in applied.items():
        e.at["appliedPropertyValues"] = " ".join("#" + v.id for v in vs)


def build():
    proj = E(None, "", "", "project", NAME)
    E(proj, "ownedExtensions", "libraries:ModelInformation", "info")
    se = E(proj, "ownedModelRoots", "capellamodeller:SystemEngineering", "se", NAME)
    up, prev, reqs = None, None, {}
    real = {"sa": ("ownedOperationalAnalysisRealizations", "ctx:OperationalAnalysisRealization"),
            "la": ("ownedSystemAnalysisRealizations", "la:SystemAnalysisRealization"),
            "pa": ("ownedLogicalArchitectureRealizations", "pa:LogicalArchitectureRealization")}
    for lv, T in (("oa", OA), ("sa", SA), ("la", LA), ("pa", PA)):
        arch, funcs, comps, cap = level(se, lv, T, up)
        if lv == "oa":
            oc = E(cap, "ownedOperationalCapabilities", "oa:OperationalCapability", "oa|cap", "コースを速く完走させる")
            for k in funcs:
                E(oc, "ownedAbstractFunctionAbstractCapabilityInvolvements", "interaction:AbstractFunctionAbstractCapabilityInvolvement", "oa|capf|" + k, involved="#" + funcs[k].id)
            for k in comps:
                E(oc, "ownedEntityOperationalCapabilityInvolvements", "oa:EntityOperationalCapabilityInvolvement", "oa|cape|" + k, involved="#" + comps[k].id)
        if lv == "sa":
            sc = E(cap, "ownedCapabilities", "ctx:Capability", "sa|cap", "コースを速く完走する")
            trace(sc, "ownedAbstractCapabilityRealizations", "interaction:AbstractCapabilityRealization", sc, oc)
            for k in funcs:
                E(sc, "ownedAbstractFunctionAbstractCapabilityInvolvements", "interaction:AbstractFunctionAbstractCapabilityInvolvement", "sa|capf|" + k, involved="#" + funcs[k].id)
            for k in comps:
                E(sc, "ownedCapabilityInvolvements", "ctx:CapabilityInvolvement", "sa|capc|" + k, involved="#" + comps[k].id)
            mi = E(E(arch, "ownedMissionPkg", "ctx:MissionPkg", "sa|mpkg", "Missions"), "ownedMissions", "ctx:Mission", "sa|mission", "安定して速く走る")
            E(mi, "ownedCapabilityExploitations", "ctx:CapabilityExploitation", "sa|exploit", capability="#" + sc.id)
            for k in comps:
                E(mi, "ownedMissionInvolvements", "ctx:MissionInvolvement", "sa|mi|" + k, involved="#" + comps[k].id)
            for n, text, on in REQS:
                c = E(arch, "ownedConstraints", "capellacore:Constraint", "req|" + n[:2], n,
                      constrainedElements=" ".join("#" + (funcs if o[0] == "f" else comps)[o[2:]].id for o in on))
                reqs[n[:2]] = c
                o = E(c, "ownedSpecification", "information.datavalue:OpaqueExpression", "reqx|" + n[:2], n)
                o.text = [("bodies", text), ("languages", "capella:linkedText")]
        if lv == "pa" and all(k in reqs for k in VERDICTS):
            design_cases(arch, comps, reqs)
        if prev is not None:
            trace(arch, *real[lv], arch, prev)
        up, prev = (dict(funcs, root=arch.kids[0].kids[0]), comps), arch
    ep = E(se, "ownedArchitectures", "epbs:EPBSArchitecture", "epbs|arch", "EPBS Architecture")
    E(ep, "ownedAbstractCapabilityPkg", "la:CapabilityRealizationPkg", "epbs|cap", "Capabilities")
    cp = E(ep, "ownedConfigurationItemPkg", "epbs:ConfigurationItemPkg", "epbs|pkg", "Structure")
    ci = E(cp, "ownedConfigurationItems", "epbs:ConfigurationItem", "epbs|sys", "System", kind="SystemCI")
    E(cp, "ownedParts", "cs:Part", "epbs|part", "System", abstractType="#" + ci.id)
    trace(ep, "ownedPhysicalArchitectureRealizations", "epbs:PhysicalArchitectureRealization", ep, prev)

    head = '<?xml version="1.0" encoding="UTF-8"?>\n<!--Capella_Version_7.1.1-->\n<%scapellamodeller:Project xmi:version="2.0"' % D
    head += "".join('\n    xmlns:%s="%s"' % n for n in NS) + ' id="%s" name="%s">\n' % (proj.id, NAME)
    return head + "".join(k.xml() for k in proj.kids) + "</%scapellamodeller:Project>\n" % D


def aird():
    views = [("core.sirius.analysis/description/common.odesign", "Common"), ("core.sirius.analysis/description/EPBS.odesign", "EPBS%20architecture"),
             ("core.sirius.analysis/description/logical.odesign", "Logical%20Architecture"), ("core.sirius.analysis/description/oa.odesign", "Operational%20Analysis"),
             ("core.sirius.analysis/description/physical.odesign", "Physical%20Architecture"), ("core.sirius.analysis/description/context.odesign", "System%20Analysis")]
    vid = lambda i: "_" + hashlib.md5(("view%d" % i).encode()).hexdigest()[:22]
    s = '<?xml version="1.0" encoding="UTF-8"?>\n<xmi:XMI xmi:version="2.0" xmlns:xmi="http://www.omg.org/XMI" xmlns:description="http://www.eclipse.org/sirius/description/1.1.0" xmlns:viewpoint="http://www.eclipse.org/sirius/1.1.0">\n'
    s += '  <viewpoint:DAnalysis uid="%s" selectedViews="%s" version="15.4.1.202403191723">\n' % (vid(99), " ".join(vid(i) for i in range(len(views))))
    s += "".join("    <semanticResources>%s.%s</semanticResources>\n" % (NAME, x) for x in ("afm", "capella"))
    for i, (f, n) in enumerate(views):
        s += '    <ownedViews xmi:type="viewpoint:DView" uid="%s">\n      <viewpoint xmi:type="description:Viewpoint" href="platform:/plugin/org.polarsys.capella.%s#//@ownedViewpoints[name=\'%s\']"/>\n    </ownedViews>\n' % (vid(i), f, n)
    return s + "  </viewpoint:DAnalysis>\n</xmi:XMI>\n"


AFM = ('<?xml version="1.0" encoding="UTF-8"?>\n<metadata:Metadata xmi:version="2.0" xmlns:xmi="http://www.omg.org/XMI" '
       'xmlns:metadata="http://www.polarsys.org/kitalpha/ad/metadata/1.0.0" id="_mini4wdaiMetadata0001">\n'
       '  <viewpointReferences id="_mini4wdaiViewpoint001" vpId="org.polarsys.capella.core.viewpoint" version="7.1.1"/>\n</metadata:Metadata>\n')
PROJECT = ('<?xml version="1.0" encoding="UTF-8"?>\n<projectDescription>\n\t<name>%s</name>\n\t<comment></comment>\n\t<projects>\n\t</projects>\n'
           '\t<buildSpec>\n\t</buildSpec>\n\t<natures>\n\t\t<nature>org.polarsys.capella.project.nature</nature>\n\t</natures>\n</projectDescription>\n')

def digest(s):
    return hashlib.sha256(s.replace("\r\n", "\n").encode("utf-8")).hexdigest()


def without_results(text):
    """the model text with the values written by run_sim.py taken out, to compare a committed model with the tables"""
    import re
    for c in CASES:
        for k in list(RESULTS) + list(VERDICTS):
            text = re.sub(r'(<ownedPropertyValues\b[^>]*\bid="%s")([^>]*>)' % uid("pv|%s|%s" % (c, k)),
                          lambda m: m.group(1) + re.sub(r'\svalue="[^"]*"', "", m.group(2)), text)
    return text.replace("\r\n", "\n")


def check(names):
    """CI: is every committed model what the tables give?  A model edited in Capella cannot be compared and is only reported."""
    bad = 0
    for name in names:
        use(name)
        model = os.path.join(OUT, NAME + ".capella")
        if not os.path.exists(model):
            print("::error::%s がありません。python mbse/capella/build_model.py %s を実行してコミットしてください" % (model, name)); bad += 1; continue
        text = open(model, encoding="utf-8").read()
        stamp = os.path.join(OUT, ".generated")
        if not os.path.exists(stamp) or open(stamp, encoding="utf-8").read().strip() != digest(text):
            print("::warning::%s は Capella で編集されているため、表との照合を飛ばしました" % NAME); continue
        if without_results(text) != without_results(build()):
            print("::error::%s が build_model.py の表と一致しません。python mbse/capella/build_model.py %s を実行してコミットしてください" % (NAME, name)); bad += 1
        else:
            print("%s: 表と一致" % NAME)
    return bad


if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if not a.startswith("--")] or list(MODELS)
    if "--check" in sys.argv:
        sys.exit(1 if check(names) else 0)
    read = lambda p: open(p, encoding="utf-8").read() if os.path.exists(p) else ""
    for name in names:
        use(name)
        os.makedirs(OUT, exist_ok=True)
        model, stamp = os.path.join(OUT, NAME + ".capella"), os.path.join(OUT, ".generated")
        if os.path.exists(model) and digest(read(model)) != read(stamp).strip() and "--force" not in sys.argv:
            sys.exit("%s は Capella で編集されています。上書きするには --force を付けてください" % model)
        text = build()
        for path, s, once in ((model, text, False), (stamp, digest(text), False), (os.path.join(OUT, NAME + ".aird"), aird(), True),
                              (os.path.join(OUT, NAME + ".afm"), AFM, True), (os.path.join(OUT, ".project"), PROJECT % NAME, True)):
            if not (once and os.path.exists(path)):
                with open(path, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(s)
        print("OK ->", OUT, "elements:", text.count(" id="))
