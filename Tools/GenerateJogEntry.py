
import json, struct, math, os
import copy

SRC = r"Demo/Assets/UniversalAnimationLibrary/UAL1.glb"
OUT = r"Demo/Assets/JogEntrySupplement/UAL_JogEntry.glb"

def read_glb(path):
    data = open(path, "rb").read()
    magic, ver, length = struct.unpack_from("<III", data, 0)
    assert magic == 0x46546C67
    off = 12; js = None; bn = None
    while off < length:
        clen, ctype = struct.unpack_from("<II", data, off)
        payload = data[off + 8: off + 8 + clen]
        if ctype == 0x4E4F534A: js = payload
        elif ctype == 0x004E4942: bn = payload
        off += 8 + clen
    return json.loads(js.decode("utf-8")), bn

def accessor(g, bn, idx):
    acc = g["accessors"][idx]; bv = g["bufferViews"][acc["bufferView"]]
    fmt = {5126: ("f", 4), 5123: ("H", 2), 5125: ("I", 4), 5121: ("B", 1)}[acc["componentType"]]
    n = {"SCALAR": 1, "VEC3": 3, "VEC4": 4}[acc["type"]]
    base = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    stride = bv.get("byteStride", fmt[1] * n)
    return [struct.unpack_from("<" + fmt[0] * n, bn, base + i * stride) for i in range(acc["count"])]

def qnorm(q):
    l = math.sqrt(sum(x * x for x in q))
    return tuple(x / l for x in q) if l > 1e-9 else (0.0, 0.0, 0.0, 1.0)
def qmul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw*bx+ax*bw+ay*bz-az*by, aw*by-ax*bz+ay*bw+az*bx,
            aw*bz+ax*by-ay*bx+az*bw, aw*bw-ax*bx-ay*by-az*bz)
def qslerp(a, b, t):
    d = sum(x*y for x, y in zip(a, b))
    if d < 0.0: b = tuple(-x for x in b); d = -d
    if d > 0.9995: return qnorm(tuple(a[i] + (b[i]-a[i])*t for i in range(4)))
    th = math.acos(max(-1.0, min(1.0, d))); s = math.sin(th)
    return tuple(a[i]*math.sin((1.0-t)*th)/s + b[i]*math.sin(t*th)/s for i in range(4))
def q_to_mat(q):
    x, y, z, w = q
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), 0.0],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), 0.0],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), 0.0],
            [0.0, 0.0, 0.0, 1.0]]
def mat_mul(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def trs(t, q, s):
    m = q_to_mat(q)
    for i in range(3):
        for j in range(3):
            m[i][j] *= s[j]
        m[i][3] = t[i]
    return m
def rigid_inv(m):
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(r[i][j]*m[j][3] for j in range(3)) for i in range(3)]
    return [[r[0][0], r[0][1], r[0][2], t[0]],
            [r[1][0], r[1][1], r[1][2], t[1]],
            [r[2][0], r[2][1], r[2][2], t[2]],
            [0.0, 0.0, 0.0, 1.0]]
def mat_to_q(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25*s; x = (m[2][1]-m[1][2])/s; y = (m[0][2]-m[2][0])/s; z = (m[1][0]-m[0][1])/s
    elif (m[0][0] > m[1][1]) and (m[0][0] > m[2][2]):
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w = (m[2][1]-m[1][2])/s; x = 0.25*s; y = (m[0][1]+m[1][0])/s; z = (m[0][2]+m[2][0])/s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w = (m[0][2]-m[2][0])/s; x = (m[0][1]+m[1][0])/s; y = 0.25*s; z = (m[1][2]+m[2][1])/s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w = (m[1][0]-m[0][1])/s; x = (m[0][2]+m[2][0])/s; y = (m[1][2]+m[2][1])/s; z = 0.25*s
    return qnorm((x, y, z, w))
def yaw_of(m): return math.atan2(m[0][2], m[2][2])

def sample(times, values, t, path):
    if t <= times[0]: return values[0]
    if t >= times[-1]: return values[-1]
    lo = 0
    for i in range(1, len(times)):
        if times[i] >= t: lo = i - 1; break
    span = times[lo+1] - times[lo]
    u = 0.0 if span <= 1e-9 else (t - times[lo]) / span
    if path == "rotation": return qslerp(values[lo], values[lo+1], u)
    return tuple(values[lo][i] + (values[lo+1][i] - values[lo][i]) * u for i in range(len(values[lo])))

def smooth(x):
    x = max(0.0, min(1.0, x)); return x*x*(3.0-2.0*x)

g, src_bin = read_glb(SRC)
_base_json = copy.deepcopy(g)
_base_bin = bytes(src_bin)
nodes = g["nodes"]
names = [n.get("name", "node%d" % i) for i, n in enumerate(nodes)]
parent = [-1] * len(nodes)
_joints = set(g["skins"][0]["joints"]) if g.get("skins") else set(range(len(nodes)))
for i, n in enumerate(nodes):
    for c in n.get("children", []):
        parent[c] = i

def anim_by_name(name):
    for a in g["animations"]:
        if a.get("name") == name: return a
    return None
jog = anim_by_name("Jog_Fwd_Loop"); idle = anim_by_name("Idle_Loop")
jogL = anim_by_name("Jog_Fwd_L_Loop"); jogR = anim_by_name("Jog_Fwd_R_Loop")
assert jog and idle

def channels_of(anim):
    out = {}
    for ch in anim["channels"]:
        node = ch["target"]["node"]; path = ch["target"]["path"]
        s = anim["samplers"][ch["sampler"]]
        out[(node, path)] = ([v[0] for v in accessor(g, src_bin, s["input"])], accessor(g, src_bin, s["output"]))
    return out
sprint = anim_by_name("Sprint_Enter")
assert sprint
jog_ch = channels_of(jog); idle_ch = channels_of(idle); sprint_ch = channels_of(sprint)

def rest_trs(node):
    n = nodes[node]
    return (tuple(n.get("translation", (0.0, 0.0, 0.0))),
            tuple(n.get("rotation", (0.0, 0.0, 0.0, 1.0))),
            tuple(n.get("scale", (1.0, 1.0, 1.0))))

def local_trs_at(ch, node, t):
    rt, rr, rs = rest_trs(node)
    tr = ch.get((node, "translation")); ro = ch.get((node, "rotation")); sc = ch.get((node, "scale"))
    T = sample(tr[0], tr[1], t, "translation") if tr else rt
    R = sample(ro[0], ro[1], t, "rotation") if ro else rr
    S = sample(sc[0], sc[1], t, "scale") if sc else rs
    return T, R, S

def global_pose(ch, t):
    loc = [trs(*local_trs_at(ch, i, t)) for i in range(len(nodes))]
    memo = {}
    def glob(i):
        if i in memo: return memo[i]
        p = parent[i]
        m = loc[i] if p < 0 else mat_mul(glob(p), loc[i])
        memo[i] = m
        return m
    return [glob(i) for i in range(len(nodes))]

def rot_y(angle):
    """绕世界 Y 轴的刚体旋转（与 yaw_of / rot_xz 同一约定：yaw 递增 = 顺时针）。"""
    c, s = math.cos(angle), math.sin(angle)
    return [[c, 0.0, s, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-s, 0.0, c, 0.0],
            [0.0, 0.0, 0.0, 1.0]]

def yaw_aligned_sprint_pose(t, target_yaw):
    """Sprint_Enter 的全球姿态绕世界 Y 旋转，使骨盆朝向恒为 target_yaw。

    只修正**偏航**：整身刚体绕世界 Y 转，不改变骨盆/脊柱相对身体右轴的俯仰与侧倾。
    旧实现把骨盆朝向钉成目标 Loop 第 0 帧的完整旋转，等于把 Jog 循环的步态侧倾
    （约 5.5°）写进了本来直立的 Sprint_Enter，起跑第一帧整身右倾。
    """
    gp = global_pose(sprint_ch, t)
    correction = target_yaw - yaw_of(gp[pelvis])
    m = rot_y(correction)
    return [mat_mul(m, node) for node in gp]

FPS = 30; WINDUP = 0.20; BLEND = 0.60; DURATION = WINDUP + BLEND
FRAMES = int(round(DURATION * FPS)) + 1
times = [i / FPS for i in range(FRAMES)]

SPRINT_DUR = max((max(v[0]) for v in sprint_ch.values()), default=0.86)
JOG_DUR = max((max(v[0]) for v in jog_ch.values()), default=0.86)
g_sprint0 = global_pose(sprint_ch, 0.0)
pelvis = next((i for i, n in enumerate(names) if n == "pelvis"), None)

def build_clip(loop_ch):
    """世界空间：Sprint_Enter 的蹬地起手对齐到目标循环的朝向，四肢按相位向该循环压，
    末段收敛到该循环首帧。"""
    root_idx = next((i for i, n in enumerate(names) if n in ("root", "Root")), None)
    g_loop0 = global_pose(loop_ch, 0.0)
    target_yaw = yaw_of(g_loop0[pelvis]) if pelvis is not None else 0.0
    yaw_fix = target_yaw - yaw_of(g_sprint0[pelvis]) if pelvis is not None else 0.0
    g_sprint0_aligned = yaw_aligned_sprint_pose(0.0, target_yaw)
    by_node = {}
    root_translation = [None] * FRAMES
    for f, t in enumerate(times):
        src_t = min(t / DURATION * SPRINT_DUR, SPRINT_DUR)
        # 逐帧只对齐偏航：片段第 0 帧就正对目标方向，片段内不再发生转身，
        # 但骨盆/脊柱的俯仰与侧倾保持 Sprint_Enter 的 authored 值。
        g_src = yaw_aligned_sprint_pose(src_t, target_yaw)
        k = 0.0 if t < WINDUP else 0.50 * smooth((t - WINDUP) / (DURATION - WINDUP))
        k = max(k, smooth((t - (DURATION - 0.15)) / 0.15))
        phase = (t / DURATION) * max((max(v[0]) for v in loop_ch.values()), default=0.86)
        g_tgt = global_pose(loop_ch, min(phase, max((max(v[0]) for v in loop_ch.values()), default=0.86)))
        bg = []
        for i in range(len(nodes)):
            a = g_src[i]; b = g_tgt[i]
            T = tuple(a[r][3] + (b[r][3] - a[r][3]) * k for r in range(3))
            R = qslerp(mat_to_q(a), mat_to_q(b), k)
            sa = tuple(math.sqrt(sum(a[r][c]**2 for r in range(3))) for c in range(3))
            sb = tuple(math.sqrt(sum(b[r][c]**2 for r in range(3))) for c in range(3))
            S = tuple(sa[c] + (sb[c] - sa[c]) * k for c in range(3))
            bg.append(trs(T, R, S))
        # 骨盆水平位移在原地片段里要扣掉；姿态已经做过偏航对齐，扣的是对齐后的位移，
        # root motion 因此与姿态同向（写入时不再第二次旋转）。
        sp = g_src[pelvis]
        sp0 = g_sprint0_aligned[pelvis]
        dx = sp[0][3] - sp0[0][3]; dz = sp[2][3] - sp0[2][3]
        root_translation[f] = (dx, 0.0, dz)
        for m in bg:
            m[0][3] -= dx; m[2][3] -= dz
        for i in range(len(nodes)):
            p = parent[i]
            local = bg[i] if p < 0 else mat_mul(rigid_inv(bg[p]), bg[i])
            T = (local[0][3], local[1][3], local[2][3])
            R = mat_to_q(local)
            # 偏航修正烘焙到**根关节的本地旋转**：整身刚体旋转对每个关节是同一个世界
            # 旋转，写成本地通道时会被父子关系约掉（Armature 不在骨架 joints 里，运行时
            # 不读它的通道），生成片段的全局姿态仍是未对齐的 Sprint_Enter——三个方向的
            # Enter 首帧全朝正前（-0.23 rad），到末尾才被 k 混合拽向目标方向（WA/WD
            # 起步方向不对 + 转身跳变）。根关节在 joints 里，按 (1-k) 加在这里：
            # 首帧精确对齐目标循环，末帧精确回到循环姿态。
            if (root_idx is not None) and (i == root_idx):
                half = (yaw_fix * (1.0 - k)) * 0.5
                R = qmul((0.0, math.sin(half), 0.0, math.cos(half)), R)
            S = tuple(math.sqrt(sum(local[r][c]**2 for r in range(3))) for c in range(3))
            if i in _joints:
                e = by_node.setdefault(i, {"translation": [None]*FRAMES, "rotation": [None]*FRAMES, "scale": [None]*FRAMES})
                e["translation"][f] = T; e["rotation"][f] = R; e["scale"][f] = S
    return by_node, root_translation, math.degrees(yaw_fix)

CLIP_DATA = []
for clip_name, loop_anim in (("Jog_Enter", jog), ("Jog_Fwd_L_Enter", jogL), ("Jog_Fwd_R_Enter", jogR)):
    data_by, data_root, data_yaw = build_clip(channels_of(loop_anim))
    CLIP_DATA.append((clip_name, data_by, data_root, data_yaw))
    print("clip", clip_name, "yawFix", round(data_yaw, 1))
root_index = next((i for i, n in enumerate(names) if n in ("root", "Root")), None)

def q_yaw_only(angle):
    return (0.0, math.sin(angle * 0.5), 0.0, math.cos(angle * 0.5))

def rot_xz(v, angle):
    c, s = math.cos(angle), math.sin(angle)
    return (v[0] * c + v[2] * s, 0.0, -v[0] * s + v[2] * c)

def write_variant(out_path, with_root_motion):
    gg = copy.deepcopy(_base_json)
    bin_out = bytearray(_base_bin)
    def pad4():
        while len(bin_out) % 4: bin_out.append(0)
    def add_accessor(vals, typ, comp):
        pad4(); off = len(bin_out)
        for v in vals:
            if comp == 1: bin_out.extend(struct.pack("<f", v))
            else: bin_out.extend(struct.pack("<" + "f" * comp, *v))
        pad4()
        bv = len(gg["bufferViews"])
        gg["bufferViews"].append({"buffer": 0, "byteOffset": off, "byteLength": len(bin_out) - off})
        acc = len(gg["accessors"])
        a = {"bufferView": bv, "componentType": 5126, "count": len(vals), "type": typ}
        if typ == "SCALAR": a["min"] = [min(vals)]; a["max"] = [max(vals)]
        gg["accessors"].append(a)
        return acc
    time_acc = add_accessor(times, "SCALAR", 1)
    animations = []
    for clip_name, by, root_t, yaw in CLIP_DATA:
        anim = {"name": clip_name, "samplers": [], "channels": []}
        for node, paths in by.items():
            for path, vals in paths.items():
                vals = list(vals)
                if (path == "translation") and (node == root_index):
                    if with_root_motion:
                        # 位移在 build_clip 里已经按逐帧偏航对齐旋转过，这里直接写。
                        vals = [root_t[f] for f in range(FRAMES)]
                    else:
                        vals = [(0.0, 0.0, 0.0)] * FRAMES
                typ = "VEC4" if path == "rotation" else "VEC3"
                acc = add_accessor(vals, typ, len(vals[0]))
                anim["samplers"].append({"input": time_acc, "output": acc, "interpolation": "LINEAR"})
                anim["channels"].append({"sampler": len(anim["samplers"]) - 1, "target": {"node": node, "path": path}})
        animations.append(anim)
    gg["animations"] = animations
    gg["buffers"][0]["byteLength"] = len(bin_out)
    js = json.dumps(gg, separators=(",", ":")).encode("utf-8")
    while len(js) % 4: js += b" "
    bout = bytes(bin_out)
    while len(bout) % 4: bout += b"\x00"
    total = 12 + 8 + len(js) + 8 + len(bout)
    glb = bytearray()
    glb.extend(struct.pack("<III", 0x46546C67, 2, total))
    glb.extend(struct.pack("<II", len(js), 0x4E4F534A)); glb.extend(js)
    glb.extend(struct.pack("<II", len(bout), 0x004E4942)); glb.extend(bout)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    open(out_path, "wb").write(glb)
    print("wrote", out_path, len(glb), "bytes", "RM" if with_root_motion else "in-place")

OUT_DIR = os.path.dirname(OUT)
print("DEBUG OUT", repr(OUT), "DIR", repr(OUT_DIR))
write_variant(os.path.join(OUT_DIR, "UAL_JogEntry.glb"), False)
write_variant(os.path.join(OUT_DIR, "UAL_JogEntry_RM.glb"), True)
