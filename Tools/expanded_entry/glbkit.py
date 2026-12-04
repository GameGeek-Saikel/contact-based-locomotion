import json, struct, math, copy, os
import numpy as np

# glTF/GLB helpers for the procedural Jog entry generator.

def read_glb(path):
    data = open(path, 'rb').read()
    magic, ver, length = struct.unpack_from('<III', data, 0)
    assert magic == 0x46546C67
    off = 12; js = None; bn = None
    while off < length:
        clen, ctype = struct.unpack_from('<II', data, off)
        payload = data[off + 8: off + 8 + clen]
        if ctype == 0x4E4F534A: js = payload
        elif ctype == 0x004E4942: bn = payload
        off += 8 + clen
    return json.loads(js.decode('utf-8')), bn

class Glb:
    def __init__(self, path):
        self.path = path
        self.json, self.bin = read_glb(path)
        self.nodes = self.json['nodes']
        self.names = [n.get('name', 'node%d' % i) for i, n in enumerate(self.nodes)]
        self.index = {n: i for i, n in enumerate(self.names)}
        self.parent = [-1] * len(self.nodes)
        for i, n in enumerate(self.nodes):
            for c in n.get('children', []):
                self.parent[c] = i
        self.joints = list(self.json['skins'][0]['joints']) if self.json.get('skins') else []
        self._build_rest()

    def accessor(self, idx):
        a = self.json['accessors'][idx]
        bv = self.json['bufferViews'][a['bufferView']]
        fmt = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}[a['componentType']]
        ncomp = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}[a['type']]
        base = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = bv.get('byteStride', fmt[1] * ncomp)
        count = a['count']
        out = np.empty((count, ncomp), dtype=np.float64)
        for i in range(count):
            out[i] = struct.unpack_from('<' + fmt[0] * ncomp, self.bin, base + i * stride)
        if a.get('normalized'):
            div = {'b': 127.0, 'B': 255.0, 'h': 32767.0, 'H': 65535.0}.get(fmt[0])
            if div: out /= div
        return out

    def _build_rest(self):
        self.rest_local = []
        for i, n in enumerate(self.nodes):
            if 'matrix' in n:
                self.rest_local.append(np.array(n['matrix'], dtype=np.float64).reshape(4, 4).T)
                continue
            t = np.array(n.get('translation', [0.0, 0.0, 0.0]), dtype=np.float64)
            q = np.array(n.get('rotation', [0.0, 0.0, 0.0, 1.0]), dtype=np.float64)
            s = np.array(n.get('scale', [1.0, 1.0, 1.0]), dtype=np.float64)
            self.rest_local.append(trs_matrix(t, q, s))
        self.rest_global = [None] * len(self.nodes)
        for i in range(len(self.nodes)):
            self.rest_global[i] = self.parent_global(i, self.rest_local)
        self.bind_head = np.array([self.rest_global[i][:3, 3] for i in range(len(self.nodes))])

    def parent_global(self, i, locals_):
        chain = []
        j = i
        while j >= 0:
            chain.append(j)
            j = self.parent[j]
        m = np.eye(4)
        for j in reversed(chain):
            m = m @ locals_[j]
        return m

    def globals(self, locals_):
        return [self.parent_global(i, locals_) for i in range(len(self.nodes))]

    def local_at(self, node, ch, t):
        n = self.nodes[node]
        def sample(path, default):
            key = (node, path)
            if key not in ch: return default
            times, values, interp = ch[key]
            return sample_track(times, values, t, path, interp)
        return trs_matrix(sample('translation', n.get('translation', [0.0, 0.0, 0.0])),
                          sample('rotation', n.get('rotation', [0.0, 0.0, 0.0, 1.0])),
                          sample('scale', n.get('scale', [1.0, 1.0, 1.0])))

    def channels(self, name):
        anim = next(a for a in self.json['animations'] if a.get('name') == name)
        out = {}
        maxt = 0.0
        for ch in anim['channels']:
            node = ch['target']['node']
            path = ch['target']['path']
            s = anim['samplers'][ch['sampler']]
            times = self.accessor(s['input']).ravel()
            values = self.accessor(s['output'])
            maxt = max(maxt, float(times[-1]))
            out[(node, path)] = (times, values, s.get('interpolation', 'LINEAR'))
        return out, maxt

    def global_pose(self, ch, t):
        locals_ = [self.local_at(i, ch, t) for i in range(len(self.nodes))]
        return self.globals(locals_)


def trs_matrix(t, q, s):
    x, y, z, w = q
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=np.float64)
    M = np.eye(4)
    M[:3, :3] = R @ np.diag(np.asarray(s, dtype=np.float64))
    M[:3, 3] = np.asarray(t, dtype=np.float64)
    return M

def mat_to_q(m):
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s; x = (m[2, 1] - m[1, 2]) / s; y = (m[0, 2] - m[2, 0]) / s; z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s; x = 0.25 * s; y = (m[0, 1] + m[1, 0]) / s; z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s; x = (m[0, 1] + m[1, 0]) / s; y = 0.25 * s; z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s; x = (m[0, 2] + m[2, 0]) / s; y = (m[1, 2] + m[2, 1]) / s; z = 0.25 * s
    return qnorm((x, y, z, w))

def qnorm(q):
    q = np.asarray(q, dtype=np.float64)
    l = np.linalg.norm(q)
    return q / l if l > 1e-12 else np.array([0.0, 0.0, 0.0, 1.0])

def qmul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return np.array([aw*bx+ax*bw+ay*bz-az*by, aw*by-ax*bz+ay*bw+az*bx,
                     aw*bz+ax*by-ay*bx+az*bw, aw*bw-ax*bx-ay*by-az*bz])

def qslerp(a, b, t):
    a = qnorm(a); b = qnorm(b)
    d = float(np.dot(a, b))
    if d < 0.0:
        b = -b; d = -d
    if d > 0.9995:
        return qnorm(a + (b - a) * t)
    th = math.acos(max(-1.0, min(1.0, d))); s = math.sin(th)
    return qnorm(a * math.sin((1.0 - t) * th) / s + b * math.sin(t * th) / s)

def sample_track(times, values, t, path, interp='LINEAR'):
    if t <= times[0]: return values[0].copy()
    if t >= times[-1]: return values[-1].copy()
    k = int(np.searchsorted(times, t) - 1)
    u = (t - times[k]) / (times[k+1] - times[k])
    if interp == 'STEP': return values[k].copy()
    if interp == 'CUBICSPLINE':
        v0 = values[2*k+1]; v1 = values[2*(k+1)+1]
        m0 = values[2*k+2] * (times[k+1] - times[k]); m1 = values[2*(k+1)] * (times[k+1] - times[k])
        u2 = u*u; u3 = u2*u
        return (2*u3-3*u2+1)*v0 + (u3-2*u2+u)*m0 + (-2*u3+3*u2)*v1 + (u3-u2)*m1
    if path == 'rotation': return qslerp(values[k], values[k+1], u)
    return values[k] * (1.0 - u) + values[k+1] * u

def rot_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]])

def rot_x(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0, 0.0], [0.0, c, -s, 0.0], [0.0, s, c, 0.0], [0.0, 0.0, 0.0, 1.0]])

def rot_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])

def pos(m):
    return m[:3, 3].copy()

def yaw_of(m):
    f = m[:3, 2]
    return math.atan2(f[0], f[2])

def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)

def ease_in_out(x):
    x = max(0.0, min(1.0, x))
    return 0.5 - 0.5 * math.cos(math.pi * x)
