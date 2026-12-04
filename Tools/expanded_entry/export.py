"""Build the UAL_Expanded entry pack (in-place and root-motion GLBs)."""

import os, math, copy, json, struct
from pathlib import Path
import numpy as np
from .glbkit import read_glb, mat_to_q, qnorm
from .entrygen import EntryGenerator, DURATION, FPS, REPO_ROOT, SOURCE_ASSET


def build_frames(gen, loop, travel, v_left):
    contacts, d, vleft, vr = gen.stance_specs(loop, travel, v_left)
    speed = contacts['left'][0]['speed']
    frames = []
    n = int(round(DURATION * FPS)) + 1
    for i in range(n):
        t = i / FPS
        loc, G = gen.build_frame(loop, t, contacts, d, vleft, vr)
        frames.append((t, loc))
    return frames, d, speed


def displacement(frames, d, speed):
    """Root travel for the root-motion variant.

    The root integrates the same body-speed curve the planted feet use, so a world-space
    sole never moves during a stance and the last frame leaves the clip on the loop speed.
    """
    return [d * speed.travel(t) for t, _ in frames]


def add_accessor(gg, bin_out, vals, typ, comp):
    while len(bin_out) % 4: bin_out.append(0)
    off = len(bin_out)
    for v in vals:
        if comp == 1: bin_out.extend(struct.pack('<f', float(v)))
        else: bin_out.extend(struct.pack('<' + 'f' * comp, *[float(x) for x in v]))
    while len(bin_out) % 4: bin_out.append(0)
    bv = len(gg['bufferViews'])
    gg['bufferViews'].append({'buffer': 0, 'byteOffset': off, 'byteLength': len(bin_out) - off})
    acc = len(gg['accessors'])
    a = {'bufferView': bv, 'componentType': 5126, 'count': len(vals), 'type': typ}
    if typ == 'SCALAR': a['min'] = [min(vals)]; a['max'] = [max(vals)]
    gg['accessors'].append(a)
    return acc


def write_glb(path, clips, rm=False):
    """clips: list of (name, frames, d, speed)."""
    g, bin_src = read_glb(str(SOURCE_ASSET))
    gg = copy.deepcopy(g)
    bin_out = bytearray(bin_src)
    n = len(clips[0][1])
    times = [i / FPS for i in range(n)]
    time_acc = add_accessor(gg, bin_out, times, 'SCALAR', 1)
    animations = []
    root_i = next(i for i, node in enumerate(gg['nodes']) if node.get('name') == 'root')
    joints = gg['skins'][0]['joints']
    for name, frames, d, speed in clips:
        disp = displacement(frames, d, speed) if rm else [np.zeros(3)] * n
        anim = {'name': name, 'samplers': [], 'channels': []}
        # Every joint gets translation, rotation and scale so the runtime never
        # inherits a stale channel from another clip.
        for joint in joints:
            trans = []; rots = []; scales = []
            for fi, (t, loc) in enumerate(frames):
                L = loc.get(joint, np.eye(4))
                T = L[:3, 3].copy()
                if joint == root_i:
                    T = np.asarray(disp[fi], dtype=np.float64)
                R = L[:3, :3]
                # Normalize the basis to a pure rotation.
                sx = np.linalg.norm(R[:, 0]); sy = np.linalg.norm(R[:, 1]); sz = np.linalg.norm(R[:, 2])
                M = np.eye(4); M[:3, :3] = R / np.array([sx, sy, sz])
                q = qnorm(mat_to_q(M))
                trans.append(T); rots.append(q); scales.append((sx, sy, sz))
            for track_path, vals, typ, comp in [('translation', trans, 'VEC3', 3),
                                                 ('rotation', rots, 'VEC4', 4),
                                                 ('scale', scales, 'VEC3', 3)]:
                acc = add_accessor(gg, bin_out, vals, typ, comp)
                anim['samplers'].append({'input': time_acc, 'output': acc, 'interpolation': 'LINEAR'})
                anim['channels'].append({'sampler': len(anim['samplers']) - 1, 'target': {'node': joint, 'path': track_path}})
        animations.append(anim)
    gg['animations'] = animations
    gg['buffers'][0]['byteLength'] = len(bin_out)
    js = json.dumps(gg, separators=(',', ':')).encode('utf-8')
    while len(js) % 4: js += b' '
    bout = bytes(bin_out)
    while len(bout) % 4: bout += b'\x00'
    total = 12 + 8 + len(js) + 8 + len(bout)
    glb = bytearray()
    glb.extend(struct.pack('<III', 0x46546C67, 2, total))
    glb.extend(struct.pack('<II', len(js), 0x4E4F534A)); glb.extend(js)
    glb.extend(struct.pack('<II', len(bout), 0x004E4942)); glb.extend(bout)
    if os.path.dirname(path): os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, 'wb').write(glb)
    print('wrote', path, len(glb), 'bytes')


def main():
    gen = EntryGenerator()
    specs = [
        ('Jog_Fwd_Enter', 'Jog_Fwd_Loop', 0.0, 0.80),
        ('Jog_Fwd_L_Enter', 'Jog_Fwd_L_Loop', math.radians(45.0), 0.80),
        ('Jog_Fwd_R_Enter', 'Jog_Fwd_R_Loop', math.radians(-45.0), 0.62),
    ]
    clips = []
    for name, loop, travel, v_left in specs:
        frames, d, speed = build_frames(gen, loop, travel, v_left)
        print('%s: push entry %.2f m/s, end %.2f m/s, peak %.1f m/s^2'
              % (name, speed.b, speed.v_end, speed.slope))
        clips.append((name, frames, d, speed))
    outdir = Path(os.environ.get('OUT_DIR', str(REPO_ROOT / 'Demo' / 'Assets' / 'AiExpandedAssets')))
    write_glb(str(outdir / 'UAL_Expanded.glb'), clips, rm=False)
    write_glb(str(outdir / 'UAL_Expanded_RM.glb'), clips, rm=True)


if __name__ == '__main__':
    main()
