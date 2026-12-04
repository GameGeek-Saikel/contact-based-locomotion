'''Orthographic pose sheets for the expanded jog entry clips.

The sheets render the skinned mannequin from the views an animator checks
(front, left side, top) plus a three-quarter view, overlay the leg skeleton and
the sole landmarks, and composite consecutive frames as onion skin. A numeric
report prints the leg and foot invariants that the sheets are meant to show.

Usage:
    python Tools/expanded_entry/preview.py --clip Jog_Fwd_Enter --frames 0,8,16,24,32
    python Tools/expanded_entry/preview.py --clip Jog_Fwd_L_Enter --onion 0,20,40 --views q45,left
    python Tools/expanded_entry/preview.py --clip Jog_Fwd_Enter --strip 0-54:3 --views left
    python Tools/expanded_entry/preview.py --clip Jog_Fwd_Enter --report
'''

import argparse
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from expanded_entry.glbkit import Glb, yaw_of  # noqa: E402
from expanded_entry.ik import ANKLE, BALL, BALLJ, HEEL, TOE  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ASSET = REPO_ROOT / 'Demo' / 'Assets' / 'AiExpandedAssets' / 'UAL_Expanded.glb'
SCREENSHOTS = REPO_ROOT / 'Tools' / 'Docs' / 'screenshots'

BACKGROUND = (246, 246, 244)
MESH_MAIN = (214, 208, 198)
BONE = {
    'hip': (30, 30, 34),
    'thigh': (52, 96, 168),
    'calf': (34, 129, 106),
    'foot': (196, 96, 24),
    'ball': (196, 44, 44),
    'spine': (30, 30, 34),
    'arm': (130, 130, 136),
}
FOOT_COLOR = {'l': (0, 150, 190), 'r': (222, 120, 0)}

VIEWS = {
    'front': (0.0, 4.0),
    'back': (180.0, 4.0),
    'left': (90.0, 4.0),
    'right': (-90.0, 4.0),
    'top': (0.0, 89.0),
    'q45': (45.0, 12.0),
    'q-45': (-45.0, 12.0),
}


def load_font(size=18, bold=False):
    names = ['segoeuib.ttf' if bold else 'segoeui.ttf', 'arialbd.ttf' if bold else 'arial.ttf']
    for name in names:
        for base in ('C:/Windows/Fonts/', '/usr/share/fonts/truetype/dejavu/'):
            path = Path(base) / name
            if path.exists():
                return ImageFont.truetype(str(path), size)
    return ImageFont.load_default()


class Skin:
    '''Skinned triangle mesh of one glTF asset.'''

    def __init__(self, path):
        self.path = str(path)
        self.g = Glb(self.path)
        data = self.g.json
        skin = data['skins'][0]
        self.joints = list(skin['joints'])
        ibm = self.g.accessor(skin['inverseBindMatrices']).reshape(-1, 4, 4).transpose(0, 2, 1)
        self.ibm = np.ascontiguousarray(ibm)
        positions = []
        indices = []
        joint_idx = []
        weights = []
        offset = 0
        for node in data['nodes']:
            if node.get('mesh') is None:
                continue
            for prim in data['meshes'][node['mesh']]['primitives']:
                attrs = prim['attributes']
                pos = self.g.accessor(attrs['POSITION'])[:, :3]
                j4 = self.g.accessor(attrs['JOINTS_0'])[:, :4].astype(np.int64)
                w4 = self.g.accessor(attrs['WEIGHTS_0'])[:, :4].astype(np.float64)
                tri = self.g.accessor(prim['indices']).astype(np.int64).ravel().reshape(-1, 3)
                positions.append(pos)
                joint_idx.append(j4)
                weights.append(w4)
                indices.append(tri + offset)
                offset += len(pos)
        self.pos = np.concatenate(positions)
        self.joints_idx = np.concatenate(joint_idx)
        self.weights = np.concatenate(weights)
        self.tris = np.concatenate(indices)
        self.rest_R = {name: self.g.rest_global[i][:3, :3] for name, i in self.g.index.items()}

    def skin(self, G):
        mats = np.stack([G[node] @ self.ibm[k] for k, node in enumerate(self.joints)])
        out = np.zeros_like(self.pos)
        for slot in range(4):
            j = self.joints_idx[:, slot]
            w = self.weights[:, slot]
            R = mats[j, :3, :3]
            t = mats[j, :3, 3]
            out += w[:, None] * (np.einsum('vij,vj->vi', R, self.pos) + t)
        return out


class ClipSource:
    '''Global poses sampled from one clip of the asset.'''

    def __init__(self, glb, clip):
        self.channels, self.duration = glb.channels(clip)
        self.name = clip
        self.glb = glb

    def pose(self, frame):
        t = min(frame / 60.0, self.duration)
        return self.glb.global_pose(self.channels, t), t


class FramesSource:
    '''Global poses already evaluated at 60 Hz.'''

    def __init__(self, poses, glb, name):
        self.poses = poses
        self.glb = glb
        self.name = name
        self.duration = (len(poses) - 1) / 60.0

    def pose(self, frame):
        frame = max(0, min(len(self.poses) - 1, int(frame)))
        return self.poses[frame], frame / 60.0


class Camera:
    '''Orthographic camera looking at a fixed point.'''

    def __init__(self, name, width, height, center=(0.0, 0.92, 0.0), half_height=1.05):
        azimuth, elevation = VIEWS.get(name, (0.0, 4.0))
        self.name = name
        self.width = width
        self.height = height
        self.center = np.asarray(center, dtype=np.float64)
        az = math.radians(azimuth)
        el = math.radians(elevation)
        direction = np.array([math.sin(az) * math.cos(el), math.sin(el), math.cos(az) * math.cos(el)])
        self.eye = self.center + direction * 8.0
        self.forward = -direction
        world_up = np.array([0.0, 1.0, 0.0])
        if abs(np.dot(self.forward, world_up)) > 0.98:
            world_up = np.array([0.0, 0.0, 1.0])
        right = np.cross(self.forward, world_up)
        right /= np.linalg.norm(right)
        up = np.cross(right, self.forward)
        self.right = right
        self.up = up
        self.ppu = height / (2.0 * half_height)

    def project(self, points):
        rel = np.asarray(points, dtype=np.float64) - self.eye
        x = rel @ self.right
        y = rel @ self.up
        z = rel @ self.forward
        sx = self.width * 0.5 + x * self.ppu
        sy = self.height * 0.5 - y * self.ppu
        return np.stack([sx, sy], axis=-1), z

    def ground_segments(self, extent=2.0, step=0.25):
        lines = []
        for value in np.arange(-extent, extent + 1e-6, step):
            lines.append([(value, 0.0, -extent), (value, 0.0, extent)])
            lines.append([(-extent, 0.0, value), (extent, 0.0, value)])
        return lines


def shade_colors(vertices, tris, base, light):
    a = vertices[tris[:, 0]]
    b = vertices[tris[:, 1]]
    c = vertices[tris[:, 2]]
    normal = np.cross(b - a, c - a)
    length = np.linalg.norm(normal, axis=1)
    good = length > 1e-12
    normal[good] /= length[good, None]
    diffuse = np.clip(np.abs(normal @ light), 0.0, 1.0)
    brightness = 0.5 + 0.5 * diffuse
    colors = np.clip(base[None, :] * brightness[:, None], 0, 255)
    return colors, good


def draw_ground(draw, camera):
    for a, b in camera.ground_segments():
        pa, _ = camera.project([a])
        pb, _ = camera.project([b])
        draw.line([tuple(pa[0]), tuple(pb[0])], fill=(208, 210, 205), width=1)


def draw_mesh(draw, camera, vertices, tris, colors, good, alpha=255):
    '''Paint the triangles back to front with a painter's algorithm.'''
    pts, z = camera.project(vertices)
    depth = z[tris].mean(axis=1)
    order = np.argsort(-depth)
    for i in order:
        if not good[i]:
            continue
        t = tris[i]
        color = tuple(int(v) for v in colors[i]) + (alpha,)
        draw.polygon([tuple(pts[t[0]]), tuple(pts[t[1]]), tuple(pts[t[2]])], fill=color, outline=color)


def mesh_layer(size, camera, vertices, tris, color, supersample=1):
    '''Opaque silhouette of one frame, used for onion-skin compositing.'''
    layer = Image.new('RGBA', size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer, 'RGBA')
    pts, z = camera.project(vertices)
    depth = z[tris].mean(axis=1)
    order = np.argsort(-depth)
    fill = tuple(color) + (255,)
    for tri in tris[order]:
        draw.polygon([tuple(pts[tri[0]]), tuple(pts[tri[1]]), tuple(pts[tri[2]])], fill=fill)
    return layer


def draw_bone(draw, camera, a, b, color, width=3):
    pa, _ = camera.project([a])
    pb, _ = camera.project([b])
    draw.line([tuple(pa[0]), tuple(pb[0])], fill=color, width=width)
    for p in (pa[0], pb[0]):
        r = width * 0.9
        draw.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=color)


def draw_skeleton(draw, camera, pose, idx, width=3, alpha=255):
    def p(name):
        return pose[idx[name]][:3, 3]

    def c(color):
        return tuple(color) + (alpha,)

    for side in 'lr':
        draw_bone(draw, camera, p('pelvis'), p('thigh_' + side), c(BONE['hip']), width)
        draw_bone(draw, camera, p('thigh_' + side), p('calf_' + side), c(BONE['thigh']), width)
        draw_bone(draw, camera, p('calf_' + side), p('foot_' + side), c(BONE['calf']), width)
        draw_bone(draw, camera, p('foot_' + side), p('ball_' + side), c(BONE['foot']), width)
        draw_bone(draw, camera, p('ball_' + side), p('ball_leaf_' + side), c(BONE['ball']), width)
    draw_bone(draw, camera, p('pelvis'), p('spine_03'), c(BONE['spine']), width)
    draw_bone(draw, camera, p('neck_01'), p('Head'), c(BONE['spine']), width)
    for side in 'lr':
        draw_bone(draw, camera, p('clavicle_' + side), p('upperarm_' + side), c(BONE['arm']), width - 1)
        draw_bone(draw, camera, p('upperarm_' + side), p('lowerarm_' + side), c(BONE['arm']), width - 1)
        draw_bone(draw, camera, p('lowerarm_' + side), p('hand_' + side), c(BONE['arm']), width - 1)


def sole_points(pose, rest_R, idx, side):
    A = pose[idx['foot_' + side]][:3, 3]
    Ef = pose[idx['foot_' + side]][:3, :3] @ rest_R['foot_' + side].T
    Eb = pose[idx['ball_' + side]][:3, :3] @ rest_R['ball_' + side].T
    Bhead = A + Ef @ (BALLJ[side] - ANKLE[side])
    heel = A + Ef @ (HEEL[side] - ANKLE[side])
    ball = Bhead + Eb @ (BALL[side] - BALLJ[side])
    toe = Bhead + Eb @ (TOE[side] - BALLJ[side])
    return heel, ball, toe


def draw_soles(draw, camera, pose, rest_R, idx, radius=4, alpha=255):
    for side in 'lr':
        heel, ball, toe = sole_points(pose, rest_R, idx, side)
        pts, _ = camera.project([heel, ball, toe])
        color = FOOT_COLOR[side]
        draw.line([tuple(pts[0]), tuple(pts[1])], fill=color + (alpha,), width=2)
        draw.line([tuple(pts[1]), tuple(pts[2])], fill=color + (int(alpha * 0.6),), width=1)
        for k, p in enumerate(pts):
            r = radius if k < 2 else radius - 1
            draw.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=color + (alpha,),
                         outline=(255, 255, 255, min(255, alpha + 40)), width=1)


def body_frame(pose, idx):
    '''Character forward, left and up axes on the ground plane.'''
    yaw = yaw_of(pose[idx['pelvis']])
    forward = np.array([math.sin(yaw), 0.0, math.cos(yaw)])
    left = np.array([math.cos(yaw), 0.0, -math.sin(yaw)])
    return forward, left, np.array([0.0, 1.0, 0.0])


def foot_metrics(pose, rest_R, idx, side):
    forward, left, up = body_frame(pose, idx)
    A = pose[idx['foot_' + side]][:3, 3]
    Ef = pose[idx['foot_' + side]][:3, :3] @ rest_R['foot_' + side].T
    heel, ball, toe = sole_points(pose, rest_R, idx, side)
    direction = Ef @ np.array([0.0, 0.0, 1.0])
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -direction[1]))))
    yaw = math.degrees(math.atan2(float(direction @ left), float(direction @ forward)))
    return {
        'ankle': A, 'heel': heel, 'ball': ball, 'toe': toe, 'Ef': Ef,
        'pitch': pitch, 'yaw': yaw,
        'lateral': float((heel + ball + toe) @ left / 3.0),
        'forward': float((heel + ball + toe) @ forward / 3.0),
        'lowest': float(min(heel[1], ball[1], toe[1])),
    }


def knee_flexion(H, K, A):
    d1 = (K - H) / np.linalg.norm(K - H)
    d2 = (A - K) / np.linalg.norm(A - K)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(d1, d2))))))


def report(skin, source):
    idx = skin.g.index
    print('%s  frames %d  duration %.3fs' % (source.name, int(round(source.duration * 60)) + 1, source.duration))
    print(' f    t   LkneeLat LankleLat LkneeF LankleF LkneeDeg Lpitch LyawF Lheel Lball Ltoe | '
          'RkneeLat RankleLat RkneeF RankleF RkneeDeg Rpitch RyawF Rheel Rball Rtoe')
    count = int(round(source.duration * 60)) + 1
    for frame in range(count):
        pose, t = source.pose(frame)
        forward, left, up = body_frame(pose, idx)
        row = ['%3d %5.3f' % (frame, t)]
        for side in 'lr':
            m = foot_metrics(pose, skin.rest_R, idx, side)
            H = pose[idx['thigh_' + side]][:3, 3]
            K = pose[idx['calf_' + side]][:3, 3]
            A = m['ankle']
            row.append('%6.3f %7.3f %7.3f %6.3f %7.1f %6.1f %6.1f %5.3f %5.3f %5.3f' % (
                (K - H) @ left, (A - H) @ left, (K - H) @ forward, (A - H) @ forward,
                knee_flexion(H, K, A), m['pitch'], m['yaw'], m['heel'][1], m['ball'][1], m['toe'][1]))
        print(' '.join(row))


def render_pose(skin, source, frame, view, width=420, height=560, supersample=2):
    pose, t = source.pose(frame)
    skinned = skin.skin(pose)
    w = width * supersample
    h = height * supersample
    camera = Camera(view, w, h)
    image = Image.new('RGBA', (w, h), BACKGROUND + (255,))
    draw = ImageDraw.Draw(image, 'RGBA')
    draw_ground(draw, camera)
    light = (-camera.forward * 0.7 + camera.up * 0.7 + camera.right * 0.25)
    light /= np.linalg.norm(light)
    colors, good = shade_colors(skinned, skin.tris, np.array(MESH_MAIN, dtype=np.float64), light)
    draw_mesh(draw, camera, skinned, skin.tris, colors, good)
    draw_skeleton(draw, camera, pose, skin.g.index, width=3 * supersample)
    draw_soles(draw, camera, pose, skin.rest_R, skin.g.index, radius=2.2 * supersample)
    return image.convert('RGB').resize((width, height), Image.LANCZOS), t


def render_onion(skin, source, frames, view, width=420, height=560, supersample=2):
    w = width * supersample
    h = height * supersample
    camera = Camera(view, w, h)
    image = Image.new('RGBA', (w, h), BACKGROUND + (255,))
    draw = ImageDraw.Draw(image, 'RGBA')
    draw_ground(draw, camera)
    last = len(frames) - 1
    for order, frame in enumerate(frames):
        pose, _ = source.pose(frame)
        skinned = skin.skin(pose)
        share = order / max(1, last)
        tint = (int(40 + 170 * share), int(90 - 30 * share), int(205 - 160 * share))
        if order == last:
            light = (-camera.forward * 0.7 + camera.up * 0.7 + camera.right * 0.25)
            light /= np.linalg.norm(light)
            colors, good = shade_colors(skinned, skin.tris, np.array(MESH_MAIN, dtype=np.float64), light)
            draw_mesh(draw, camera, skinned, skin.tris, colors, good)
            draw_skeleton(draw, camera, pose, skin.g.index, width=3 * supersample)
            draw_soles(draw, camera, pose, skin.rest_R, skin.g.index, radius=2.2 * supersample)
            continue
        layer = mesh_layer((w, h), camera, skinned, skin.tris, tint)
        alpha = 42 if abs(share - 0.5) > 0.3 else 62
        layer.putalpha(layer.getchannel('A').point(lambda v: v * alpha // 255))
        image.alpha_composite(layer)
        draw_skeleton(draw, camera, pose, skin.g.index, width=2 * supersample, alpha=110)
    return image.convert('RGB').resize((width, height), Image.LANCZOS)


def label_panel(image, text, sub=''):
    header = 34
    canvas = Image.new('RGB', (image.width, image.height + header), (255, 255, 255))
    canvas.paste(image, (0, header))
    draw = ImageDraw.Draw(canvas)
    draw.text((8, 5), text, font=load_font(18, True), fill=(24, 24, 28))
    if sub:
        draw.text((canvas.width - 8 - draw.textlength(sub, font=load_font(15)), 8), sub,
                  font=load_font(15), fill=(96, 96, 102))
    draw.line([(0, header - 1), (canvas.width, header - 1)], fill=(220, 220, 218))
    return canvas


def mosaic(panels, columns, title, out):
    '''Tile a flat list of labelled panels into a grid.'''
    cell_w = panels[0].width
    cell_h = panels[0].height
    rows = (len(panels) + columns - 1) // columns
    title_h = 46
    canvas = Image.new('RGB', (cell_w * columns, title_h + cell_h * rows), (255, 255, 255))
    draw = ImageDraw.Draw(canvas)
    draw.text((12, 8), title, font=load_font(24, True), fill=(20, 20, 24))
    for index, panel in enumerate(panels):
        r, c = divmod(index, columns)
        x = c * cell_w
        y = title_h + r * cell_h
        canvas.paste(panel, (x, y))
        draw.rectangle([x, y, x + cell_w - 1, y + cell_h - 1], outline=(228, 228, 226))
    canvas.save(out)
    print('wrote', out, canvas.size)


def sheet(skin, source, frames, views, out):
    panels = []
    for frame in frames:
        for view in views:
            image, t = render_pose(skin, source, frame, view)
            panels.append(label_panel(image, view, 'f%02d %.3fs' % (frame, t)))
    mosaic(panels, len(views), '%s  %s' % (Path(skin.path).name, source.name), out)


def strip(skin, source, frames, view, out, columns=5):
    panels = []
    for frame in frames:
        image, t = render_pose(skin, source, frame, view, width=320, height=430)
        panels.append(label_panel(image, view, 'f%02d' % frame))
    mosaic(panels, columns, '%s  %s  %s strip' % (Path(skin.path).name, source.name, view), out)


def onion_sheet(skin, source, moments, views, out, before=3, after=3):
    panels = []
    for moment in moments:
        for view in views:
            frames = list(range(moment - before, moment + after + 1))
            image = render_onion(skin, source, frames, view)
            panels.append(label_panel(image, '%s onion' % view, 'f%02d-%02d' % (frames[0], frames[-1])))
    mosaic(panels, len(views), '%s  %s  onion skin' % (Path(skin.path).name, source.name), out)


def generated_source(clip):
    from expanded_entry.entrygen import EntryGenerator
    from expanded_entry.export import build_frames
    specs = {
        'Jog_Fwd_Enter': ('Jog_Fwd_Loop', 0.0, 0.80),
        'Jog_Fwd_L_Enter': ('Jog_Fwd_L_Loop', math.radians(45.0), 0.80),
        'Jog_Fwd_R_Enter': ('Jog_Fwd_R_Loop', math.radians(-45.0), 0.62),
    }
    gen = EntryGenerator()
    loop, travel, v_left = specs[clip]
    frames, _, _ = build_frames(gen, loop, travel, v_left)
    poses = [gen.forward_pose(local) for _, local in frames]
    return FramesSource(poses, gen.g, clip)


def parse_frames(text):
    frames = []
    for part in text.split(','):
        part = part.strip()
        if not part:
            continue
        if '-' in part:
            values = part.split('-')
            step = int(values[1].split(':')[1]) if ':' in values[1] else 1
            end = int(values[1].split(':')[0])
            frames.extend(range(int(values[0]), end + 1, step))
        else:
            frames.append(int(part))
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset', default=str(DEFAULT_ASSET))
    parser.add_argument('--clip', default='Jog_Fwd_Enter')
    parser.add_argument('--generated', action='store_true', help='build the clip in memory instead of reading the GLB')
    parser.add_argument('--frames', default='0,8,16,24,32,40')
    parser.add_argument('--strip', default='', help='frame list or range F0-F1:STEP for one view')
    parser.add_argument('--views', default='front,left,top,q45')
    parser.add_argument('--onion', default='')
    parser.add_argument('--before', type=int, default=3)
    parser.add_argument('--after', type=int, default=3)
    parser.add_argument('--columns', type=int, default=5)
    parser.add_argument('--report', action='store_true')
    parser.add_argument('--out', default='')
    args = parser.parse_args()
    views = [v for v in args.views.split(',') if v.strip()]
    if args.generated:
        skin = Skin(str(Path(__file__).resolve().parents[2] / 'Demo' / 'Assets' / 'UniversalAnimationLibrary' / 'UAL1.glb'))
        source = generated_source(args.clip)
    else:
        skin = Skin(args.asset)
        source = ClipSource(skin.g, args.clip)
    if args.report:
        report(skin, source)
        return
    if args.strip:
        frames = parse_frames(args.strip)
        out = args.out or str(SCREENSHOTS / ('strip-%s-%s.png' % (args.clip, views[0])))
        strip(skin, source, frames, views[0], out, args.columns)
        return
    if args.onion:
        moments = parse_frames(args.onion)
        out = args.out or str(SCREENSHOTS / ('onion-%s.png' % args.clip))
        onion_sheet(skin, source, moments, views, out, args.before, args.after)
        return
    frames = parse_frames(args.frames)
    out = args.out or str(SCREENSHOTS / ('poses-%s.png' % args.clip))
    sheet(skin, source, frames, views, out)


if __name__ == '__main__':
    main()
