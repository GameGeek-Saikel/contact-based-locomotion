import os, math
from pathlib import Path
import numpy as np
from .glbkit import (Glb, trs_matrix, mat_to_q, qnorm, qslerp, rot_x, rot_y, rot_z,
                     yaw_of, smoothstep)
from .ik import (ANKLE, BALLJ, BALL, HEEL, lowest_sole, two_bone_ik)

FPS = 60
DURATION = 0.9
# CBL Parameter Studio's timeline runs at 30 Hz. These are its frame boundaries.
EARLY_END = 14.0 / 60.0   # 0.2333 s: the right foot of the first step lifts.
PUSH_START = 15.5 / 30.0  # 0.5167 s: the right push plants.
PUSH_END = 19.0 / 30.0    # 0.6333 s: the right push leaves the ground.
# The left support used to stay down to 0.6 s, but the leg was already straight from
# 0.55 s and the builder stretched it. It lifts two timeline frames early instead.
LEFT_LIFT = 16.0 / 30.0   # 0.5333 s
# Heel-up at the left lift. Rolling onto the ball raises the ankle and buys the reach
# the faster push needs without moving the body.
LEFT_TOE_OFF_DEG = 30.0
# Loop ground speed measured by CBL Parameter Studio (analysis read-out), m/s.
LOOP_SPEED = {
    'Jog_Fwd_Loop': 5.944,
    'Jog_Fwd_L_Loop': 5.244,
    'Jog_Fwd_R_Loop': 5.244,
}


class EntrySpeed:
    """Monotone body speed of one entry, m/s.

    One continuous curve owns the clip: the opening double support ramps up, the middle
    eases to the push entry speed, and the push accelerates on one slope to the loop
    speed. Every planted foot integrates this curve, so neither stance slides and the last
    contact hands the loop exactly its own speed.
    """

    def __init__(self, a, b, v_end, t_push, t_end, early_end):
        self.a = float(a)
        self.b = float(b)
        self.v_end = float(v_end)
        self.t_push = float(t_push)
        self.t_end = float(t_end)
        self.early_end = float(early_end)
        self.slope = (self.v_end - self.b) / max(1e-6, self.t_end - self.t_push)

    def speed(self, t):
        if t <= 0.0:
            return 0.0
        if t < self.early_end:
            return self.a * t / self.early_end
        if t < self.t_push:
            u = (t - self.early_end) / max(1e-9, self.t_push - self.early_end)
            return self.a + (self.b - self.a) * smoothstep(u)
        return min(self.v_end, self.b + self.slope * (t - self.t_push))

    def travel(self, t):
        """Body distance from the start, m. A planted foot moves back by this."""
        if t <= 0.0:
            return 0.0
        if t < self.early_end:
            return self.a * t * t / (2.0 * self.early_end)
        first = self.a * self.early_end * 0.5
        if t < self.t_push:
            span = self.t_push - self.early_end
            u = (t - self.early_end) / span
            # Integral of smoothstep(u) over the segment, times the segment span.
            return first + self.a * (t - self.early_end) + (self.b - self.a) * span * (u ** 3 - 0.5 * u ** 4)
        mid = first + self.a * (self.t_push - self.early_end) + (self.b - self.a) * (self.t_push - self.early_end) * 0.5
        if t <= self.t_end:
            u = t - self.t_push
            return mid + self.b * u + 0.5 * self.slope * u * u
        return (mid + self.b * (self.t_end - self.t_push)
                + 0.5 * self.slope * (self.t_end - self.t_push) ** 2
                + self.v_end * (t - self.t_end))

REPO_ROOT = Path(__file__).resolve().parents[2]
SOURCE_ASSET = REPO_ROOT / 'Demo' / 'Assets' / 'UniversalAnimationLibrary' / 'UAL1.glb'


def rot3(m):
    return m[:3, :3]


def q_of_R(R):
    m = np.eye(4); m[:3, :3] = R
    return mat_to_q(m)


def R_of_q(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def slerp_R(A, B, u):
    return R_of_q(qslerp(q_of_R(A), q_of_R(B), u))


def matrix_blend(A, B, k):
    T = A[:3, 3] * (1.0 - k) + B[:3, 3] * k
    R = slerp_R(A[:3, :3], B[:3, :3], k)
    sa = np.linalg.norm(A[:3, :3], axis=0); sb = np.linalg.norm(B[:3, :3], axis=0)
    return trs_matrix(T, q_of_R(R), sa * (1.0 - k) + sb * k)


def yaw_pitch(E):
    yaw = math.atan2(E[0, 2], E[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, -E[1, 2])))
    return yaw, pitch


def foot_rotation(yaw, pitch=0.0):
    # Positive pitch is heel-up / toe-down. The ball sole remains the pivot.
    return rot_y(yaw)[:3, :3] @ rot_x(pitch)[:3, :3]


class EntryGenerator:
    def __init__(self):
        self.g = Glb(str(SOURCE_ASSET))
        self.sprint, self.sprint_dur = self.g.channels('Sprint_Enter')
        self.idle, self.idle_dur = self.g.channels('Idle_Loop')
        self.loop_names = ['Jog_Fwd_Loop', 'Jog_Fwd_L_Loop', 'Jog_Fwd_R_Loop']
        self.loops = {n: self.g.channels(n) for n in self.loop_names}
        self.idx = self.g.index
        self.rest = self.g.rest_global
        self.rest_R = {n: self.rest[i][:3, :3] for n, i in self.idx.items()}
        self.idle0 = self.g.global_pose(self.idle, 0.0)
        self.idle_ball = {s: self.ball_contact(self.idle0, s) for s in 'lr'}
        self.idle_foot = {s: self.foot_orient(self.idle0, s) for s in 'lr'}
        self.L1 = np.linalg.norm(self.rest[self.idx['calf_l']][:3, 3] - self.rest[self.idx['thigh_l']][:3, 3])
        self.L2 = np.linalg.norm(self.rest[self.idx['foot_l']][:3, 3] - self.rest[self.idx['calf_l']][:3, 3])
        self.swing_clearance = 0.050
        self.knee_dir = {}

    def foot_orient(self, G, side):
        ft = G[self.idx['foot_' + side]][:3, :3] @ self.rest_R['foot_' + side].T
        ba = G[self.idx['ball_' + side]][:3, :3] @ self.rest_R['ball_' + side].T
        return ft, ba

    def ball_contact(self, G, side):
        A = G[self.idx['foot_' + side]][:3, 3]
        Ef, Eb = self.foot_orient(G, side)
        Bhead = A + Ef @ (BALLJ[side] - ANKLE[side])
        return Bhead + Eb @ (BALL[side] - BALLJ[side])

    def lengths(self, G, side):
        H = G[self.idx['thigh_' + side]][:3, 3]
        K = G[self.idx['calf_' + side]][:3, 3]
        A = G[self.idx['foot_' + side]][:3, 3]
        return float(np.linalg.norm(K - H)), float(np.linalg.norm(A - K))

    def left_reach_limit(self, loop_name, t, d, yaw, pitch):
        """Largest backward ball travel the left leg still reaches at t, m."""
        G = self.base_pose(loop_name, t)
        hip = G[self.idx['thigh_l']][:3, 3]
        Ef = foot_rotation(yaw, pitch)
        Eb = foot_rotation(yaw, 0.0)
        ball0 = self.idle_ball['l'].copy()
        limit = 0.0
        for travel in np.arange(0.0, 0.95, 0.0025):
            B = ball0 - d * travel
            B[1] = 0.004
            Bhead = B - Eb @ (BALL['l'] - BALLJ['l'])
            A = Bhead - Ef @ (BALLJ['l'] - ANKLE['l'])
            if np.linalg.norm(A - hip) <= 0.985 * (self.L1 + self.L2):
                limit = float(travel)
            else:
                break
        return limit

    def solve_entry_speed(self, loop_name, d, v_left):
        """Solve the body-speed curve that hands the loop its own ground speed.

        The left foot must stay inside its reach until it lifts, and the push must end on
        the loop speed. The push entry speed is the one value that satisfies both, so it is
        bisected on the left travel at LEFT_LIFT. A heel-up at the lift raises the ankle and
        is what makes the faster push reachable without moving the body.
        """
        v_end = LOOP_SPEED[loop_name]
        s1 = v_left * (0.24 - 0.10)
        a = 2.0 * s1 / EARLY_END
        lift_pose = self.base_pose(loop_name, LEFT_LIFT)
        yaw = yaw_of(lift_pose[self.idx['pelvis']]) + math.radians(7.0)
        limit = self.left_reach_limit(loop_name, LEFT_LIFT, d, yaw, math.radians(LEFT_TOE_OFF_DEG))
        target = 0.97 * limit
        span = PUSH_END - PUSH_START

        def left_total(b):
            slope = (v_end - b) / span
            reach = LEFT_LIFT - PUSH_START
            return (a * EARLY_END / 2.0
                    + (a + b) / 2.0 * (PUSH_START - EARLY_END)
                    + b * reach + 0.5 * slope * reach * reach)

        lo, hi = 0.0, v_end - 1e-4
        if left_total(hi) < target:
            b = hi
        else:
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                if left_total(mid) < target:
                    lo = mid
                else:
                    hi = mid
            b = 0.5 * (lo + hi)
        return EntrySpeed(a, b, v_end, PUSH_START, PUSH_END, EARLY_END)

    def base_pose(self, loop_name, t):
        loop_ch, loop_dur = self.loops[loop_name]
        src_t = min(t / DURATION * self.sprint_dur, self.sprint_dur)
        src = self.g.global_pose(self.sprint, src_t)
        w_idle = 1.0 - smoothstep(t / 0.06)
        if w_idle > 0.0:
            src = [matrix_blend(a, b, w_idle) for a, b in zip(src, self.idle0)]
        loop_t = t / DURATION * loop_dur
        # The final frame is the loop's frame 0, not the last key of the loop: the forward
        # loop's first and last keys differ by a few millimetres in the fingers.
        if loop_t >= loop_dur - 1e-6:
            loop_t = 0.0
        loop = self.g.global_pose(loop_ch, loop_t)
        if loop_name != 'Jog_Fwd_Loop':
            loop0 = self.g.global_pose(loop_ch, 0.0)
            target_yaw = yaw_of(loop0[self.idx['pelvis']])
            src_yaw = yaw_of(src[self.idx['pelvis']])
            turn = smoothstep(t / 0.55)
            extra = turn * (target_yaw - src_yaw)
            src = [rot_y(extra) @ M for M in src]
        k = smoothstep(max(0.0, (t - 0.70) / 0.20))
        out = [matrix_blend(a, b, k) for a, b in zip(src, loop)]
        # Weight shift over the long left support. The right turn needs a larger
        # shift because the left foot is on the outside of the turn.
        if loop_name == 'Jog_Fwd_R_Loop':
            amount = 0.080 * smoothstep(t / 0.18) * (1.0 - smoothstep((t - 0.55) / 0.25))
        elif loop_name == 'Jog_Fwd_L_Loop':
            amount = 0.015 * smoothstep(t / 0.18) * (1.0 - smoothstep((t - 0.55) / 0.25))
        else:
            amount = 0.0
        if amount > 0.0:
            yaw = yaw_of(out[self.idx['pelvis']])
            shift = rot_y(yaw)[:3, :3] @ np.array([amount, 0.0, 0.0])
            for i, n in enumerate(self.g.names):
                if n in ('Armature', 'root', 'Mannequin'): continue
                out[i] = out[i].copy()
                out[i][:3, 3] += shift
        return out

    def stance_specs(self, loop_name, travel_yaw, v_left=0.80):
        """Resolve the stance intervals and their foot paths.

        The left foot owns the long support. Both feet share one body-speed curve, so during
        the opening double support and the push overlap they move together and never slide.
        The left lifts at LEFT_LIFT, two timeline frames earlier than the authored 0.6 s,
        because the leg was already straight there; the right push keeps its 0.5167-0.6333
        window and ends on the loop ground speed. A swing leg keeps the base Sprint/loop
        fore-aft arc, follows a single lateral rail from its lift to its plant, carries the
        toe-off pitch for a few frames, and meets the plant with the contact pitch.

        Frame numbers are the 30 Hz timeline used by CBL Parameter Studio.
        """
        d = np.array([math.sin(travel_yaw), 0.0, math.cos(travel_yaw)])
        # Each clip starts a fresh knee-direction filter; the three clips must not leak
        # their last pole into the next clip's first frame.
        self.knee_dir = {}
        speed = self.solve_entry_speed(loop_name, d, v_left)
        push_speed = speed.b

        left_ball0 = self.idle_ball['l'].copy()
        left_ball0[1] = 0.0005
        left_ef0, left_eb0 = self.idle_foot['l']
        left_ef1, left_eb1 = self.foot_orient(self.base_pose(loop_name, LEFT_LIFT), 'l')

        # Right first step.
        right_ball0 = self.idle_ball['r'].copy()
        right_ball0[1] = 0.0005
        right_ef0, right_eb0 = self.idle_foot['r']
        right_t1 = 0.24
        right_ball1 = right_ball0 - d * speed.travel(right_t1)
        base_r24 = self.base_pose(loop_name, right_t1)
        right_ef1, right_eb1 = self.foot_orient(base_r24, 'r')
        yr1, _ = yaw_pitch(right_ef1)
        right_ef1 = foot_rotation(yr1, math.radians(16.0))
        right_eb1 = foot_rotation(yr1, 0.0)

        # Right touchdown at the push start, lift-off at the push end. Half a timeline frame
        # of lead-in so the two-frame contact detector reports the authored touchdown.
        base_rp = self.base_pose(loop_name, PUSH_START)
        base_rq = self.base_pose(loop_name, PUSH_END)
        right2_ball0 = self.ball_contact(base_rp, 'r').copy()
        right2_ball0[1] = 0.0025
        right2_ball1 = right2_ball0 - d * (speed.travel(PUSH_END) - speed.travel(PUSH_START))
        right2_ball1[1] = 0.0025
        right2_ef0, right2_eb0 = self.foot_orient(base_rp, 'r')
        right2_ef1, right2_eb1 = self.foot_orient(base_rq, 'r')

        # Pitch is the heel lift, degrees, positive on the ball. A stance starts on the
        # contact pitch and rolls further onto the ball; `pitch_hold` is the share of the
        # stance the heel stays down before the roll begins. The rear foot of the opening
        # double support and the long left support both leave on the ball, so the lift and
        # the frame after it keep a rolling pitch instead of translating upward.
        return {
            'left': [{
                't0': 0.0, 't1': LEFT_LIFT,
                'ball0': left_ball0, 'ball1': left_ball0 - d * speed.travel(LEFT_LIFT),
                'travel0': 0.0, 'speed': speed, 'd': d,
                'ef0': left_ef0, 'eb0': left_eb0, 'ef1': left_ef1, 'eb1': left_eb1,
                'pitch0': 0.0, 'pitch1': math.radians(LEFT_TOE_OFF_DEG), 'pitch_hold': 0.02,
                'yaw_align': 1.0, 'yaw_blend': 0.24, 'toe_out': math.radians(7.0),
            }],
            'right': [
                {'t0': 0.0, 't1': right_t1,
                 'ball0': right_ball0, 'ball1': right_ball1,
                 'travel0': 0.0, 'speed': speed, 'd': d,
                 'ef0': right_ef0, 'eb0': right_eb0, 'ef1': right_ef1, 'eb1': right_eb1,
                 'pitch0': 0.0, 'pitch1': math.radians(16.0), 'pitch_hold': 0.5,
                 'yaw_align': 1.0, 'yaw_blend': 0.30, 'toe_out': math.radians(-7.0)},
                {'t0': PUSH_START, 't1': PUSH_END, 'fixed_yaw': True,
                 'ball0': right2_ball0, 'ball1': right2_ball1,
                 'travel0': speed.travel(PUSH_START), 'speed': speed, 'd': d,
                 'ef0': right2_ef0, 'eb0': right2_eb0, 'ef1': right2_ef1, 'eb1': right2_eb1,
                 'pitch0': math.radians(9.0), 'pitch1': math.radians(30.0), 'pitch_hold': 0.15,
                 'yaw_align': 1.0, 'yaw_blend': 0.10, 'toe_out': math.radians(-7.0)},
            ],
        }, d, v_left, push_speed

    def stance_state(self, spec, t, side, G):
        if not (spec['t0'] <= t <= spec['t1']): return None
        t0, t1 = spec['t0'], spec['t1']
        # Every stance integrates the shared body speed: the foot is where the ground the
        # body has already travelled put it. A planted sole therefore never slides, and two
        # planted feet agree by construction.
        Bc = (spec['ball0'] - spec['d'] * (spec['speed'].travel(t) - spec['travel0'])).astype(np.float64)
        u = (t - t0) / max(1e-9, t1 - t0)
        w = smoothstep(u)
        yaw_a, _ = yaw_pitch(spec['ef0'])
        yaw_b, _ = yaw_pitch(spec['ef1'])
        # The foot points where the body faces. Keeping the authored toe-out only while the
        # foot is planted is what gives the opening stance its slight bow-leg; the foot then
        # unwinds toward the travel line on the ball, so the knee follows it and straightens
        # for the run. Frame 0 still uses the exact Idle yaw because no alignment has run.
        authored = yaw_a if spec.get('fixed_yaw', False) else yaw_a * (1.0 - w) + yaw_b * w
        body_yaw = yaw_of(G[self.idx['pelvis']])
        align_share = spec.get('yaw_align', 1.0) * smoothstep((t - t0) / max(1e-6, spec.get('yaw_blend', 0.15)))
        aligned = body_yaw + spec.get('toe_out', 0.0)
        delta = (aligned - authored + math.pi) % (2.0 * math.pi) - math.pi
        yaw = authored + delta * align_share
        # Heel roll: the heel stays down for the first share of the stance, then rises on
        # the ball. The contact pitch is carried from the landing frame, so contact and the
        # frame after it differ in pitch, not only in height.
        hold = spec.get('pitch_hold', 0.0)
        roll = smoothstep((u - hold) / max(1e-6, 1.0 - hold))
        pitch = spec['pitch0'] + (spec['pitch1'] - spec['pitch0']) * roll
        Ef = foot_rotation(yaw, pitch)
        Eb = foot_rotation(yaw, 0.0)
        # A 2.5 mm lift keeps the skinned sole above the strict zero-penetration plane;
        # frame 0 still uses the authored Idle contact height.
        Bc[1] = 0.0005 + 0.0036 * smoothstep((t - t0) / 0.05)
        Bhead = Bc - Eb @ (BALL[side] - BALLJ[side])
        A = Bhead - Ef @ (BALLJ[side] - ANKLE[side])
        return A, Ef, Eb, Bc, u, pitch

    def solve_leg(self, G, side, target_ankle, Ef, Eb, L1=None, L2=None, knee_mix=1.0, clamp=1.0, smooth=0.0):
        th = 'thigh_' + side; ca = 'calf_' + side; ft = 'foot_' + side; ba = 'ball_' + side
        H = G[self.idx[th]][:3, 3]
        A = np.asarray(target_ankle, dtype=np.float64)
        if L1 is None or L2 is None:
            L1, L2 = self.lengths(G, side)
        Kbase = G[self.idx[ca]][:3, 3]
        axis = A - H
        axis_len = np.linalg.norm(axis)
        axis_n = axis / axis_len if axis_len > 1e-9 else np.array([0.0, -1.0, 0.0])
        # The knee may point forward or outward, never inward: a knee medial to the
        # hip-to-heel line is a valgus collapse, not a human pose. The knee follows the
        # toe, so the early toe-out of the Idle and Sprint_Enter stance produces the
        # slight bow-leg the entry needs, and the knee straightens as the toe does.
        pelvis_m = G[self.idx['pelvis']]
        body_fwd = pelvis_m[:3, 2].copy()
        body_fwd[1] = 0.0
        if np.linalg.norm(body_fwd) < 1e-6:
            body_fwd = np.array([0.0, 0.0, 1.0])
        body_fwd /= np.linalg.norm(body_fwd)
        body_left = np.cross(np.array([0.0, 1.0, 0.0]), body_fwd)
        body_left /= np.linalg.norm(body_left)
        side_sign = 1.0 if side == 'l' else -1.0
        toe_fwd = Ef[:, 2].copy()
        toe_fwd[1] = 0.0
        if np.linalg.norm(toe_fwd) < 1e-6:
            toe_fwd = body_fwd.copy()
        toe_fwd /= np.linalg.norm(toe_fwd)
        front = toe_fwd - axis_n * np.dot(toe_fwd, axis_n)
        if np.linalg.norm(front) < 0.25:
            up = np.array([0.0, 1.0, 0.0])
            front = up - axis_n * np.dot(up, axis_n)
        if np.linalg.norm(front) < 1e-5:
            front = body_fwd - axis_n * np.dot(body_fwd, axis_n)
        front /= np.linalg.norm(front)
        # The authored knee already describes the correct bend plane, and a run's knee is
        # carried by the thigh, not steered by the foot. Keep the authored direction and
        # use the foot only when the authored knee collapses to the leg axis; the outward
        # clamp below is what fixes a valgus pose. This also keeps the seam continuous:
        # blending toward a foot-derived plane popped the knee sideways on the last frames.
        authored = (Kbase - H) - axis_n * np.dot(Kbase - H, axis_n)
        if np.linalg.norm(authored) > 0.02:
            pole = authored / np.linalg.norm(authored)
        else:
            pole = front.copy()
        pole = pole - axis_n * np.dot(pole, axis_n)
        if np.linalg.norm(pole) < 1e-6:
            pole = front.copy()
        pole /= np.linalg.norm(pole)
        # Smooth the knee direction over consecutive frames before clamping. The authored
        # Sprint pose has a one-frame lateral wobble where its stance hands over to its
        # swing; unfiltered, it reads as the knee dipping inward for a single frame.
        if smooth > 0.0:
            previous = self.knee_dir.get(side)
            if previous is not None:
                mix = 0.55 * smooth
                pole = pole * (1.0 - mix) + previous * mix
                pole -= axis_n * np.dot(pole, axis_n)
                if np.linalg.norm(pole) < 1e-6:
                    pole = previous.copy()
                pole /= np.linalg.norm(pole)
        # Keep the knee on the hip-to-heel line or outward of it. Rotating the knee around
        # the hip-ankle axis preserves both bone lengths and the planted foot, and the
        # nearest outward solution keeps the forward bend; the joint is never allowed to
        # collapse toward the midline. The clamp runs after the filter so the filter cannot
        # pull the knee back inside the line, and it stays active through the seam.
        heel = A + Ef @ (HEEL[side] - ANKLE[side])
        line = heel - H
        clamp_weight = max(0.0, min(1.0, clamp))
        if clamp_weight > 1e-3 and np.linalg.norm(line) > 1e-6:
            line_n = line / np.linalg.norm(line)
            outward = body_left * side_sign
            w_line = outward - line_n * np.dot(outward, line_n)
            dist = max(abs(L1 - L2) + 1e-4, min(L1 + L2 - 1e-4, axis_len))
            a_len = (L1 * L1 - L2 * L2 + dist * dist) / (2.0 * dist)
            h_len = math.sqrt(max(0.0, L1 * L1 - a_len * a_len))
            margin = 0.002
            e1 = pole.copy()
            e2 = np.cross(axis_n, e1)
            coef_c = a_len * float(np.dot(w_line, axis_n))
            coef_a = h_len * float(np.dot(w_line, e1))
            coef_b = h_len * float(np.dot(w_line, e2))
            if coef_c + coef_a < margin and h_len > 1e-6:
                radius = math.hypot(coef_a, coef_b)
                if radius > 1e-9:
                    target = (margin - coef_c) / radius
                    delta = math.atan2(coef_b, coef_a)
                    if target >= 1.0:
                        phi = delta
                    elif target <= -1.0:
                        phi = 0.0
                    else:
                        span = math.acos(target)
                        options = [delta + span, delta - span]
                        options = [((value + math.pi) % (2.0 * math.pi)) - math.pi for value in options]
                        options = [value for value in options if abs(value) <= 1.0]
                        phi = min(options, key=abs) if options else 0.0
                    pole_clamped = e1 * math.cos(phi) + e2 * math.sin(phi)
                    pole_clamped -= axis_n * np.dot(pole_clamped, axis_n)
                    pole_clamped /= np.linalg.norm(pole_clamped)
                    pole = pole * (1.0 - clamp_weight) + pole_clamped * clamp_weight
                    pole -= axis_n * np.dot(pole, axis_n)
                    pole /= np.linalg.norm(pole)
        if smooth > 0.0:
            self.knee_dir[side] = pole.copy()
        K, d1, d2 = two_bone_ik(H, A, pole, L1, L2)
        # The thigh rolls with the knee plane so the patella faces where the knee bends.
        base_x = G[self.idx[th]][:3, 0]
        x_auth = base_x - d1 * np.dot(base_x, d1)
        if np.linalg.norm(x_auth) < 1e-5:
            x_auth = np.array([1.0, 0.0, 0.0]) - d1 * d1[0]
        x_auth /= np.linalg.norm(x_auth)
        # The knee offset is perpendicular to the hip-ankle axis, not to the thigh, so
        # project it onto the thigh's normal plane before it sets the patella direction.
        z_anat = -(pole - d1 * np.dot(pole, d1))
        if np.linalg.norm(z_anat) < 1e-6:
            z_anat = -pole
        z_anat /= np.linalg.norm(z_anat)
        x_anat = np.cross(d1, z_anat)
        if np.linalg.norm(x_anat) < 1e-6:
            x_anat = x_auth.copy()
        x_anat /= np.linalg.norm(x_anat)
        # The thigh keeps the authored roll; forcing the patella onto the foot's heading
        # twisted the shin against the ankle. Only the knee's position is corrected.
        x1 = x_auth.copy()
        z1 = np.cross(x1, d1); z1 /= np.linalg.norm(z1)
        R1 = np.column_stack([x1, d1, z1])
        x2 = np.cross(d1, d2)
        if np.linalg.norm(x2) < 1e-6: x2 = x1.copy()
        x2 /= np.linalg.norm(x2)
        if np.dot(x2, x1) < 0.0: x2 = -x2
        z2 = np.cross(x2, d2); z2 /= np.linalg.norm(z2)
        R2 = np.column_stack([x2, d2, z2])
        Rf = Ef @ self.rest_R[ft]
        Rb = Eb @ self.rest_R[ba]
        Rpelvis = G[self.idx['pelvis']][:3, :3]
        return {
            'q_th': q_of_R(Rpelvis.T @ R1),
            'q_ca': q_of_R(R1.T @ R2),
            'q_ft': q_of_R(R2.T @ Rf),
            'q_ba': q_of_R(Rf.T @ Rb),
            'L1': L1, 'L2': L2, 'K': K, 'A': A, 'R1': R1, 'R2': R2,
        }

    def put_leg(self, locals_out, side, sol):
        for name, key in (('thigh_' + side, 'q_th'), ('calf_' + side, 'q_ca'),
                          ('foot_' + side, 'q_ft'), ('ball_' + side, 'q_ba')):
            i = self.idx[name]
            L = np.eye(4)
            L[:3, :3] = R_of_q(sol[key])
            if name.startswith('calf_'):
                L[:3, 3] = np.array([0.0, sol['L1'], 0.0])
            elif name.startswith('foot_'):
                L[:3, 3] = np.array([0.0, sol['L2'], 0.0])
            else:
                L[:3, 3] = self.g.rest_local[i][:3, 3]
            locals_out[i] = L

    def swing_spec(self, side):
        # The last value is where the swing has caught the authored base path. The left
        # support hands over a deeply flexed stance, so its correction has to reach the
        # authored swing before mid-flight; otherwise the leg stays extended behind with a
        # pointed toe while the authored run is already folding the heel up.
        if side == 'r':
            return [('right', 0, 0.24, 15.5 / 30.0, 0.42), ('right', 1, 19.0 / 30.0, 0.90, 0.80)]
        return [('left', 0, LEFT_LIFT, 0.90, 0.70)]

    def ball_of(self, A, Ef, Eb, side):
        Bhead = A + Ef @ (BALLJ[side] - ANKLE[side])
        return Bhead + Eb @ (BALL[side] - BALLJ[side])

    def landing_state(self, loop_name, side, contacts, t_land, G_land):
        for spec in contacts['left' if side == 'l' else 'right']:
            if abs(spec['t0'] - t_land) < 1e-6:
                st = self.stance_state(spec, t_land, side, G_land)
                if st is not None:
                    return st[0], st[1], st[2]
        Ef_land, Eb_land = self.foot_orient(G_land, side)
        return G_land[self.idx['foot_' + side]][:3, 3].copy(), Ef_land, Eb_land

    def swing_target(self, loop_name, t, side, contacts, G, d, v_left, v_right):
        """Swing ankle and foot orientation one frame before the authored plant.

        The foot keeps rolling onto the toe for a few frames after the lift, follows the
        authored swing through the air, and reaches the plant with the contact pitch and
        the ball already descending. It never moves sideways: the ankle's lateral offset
        is the authored one decaying to its plant, and the only steering is the foot yaw.
        """
        A_base = G[self.idx['foot_' + side]][:3, 3].copy()
        Ef_base, Eb_base = self.foot_orient(G, side)
        L1, L2 = self.lengths(G, side)
        A = A_base.copy()
        Ef = Ef_base.copy()
        Eb = Eb_base.copy()
        for _spec_side, idx, t_lift, t_land, t_join in self.swing_spec(side):
            if not (t_lift <= t < t_land):
                continue
            spec = contacts['left' if side == 'l' else 'right'][idx]
            G_lift = self.base_pose(loop_name, t_lift)
            st_lift = self.stance_state(spec, t_lift, side, G_lift)
            if st_lift is None:
                A_lift = spec['ball0']
                Ef_lift, Eb_lift = spec['ef0'], spec['eb0']
            else:
                A_lift, Ef_lift, Eb_lift = st_lift[0], st_lift[1], st_lift[2]
            A_base_lift = G_lift[self.idx['foot_' + side]][:3, 3]
            Ef_base_lift, _ = self.foot_orient(G_lift, side)
            yaw_lift, pitch_lift = yaw_pitch(Ef_lift)
            _yaw_base, pitch_base = yaw_pitch(Ef_base)
            _yaw_base_lift, pitch_base_lift = yaw_pitch(Ef_base_lift)
            dt = t - t_lift
            # The toe-off continues after the lift: the foot keeps rolling up onto the toe
            # for a few frames instead of freezing at the lift pitch and rising as a block.
            carry = (pitch_lift - pitch_base_lift) * (1.0 - smoothstep(dt / 0.09))
            pitch = pitch_base + carry
            # Steering is yaw only. The foot points with the body, so its contact and its
            # swing keep the ankle on one lateral rail and the knee cannot face inward.
            body_yaw = yaw_of(G[self.idx['pelvis']])
            yaw_target = body_yaw + spec.get('toe_out', 0.0)
            yaw = yaw_lift + ((yaw_target - yaw_lift + math.pi) % (2.0 * math.pi) - math.pi) * smoothstep(dt / 0.10)
            # Position: the authored swing plus the correction that carries the lift pose.
            # The lateral share travels on its own, slower envelope: a swing that changes
            # the foot's sideways offset in two frames is not a human step, and the base
            # path already supplies the fast fore-aft swing. The lateral rail only narrows
            # from the wide Idle stance to the run line, over the whole flight.
            offset = A_lift - A_base_lift
            side_now = yaw_of(G[self.idx['pelvis']])
            left_now = np.array([math.cos(side_now), 0.0, -math.sin(side_now)])
            lateral = float(np.dot(offset, left_now)) * left_now
            forward = offset - lateral
            decay = 1.0 - smoothstep(dt / max(0.01, t_join - t_lift))
            decay_lat = 1.0 - smoothstep(dt / max(0.02, t_land - t_lift - 0.04))
            A = A_base + forward * decay + lateral * decay_lat
            # Put the flying ankle on a single lateral rail between the lift and the
            # plant. The authored swing keeps its fore-aft arc, but its small sideways
            # wander is removed: the leg may only narrow from the Idle stance to the run
            # line, steadily, instead of steering the knee and foot sideways in mid-air.
            G_land = self.base_pose(loop_name, t_land)
            A_land, Ef_land, Eb_land = self.landing_state(loop_name, side, contacts, t_land, G_land)
            pelvis_pos = G[self.idx['pelvis']][:3, 3]
            yaw_lift = yaw_of(G_lift[self.idx['pelvis']])
            left_lift = np.array([math.cos(yaw_lift), 0.0, -math.sin(yaw_lift)])
            yaw_land = yaw_of(G_land[self.idx['pelvis']])
            left_land = np.array([math.cos(yaw_land), 0.0, -math.sin(yaw_land)])
            rail0 = float(np.dot(A_lift - G_lift[self.idx['pelvis']][:3, 3], left_lift))
            rail1 = float(np.dot(A_land - G_land[self.idx['pelvis']][:3, 3], left_land))
            rail = rail0 + (rail1 - rail0) * smoothstep(dt / max(0.01, t_land - t_lift))
            lat_now = float(np.dot(A - pelvis_pos, left_now))
            A = A + left_now * (rail - lat_now)
            # The sole leaves the ground along the toe-off arc, not by a rigid raise.
            ball_lift = self.ball_of(A_lift, Ef_lift, Eb_lift, side)[1]
            ball_base = self.ball_of(A_base, Ef_base, Eb_base, side)[1]
            height = ball_lift + (ball_base - ball_lift) * smoothstep(dt / 0.06)
            land = 1.0 - smoothstep((t_land - t) / 0.06)
            Ef = foot_rotation(yaw, pitch)
            # Airborne, the toe follows the foot. Holding the ball flat while the foot
            # points down bends the toes at the MTP joint and reads as a rigid paddle.
            Eb = foot_rotation(yaw, pitch * smoothstep(dt / 0.035))
            # Reach the plant in matrix space. Near the seam the foot is almost vertical, so
            # a yaw and pitch pair is ill-conditioned there; blending those angles made the
            # last frames spin the foot bone, while a quaternion blend approaches the identical
            # pose smoothly and meets the loop's frame 0 exactly.
            toe_land = 1.0 - smoothstep((t_land - t) / 0.03)
            if land > 0.0:
                Ef = slerp_R(Ef, Ef_land, land)
            if toe_land > 0.0:
                Eb = slerp_R(Eb, Eb_land, toe_land)
            ball_now = self.ball_of(A, Ef, Eb, side)
            A[1] += height - ball_now[1]
            c = self.swing_clearance * min(smoothstep(dt / 0.05), smoothstep((t_land - t) / 0.05))
            if c > 0.0:
                _pts, low = lowest_sole(side, A, Ef, Eb)
                if low < c:
                    A = A + np.array([0.0, c - low, 0.0])
            if land > 0.0:
                A = A * (1.0 - land) + A_land * land
            return A, Ef, Eb, L1, L2
        return A, Ef, Eb, L1, L2

    def build_frame(self, loop_name, t, contacts, d, v_left, v_right):
        G = self.base_pose(loop_name, t)
        # The knee follows the authored bend plane and is clamped outward of the heel line;
        # the first frame must equal the Idle and the last must equal the loop seam, so the
        # leg hand-off below returns the last frames to the authored loop pose.
        knee_mix = smoothstep(t / 0.22) * (1.0 - smoothstep((t - 0.78) / 0.12))
        # The outward clamp fades over its own, longer window: a correction released in the
        # last two frames reads as the knee snapping sideways into the loop seam.
        knee_clamp = smoothstep(t / 0.08) * (1.0 - smoothstep((t - 0.74) / 0.16))
        knee_smooth = 1.0 - smoothstep((t - 0.80) / 0.08)
        root_i = self.idx['root']; pelvis_i = self.idx['pelvis']; arm_i = self.idx['Armature']
        root_local = self.g.rest_local[root_i].copy()
        root_global = self.rest[arm_i] @ root_local
        locals_out = {root_i: root_local}
        leg_names = {part + '_' + side for part in ('thigh', 'calf', 'foot', 'ball') for side in 'lr'}
        for i, n in enumerate(self.g.names):
            if n in ('Armature', 'root', 'Mannequin'): continue
            # Only the four driven leg bones are skipped. A prefix test also matched
            # ball_leaf_l/r and left them unexported, which collapsed the toe tip onto
            # the ball and made every foot read as a flat paddle.
            if n in leg_names: continue
            if i == pelvis_i:
                L = np.linalg.inv(root_global) @ G[i]
            else:
                p = self.g.parent[i]
                L = np.linalg.inv(G[p]) @ G[i] if p >= 0 else self.rest_local[i]
            locals_out[i] = L
        for side in ['l', 'r']:
            st = None
            for spec in contacts['left' if side == 'l' else 'right']:
                ss = self.stance_state(spec, t, side, G)
                if ss is not None:
                    st = ss; break
            if st is not None:
                A, Ef, Eb, Bc, u, pitch = st
                L1, L2 = self.lengths(G, side)
                reach = np.linalg.norm(A - G[self.idx['thigh_' + side]][:3, 3])
                if reach > L1 + L2:
                    scale = min(1.10, reach / max(L1 + L2, 1e-6))
                    L1 *= scale; L2 *= scale
                sol = self.solve_leg(G, side, A, Ef, Eb, L1, L2, knee_mix, knee_clamp, knee_smooth)
                self.put_leg(locals_out, side, sol)
            else:
                A, Ef, Eb, L1, L2 = self.swing_target(loop_name, t, side, contacts, G, d, v_left, v_right)
                sol = self.solve_leg(G, side, A, Ef, Eb, L1, L2, knee_mix, knee_clamp, knee_smooth)
                self.put_leg(locals_out, side, sol)
        # The final frames hand the legs back to the authored loop pose. The IK reproduces the
        # near-straight seam knee within a few millimetres, but not the authored calf roll, and
        # the loop's frame 0 must be met exactly so the runtime can cut to the loop.
        seam = smoothstep((t - 0.80) / 0.10)
        if seam > 0.0:
            for side in ('l', 'r'):
                for part in ('thigh', 'calf', 'foot', 'ball'):
                    i = self.idx[part + '_' + side]
                    p = self.g.parent[i]
                    authored = np.linalg.inv(G[p]) @ G[i]
                    locals_out[i] = matrix_blend(locals_out[i], authored, seam)
        return locals_out, G

    def forward_pose(self, locals_out):
        gl = [None] * len(self.g.nodes)
        def rec(i):
            if gl[i] is not None: return gl[i]
            p = self.g.parent[i]
            L = locals_out.get(i, self.g.rest_local[i])
            gl[i] = L if p < 0 else rec(p) @ L
            return gl[i]
        for i in range(len(gl)): rec(i)
        return gl
