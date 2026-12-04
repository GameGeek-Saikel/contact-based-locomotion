import math, sys, os
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
from .glbkit import (Glb, trs_matrix, mat_to_q, qmul, qnorm, qslerp, rot_x, rot_y, rot_z,
                     pos, yaw_of, smoothstep, ease_in_out)

SIDE = {'l': 1.0, 'r': -1.0}

# Rest landmarks in armature space, measured from UAL1.glb.
ANKLE = {'l': np.array([0.089, 0.1037, -0.0358]), 'r': np.array([-0.089, 0.1037, -0.0358])}
HEEL  = {'l': np.array([0.089, 0.0024, -0.0670]), 'r': np.array([-0.089, 0.0024, -0.0670])}
BALLJ = {'l': np.array([0.089, 0.0152, 0.1132]), 'r': np.array([-0.089, 0.0152, 0.1132])}
BALL  = {'l': np.array([0.089, 0.0005, 0.1500]), 'r': np.array([-0.089, 0.0005, 0.1500])}
TOE   = {'l': np.array([0.089, 0.0033, 0.1850]), 'r': np.array([-0.089, 0.0033, 0.1850])}


def rot3(m):
    return m[:3, :3]


def q_from_R(R):
    m = np.eye(4); m[:3, :3] = R
    return mat_to_q(m)


def make_E(yaw, pitch_up=0.0, roll=0.0):
    # World extra rotation: yaw about Y, then toe-up pitch about X, then roll about Z.
    return rot3(rot_y(yaw) @ rot_x(-pitch_up) @ rot_z(roll))


def foot_flat(ball_contact, yaw, pitch_up=0.0, roll=0.0):
    E = make_E(yaw, pitch_up, roll)
    B = np.asarray(ball_contact)
    A = B - E @ (BALL['l'] - ANKLE['l']) if False else None
    return E


def foot_from_ball(side, ball_contact, yaw, pitch_up=0.0, roll=0.0, ball_pitch=0.0):
    E_ball = make_E(yaw, 0.0, roll)
    Bc = np.asarray(ball_contact, dtype=np.float64)
    Bhead = Bc - E_ball @ (BALL[side] - BALLJ[side])
    E_foot = make_E(yaw, pitch_up, roll)
    A = Bhead - E_foot @ (BALLJ[side] - ANKLE[side])
    return A, E_foot, E_ball


def foot_from_heel(side, heel_contact, yaw, pitch_up=0.0, roll=0.0, ball_pitch=0.0):
    Hc = np.asarray(heel_contact, dtype=np.float64)
    E_foot = make_E(yaw, pitch_up, roll)
    A = Hc - E_foot @ (HEEL[side] - ANKLE[side])
    E_ball = E_foot @ rot3(rot_x(-ball_pitch))
    return A, E_foot, E_ball


def foot_from_ankle(side, ankle, yaw, pitch_up=0.0, roll=0.0, ball_pitch=0.0):
    A = np.asarray(ankle, dtype=np.float64)
    E_foot = make_E(yaw, pitch_up, roll)
    E_ball = E_foot @ rot3(rot_x(-ball_pitch))
    return A, E_foot, E_ball


def lowest_sole(side, A, E_foot, E_ball):
    H = A + E_foot @ (HEEL[side] - ANKLE[side])
    B = A + E_foot @ (BALL[side] - ANKLE[side])
    T = A + E_foot @ (TOE[side] - ANKLE[side])
    # The ball/toe sole points follow the ball body.
    Bhead = A + E_foot @ (BALLJ[side] - ANKLE[side])
    B2 = Bhead + E_ball @ (BALL[side] - BALLJ[side])
    T2 = Bhead + E_ball @ (TOE[side] - BALLJ[side])
    pts = np.array([H, B2, T2])
    return pts, np.min(pts[:, 1])


def two_bone_ik(H, A, pole_dir, L1, L2):
    H = np.asarray(H, dtype=np.float64); A = np.asarray(A, dtype=np.float64)
    d = A - H
    dist = np.linalg.norm(d)
    dist = max(abs(L1 - L2) + 1e-4, min(L1 + L2 - 1e-4, dist))
    axis = d / np.linalg.norm(d) if np.linalg.norm(d) > 1e-9 else np.array([0.0, -1.0, 0.0])
    a = (L1 * L1 - L2 * L2 + dist * dist) / (2.0 * dist)
    h = math.sqrt(max(0.0, L1 * L1 - a * a))
    pd = np.asarray(pole_dir, dtype=np.float64)
    pd = pd - axis * np.dot(pd, axis)
    if np.linalg.norm(pd) < 1e-6:
        pd = np.array([0.0, 0.0, 1.0]) - axis * axis[2]
        if np.linalg.norm(pd) < 1e-6: pd = np.array([0.0, -1.0, 0.0])
    pd = pd / np.linalg.norm(pd)
    K = H + axis * a + pd * h
    d1 = K - H; d1 /= np.linalg.norm(d1)
    d2 = A - K; d2 /= np.linalg.norm(d2)
    return K, d1, d2


def frame_from_dirs(d1, d2, side_sign):
    # Preserve the knee hinge axis as the lateral axis.
    lat = np.array([side_sign, 0.0, 0.0])
    x1 = lat - d1 * np.dot(lat, d1)
    if np.linalg.norm(x1) < 1e-6:
        x1 = np.cross(d1, d2)
    if np.linalg.norm(x1) < 1e-6:
        x1 = np.array([1.0, 0.0, 0.0])
    x1 = x1 / np.linalg.norm(x1)
    z1 = np.cross(x1, d1); z1 /= np.linalg.norm(z1)
    R1 = np.column_stack([x1, d1, z1])
    # Calf shares the hinge axis projected from the knee bend plane.
    x2 = np.cross(d1, d2)
    if np.linalg.norm(x2) < 1e-6: x2 = x1
    x2 = x2 / np.linalg.norm(x2)
    if np.dot(x2, x1) < 0.0: x2 = -x2
    z2 = np.cross(x2, d2); z2 /= np.linalg.norm(z2)
    R2 = np.column_stack([x2, d2, z2])
    return R1, R2
