"""Planar PRRR inverse kinematics; all distances in metres."""
import math

BASE_X, L1, L2, TOOL_Z0 = 0.12, 0.25, 0.20, 0.2855
JOINTS = ['lift_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']

def solve(x, y, z, yaw=0.0, elbow_sign=1):
    x -= BASE_X
    c = (x*x + y*y - L1**2 - L2**2) / (2 * L1 * L2)
    if not -1.0 <= c <= 1.0:
        raise ValueError('Target outside planar reach')
    lift = z - TOOL_Z0
    if not 0.0 <= lift <= 0.3:
        raise ValueError('Target outside lift range')
    elbow = elbow_sign * math.acos(c)
    shoulder = math.atan2(y, x) - math.atan2(L2 * math.sin(elbow), L1 + L2 * math.cos(elbow))
    return [lift, shoulder, elbow, yaw - shoulder - elbow]

def b1_approach_xy(target):
    if 'approach_xy' in target:
        return target['approach_xy']
    return [target['approach_x'], target['tool'][1]]

def b1_waypoints(cfg, target):
    x, y, z = target['tool']
    ax, ay = b1_approach_xy(target)
    yaw = target.get('yaw', 0.0)
    insert_z = z if target.get('release_lift') is not None else TOOL_Z0 + cfg['travel_lift']
    approach = solve(ax, ay, insert_z, yaw=yaw)
    insert = [solve(ax + (x - ax) * i / 8, ay + (y - ay) * i / 8,
                    insert_z, yaw=yaw) for i in range(1, 9)]
    return approach, insert, solve(x, y, z, yaw=yaw)

def stow_joints(cfg):
    return solve(*cfg['stow'], TOOL_Z0 + cfg['travel_lift'],
                 yaw=cfg.get('stow_yaw', 0.0), elbow_sign=cfg.get('elbow_sign', 1))

def forward(q):
    lift, shoulder, elbow, wrist = q
    return (BASE_X + L1*math.cos(shoulder) + L2*math.cos(shoulder+elbow),
            L1*math.sin(shoulder) + L2*math.sin(shoulder+elbow),
            TOOL_Z0 + lift, shoulder + elbow + wrist)
