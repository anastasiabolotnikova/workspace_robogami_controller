#!/usr/bin/env python3
"""Targets only one workspace has: feasible sampled positions of --arm 1 to 3.5 cells inside its boundary and at least 2
cells outside --base's. For RobogamiWorkspaceTargets (as check_targets.py targets; all expected reachable with --arm's
connection yaws, not with --base's).

  python3 scripts/gain_targets.py [--arm B-M-S-yaw60] [--base B-M-S] [--case x_up] [-n 15]

writes results/<arm>_<case>_gain_targets.csv"""
import argparse, os, sys
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def mc_robogami_workspace(path=None):
    """mc_robogami's workspace folder (next to this repo, $MC_ROBOGAMI_DIR or --mc-robogami); puts its scripts on the path"""
    path = path or os.environ.get('MC_ROBOGAMI_DIR') or os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
    ws_dir = os.path.join(os.path.abspath(path), 'workspace')
    sys.path.insert(0, os.path.join(ws_dir, 'scripts'))
    return ws_dir


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--arm', default='B-M-S-yaw60'); ap.add_argument('--base', default='B-M-S')
ap.add_argument('--case', default='x_up'); ap.add_argument('-n', type=int, default=15)
ap.add_argument('--seed', type=int, default=0); ap.add_argument('--mc-robogami')
a = ap.parse_args()
ws_dir = mc_robogami_workspace(a.mc_robogami)
import robogami_workspace as rw
arm, base = (rw.Workspace.load(os.path.join(ws_dir, 'data', f'{n}.npz')) for n in (a.arm, a.base))
v = arm.voxel
rng = np.random.default_rng(a.seed)
pos = arm.d['sample_pos'][arm.sample_feasible(a.case)]
pos = pos[rng.permutation(len(pos))[:20000]]
da = np.array([arm.distance_to_boundary(p, a.case) for p in pos])
db = np.array([base.distance_to_boundary(p, a.case) for p in pos])
ok = (da < -1.0 * v) & (da > -3.5 * v) & (db > 2.0 * base.voxel)
print(f'{ok.sum()} of {len(pos)} samples qualify; outside {a.base} by {np.median(db[ok]) * 1000:.0f} mm (median), up to '
      f'{db[ok].max() * 1000:.0f} mm')
P = pos[ok][rng.choice(ok.sum(), min(a.n, ok.sum()), replace=False)]
order = [int(np.argmax(P[:, 2]))]          # short path from the highest target
left = set(range(len(P))) - {order[0]}
while left:
    nxt = min(left, key=lambda i: np.linalg.norm(P[i] - P[order[-1]]))
    order.append(nxt)
    left.discard(nxt)
out = os.path.join(REPO, 'results', f'{a.arm}_{a.case}_gain_targets.csv')
with open(out, 'w') as f:
    f.write('x,y,z,expected,kind,model_distance\n')
    for i in order:
        f.write(f'{P[i, 0]:.5f},{P[i, 1]:.5f},{P[i, 2]:.5f},1,gain,{arm.distance_to_boundary(P[i], a.case):.5f}\n')
print('wrote', out)
