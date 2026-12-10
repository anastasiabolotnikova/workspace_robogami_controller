#!/usr/bin/env python3
"""Workspace volume of an arm (mc_robogami/workspace/workspaces.yaml) vs the yaw of each connection: the rotation of
module k+1 on module k about the connection axis. Same sampling as mc_robogami's build, fewer samples (300 000: about
1 % below a full build, the same for every yaw, so differences between yaws are what counts; 0.4 % between seeds).

  python3 scripts/yaw_sweep.py --yaws "0,0;30,0;60,0;60,30" [--arm B-M-S] [--samples 300000] [--seed 0]

Prints per yaw combination the volume (geometric and x_up), the maximum reach and torque (results/B-M-S_yaw_sweep.csv).
--out-dir saves the occupied cell centres per run (<arm>_<yaw1>_<yaw2>_s<seed>.npz)."""
import argparse, os, sys, time
import numpy as np
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def mc_robogami_workspace(path=None):
    """mc_robogami's workspace folder (next to this repo, $MC_ROBOGAMI_DIR or --mc-robogami); puts its scripts on the path"""
    path = path or os.environ.get('MC_ROBOGAMI_DIR') or os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
    ws_dir = os.path.join(os.path.abspath(path), 'workspace')
    sys.path.insert(0, os.path.join(ws_dir, 'scripts'))
    return ws_dir

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--arm', default='B-M-S'); ap.add_argument('--samples', type=int, default=300000)
ap.add_argument('--yaws', required=True, help='"yaw1,yaw2;..." deg, one per connection')
ap.add_argument('--seed', type=int, default=0); ap.add_argument('--out-dir'); ap.add_argument('--mc-robogami')
a = ap.parse_args()
arm_name, samples, combos, seed = a.arm, a.samples, a.yaws, a.seed
out_dir = os.path.abspath(a.out_dir) if a.out_dir else None
ws_dir = mc_robogami_workspace(a.mc_robogami); os.chdir(ws_dir)
import robogami_workspace as W

cfg = W.load_config('workspaces.yaml')
arm = dict(cfg['arms'][arm_name]); arm['samples'] = samples
arm.pop('yaw', None)  # the yaws come from --yaws
variants = sorted(set(arm['modules']))
base_sets = {v: W.module_set(cfg, v) for v in variants}
names = list(cfg['cases']); gravities = [W.G * np.asarray(cfg['cases'][n]) for n in names]
xi = names.index('x_up')
frac = cfg['torque']['stall_fraction']

def Rz(deg):
    a = np.radians(deg); T = np.eye(4); T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]; return T

for combo in combos.split(';'):
    yaws = [float(y) for y in combo.split(',')]
    assert len(yaws) == len(arm['modules']) - 1
    # distinct keys per position in the chain (the same size can appear twice)
    sets, mods = {}, []
    for k, v in enumerate(arm['modules']):
        s = dict(base_sets[v])
        if k < len(yaws): s['T_top'] = s['T_top'] @ Rz(yaws[k])
        sets[f'{v}{k}'] = s; mods.append(f'{v}{k}')
    a = dict(arm); a['modules'] = mods
    rng = np.random.default_rng(seed)
    t0 = time.time()
    # arm_samples matches 'alike' configurations by motor values: same as with the real sizes
    idx = W.arm_samples(cfg, a, sets, rng)
    pos, axis, ratio = W.arm_poses_and_torques(cfg, a, sets, idx, gravities)
    idx, pos, axis, ratio = W.refine_boundary(cfg, a, sets, idx, pos, axis, ratio, gravities, rng)
    size = float(arm['voxel'])
    origin = pos.min(0) - 2 * size
    shape = tuple(np.floor((pos.max(0) + 2 * size - origin) / size).astype(int) + 1)
    bins = W.direction_bins(64)
    out = []
    for ok in (np.ones(len(pos), bool), ratio[xi] <= frac):
        occ, _ = W.voxelize(pos[ok], axis[ok], size, origin, shape, bins, int(cfg.get('voxel_closing', 1)))
        out.append(occ.sum() * size ** 3 * 1e6)
        if out_dir and len(out) == 1:
            os.makedirs(out_dir, exist_ok=True)
            np.savez_compressed(os.path.join(out_dir, f"{arm_name}_{'_'.join(f'{y:g}' for y in yaws)}_s{seed}.npz"),
                                centres=origin + (np.argwhere(occ) + 0.5) * size, voxel=size)
    reach = np.linalg.norm(pos, axis=1).max()
    print(f'yaws {yaws} seed {seed}: geometric {out[0]:.0f} cm3, x_up {out[1]:.0f} cm3, max reach {reach*1000:.0f} mm, '
          f'max x_up torque {ratio[xi].max()*100:.0f}% ({len(pos)} samples, {time.time()-t0:.0f} s)', flush=True)
