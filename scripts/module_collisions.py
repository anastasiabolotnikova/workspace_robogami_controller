#!/usr/bin/env python3
"""Collisions between adjacent modules of an arm, with connection yaws (as yaw_sweep.py). The links' convex hulls
(robogami_description convex/, at the visual origins as mc_rtc places them), bounding spheres to prune, then sch
distances (mc_rtc's venv). Excluded: the bolted plates (lower top / upper base) and pairs touching at the stance (the
lower module's upper legs touch the upper module's base plate by 0.6 mm).

  python3 scripts/module_collisions.py --yaws "0,0;60,0" [--arm B-M-S] [--samples 300000] [--margin 0]

Prints the share of samples colliding (20 000 random ones) and the volume without colliding configurations: per cell,
one collision-free sample keeps it (results/B-M-S_module_collisions.txt)."""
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
ap.add_argument('--margin', type=float, default=0.0, help='m, closer than this counts as a collision')
ap.add_argument('--mc-robogami')
a = ap.parse_args()
arm_name, samples, combos, margin = a.arm, a.samples, a.yaws, a.margin
ws_dir = mc_robogami_workspace(a.mc_robogami); os.chdir(ws_dir)
import robogami_workspace as W
from robogami_kinematics import Module
import sch, sva, eigen

cfg = W.load_config('workspaces.yaml')
arm = dict(cfg['arms'][arm_name]); arm['samples'] = samples
arm.pop('yaw', None)  # the yaws come from --yaws
names = list(cfg['cases']); gravities = [W.G * np.asarray(cfg['cases'][n]) for n in names]
LINKS = ['base', 'top'] + [f'leg{i}' for i in (1, 2, 3)] + [f'leg{i}top' for i in (1, 2, 3)]

class Size:
    def __init__(self, v):
        self.set = W.module_set(cfg, v)
        m = Module(os.path.join(cfg['urdf_dir'], f'robogami_{v}.urdf'))
        mot = self.set['motors']
        s = m.solve(mot, margin=cfg['joint_security_fraction'])
        assert s['ok'].all(), v
        X = m.fk(m._q(mot, s['p']), all_links=True)
        cdir = os.path.join(os.path.dirname(m.urdf_path), '..', 'convex', m.name)
        self.T, self.c, self.r, self.obj = {}, {}, {}, {}
        for l in LINKS:
            Tv = m.visual_origin.get(l, np.eye(4))
            self.T[l] = X[l] @ Tv                                    # hull frame in the module base frame (N,4,4)
            v_ = m.hulls[l]; c = (v_.min(0) + v_.max(0)) / 2
            self.c[l] = self.T[l][:, :3, :3] @ c + self.T[l][:, :3, 3]   # sphere centre (N,3)
            self.r[l] = np.linalg.norm(v_ - c, axis=1).max()
            self.obj[l] = sch.Polyhedron(os.path.join(cdir, f'{l}-ch.txt').encode())
        # stance index: the configuration closest to all motors equal at the mean of the range
        self.stance = int(np.argmin(np.linalg.norm(mot - np.median(mot, 0), axis=1)))
        print(f'  {v}: {len(mot)} configurations, hull radii ' + ', '.join(f'{l} {self.r[l]*1000:.0f}' for l in LINKS))

def Rz(deg):
    a = np.radians(deg); T = np.eye(4); T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]; return T

def pt(T):
    return sva.PTransformd(eigen.Matrix3d(np.ascontiguousarray(T[:3, :3].T)), eigen.Vector3d(*T[:3, 3]))

def dist(A, la, TA, B, lb, TB):
    A.obj[la].transform(pt(TA)); B.obj[lb].transform(pt(TB))
    d2 = sch.CD_Pair(A.obj[la], B.obj[lb]).distance()
    return np.sqrt(d2) if d2 >= 0 else -np.sqrt(-d2)

def pairs_for(A, B, yaw):
    """Link pairs (lower, upper) to check: all but the bolted plates and pairs touching at both stances"""
    out = []
    i, j = A.stance, B.stance
    U = A.set['T_top'][i] @ Rz(yaw)
    for la in LINKS:
        for lb in LINKS:
            if (la, lb) == ('top', 'base'):
                continue
            d = dist(A, la, A.T[la][i], B, lb, U @ B.T[lb][j])
            if d <= margin:
                print(f'    stance contact {la}/{lb}: {d*1000:.1f} mm, excluded'); continue
            out.append((la, lb))
    return out

def sample_hits(conns, idx, k, counts):
    """Sample k collides at any connection (conns: (A, B, yaw, pairs) per connection); counts colliding pairs"""
    for c, (A, B, yaw, pairs) in enumerate(conns):
        ia, ib = idx[c][k], idx[c + 1][k]
        U = A.set['T_top'][ia] @ Rz(yaw)
        for la, lb in pairs:
            cb = U[:3, :3] @ B.c[lb][ib] + U[:3, 3]
            if np.linalg.norm(A.c[la][ia] - cb) >= A.r[la] + B.r[lb] + margin:
                continue
            if dist(A, la, A.T[la][ia], B, lb, U @ B.T[lb][ib]) < margin:
                counts[(c + 1, la, lb)] = counts.get((c + 1, la, lb), 0) + 1
                return True
    return False

print('module sizes:')
sizes = {v: Size(v) for v in sorted(set(arm['modules']))}
mods = [sizes[v] for v in arm['modules']]
for combo in combos.split(';'):
    yaws = [float(y) for y in combo.split(',')]
    t0 = time.time()
    sets, keys = {}, []
    for k, v in enumerate(arm['modules']):
        s = dict(sizes[v].set)
        if k < len(yaws): s['T_top'] = s['T_top'] @ Rz(yaws[k])
        sets[f'{v}{k}'] = s; keys.append(f'{v}{k}')
    a = dict(arm); a['modules'] = keys
    rng = np.random.default_rng(0)
    idx = W.arm_samples(cfg, a, sets, rng)
    pos, axis, ratio = W.arm_poses_and_torques(cfg, a, sets, idx, gravities)
    idx, pos, axis, ratio = W.refine_boundary(cfg, a, sets, idx, pos, axis, ratio, gravities, rng)
    conns = [(mods[c], mods[c + 1], yaws[c], pairs_for(mods[c], mods[c + 1], yaws[c])) for c in range(len(yaws))]
    # collision rate on a random subset
    counts = {}
    sub = rng.choice(len(pos), min(20000, len(pos)), replace=False)
    rate = np.mean([sample_hits(conns, idx, k, counts) for k in sub])
    top = sorted(counts.items(), key=lambda kv: -kv[1])[:6]
    print(f'    {rate*100:.1f}% of samples collide (subset of {len(sub)}); first colliding pairs: ' +
          ', '.join(f'joint {c} {la}/{lb} {n}' for (c, la, lb), n in top), flush=True)
    # per voxel: one collision-free sample keeps it (samples tried in random order, at most KMAX)
    KMAX = 200
    size = float(arm['voxel'])
    ijk = np.floor((pos - pos.min(0)) / size).astype(np.int64)
    key = (ijk[:, 0] * 100000 + ijk[:, 1]) * 100000 + ijk[:, 2]
    order = rng.permutation(len(pos))
    order = order[np.argsort(key[order], kind='stable')]
    starts = np.r_[0, np.nonzero(np.diff(key[order]))[0] + 1, len(order)]
    free = np.zeros(len(pos), bool); capped = 0; tested = 0
    for a_, b_ in zip(starts[:-1], starts[1:]):
        found = False
        for k in order[a_:min(b_, a_ + KMAX)]:
            tested += 1
            if not sample_hits(conns, idx, k, {}):
                free[k] = True; found = True; break
        if not found and b_ - a_ > KMAX: capped += 1
    print(f'    {len(starts) - 1} cells, {tested} samples tested, {capped} cells gave up after {KMAX}', flush=True)
    size = float(arm['voxel'])
    origin = pos.min(0) - 2 * size
    shape = tuple(np.floor((pos.max(0) + 2 * size - origin) / size).astype(int) + 1)
    bins = W.direction_bins(64)
    vol = []
    for ok in (np.ones(len(pos), bool), free):
        occ, _ = W.voxelize(pos[ok], axis[ok], size, origin, shape, bins, int(cfg.get('voxel_closing', 1)))
        vol.append(occ.sum() * size ** 3 * 1e6)
    print(f'yaws {yaws} margin {margin*1000:g} mm: volume {vol[0]:.0f} cm3, without inter-module collisions '
          f'{vol[1]:.0f} cm3 ({100*(vol[1]/vol[0]-1):+.1f}%) ({len(pos)} samples, {time.time()-t0:.0f} s)', flush=True)
