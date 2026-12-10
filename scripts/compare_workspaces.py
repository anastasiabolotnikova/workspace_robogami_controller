#!/usr/bin/env python3
"""Where two workspaces of mc_robogami differ: cells of one more than one cell (or --tolerance cells) outside the other,
by height above the base, distance from the axis and azimuth (base frame).

  python3 scripts/compare_workspaces.py [--old B-M-S] [--new B-M-S-yaw60] [--case geometric]

(results/B-M-S-yaw60_vs_B-M-S.txt)"""
import argparse, os, sys
import numpy as np
from scipy import ndimage

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def mc_robogami_workspace(path=None):
    """mc_robogami's workspace folder (next to this repo, $MC_ROBOGAMI_DIR or --mc-robogami); puts its scripts on the path"""
    path = path or os.environ.get('MC_ROBOGAMI_DIR') or os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
    ws_dir = os.path.join(os.path.abspath(path), 'workspace')
    sys.path.insert(0, os.path.join(ws_dir, 'scripts'))
    return ws_dir


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--old', default='B-M-S'); ap.add_argument('--new', default='B-M-S-yaw60')
ap.add_argument('--case', default='geometric'); ap.add_argument('--tolerance', type=float, default=1.0)
ap.add_argument('--mc-robogami')
a = ap.parse_args()
ws_dir = mc_robogami_workspace(a.mc_robogami)
import robogami_workspace as rw
old, new = (rw.Workspace.load(os.path.join(ws_dir, 'data', f'{n}.npz')) for n in (a.old, a.new))


def centres(ws):
    occ, _ = ws._grids(a.case)
    return ws.origin + (np.argwhere(occ) + 0.5) * ws.voxel


def outside(ws, P):
    """Distance of points to ws (0 inside; inf beyond its grid)"""
    occ, _ = ws._grids(a.case)
    edt = ndimage.distance_transform_edt(~occ) * ws.voxel
    ijk = np.floor((P - ws.origin) / ws.voxel).astype(int)
    inb = np.all((ijk >= 0) & (ijk < np.array(occ.shape)), 1)
    d = np.full(len(P), np.inf)
    d[inb] = edt[tuple(ijk[inb].T)]
    return d


Po, Pn = centres(old), centres(new)
v, cell = old.voxel, old.voxel ** 3 * 1e6
lost, gained = outside(new, Po) > a.tolerance * v, outside(old, Pn) > a.tolerance * v
print(f'{a.old} {len(Po) * cell:.0f} cm3, {a.new} {len(Pn) * cell:.0f} cm3 ({a.case}); cells more than '
      f'{a.tolerance:g} cell ({a.tolerance * v * 1000:.0f} mm) outside the other:')
for label, P, m in (('lost', Po, lost), ('gained', Pn, gained)):
    p = P[m]
    r, z = np.hypot(p[:, 0], p[:, 1]), p[:, 2]
    phi = np.degrees(np.arctan2(p[:, 1], p[:, 0])) % 360
    print(f'{label}: {m.sum() * cell:.0f} cm3 ({100 * m.sum() / len(Po):.1f}% of {a.old}); height {np.percentile(z, 5) * 1000:.0f}'
          f'-{np.percentile(z, 95) * 1000:.0f} mm, from the axis {np.percentile(r, 5) * 1000:.0f}-'
          f'{np.percentile(r, 95) * 1000:.0f} mm (5-95 %)')
    zb = np.linspace(Po[:, 2].min(), Po[:, 2].max() + 1e-9, 9)
    print('   by height (mm): ' + ', '.join(f'{zb[i] * 1000:.0f}-{zb[i + 1] * 1000:.0f}: '
                                         f'{((z >= zb[i]) & (z < zb[i + 1])).sum() * cell:.0f}' for i in range(8)))
    h, _ = np.histogram(phi, bins=12, range=(0, 360))
    print('   by azimuth (30 deg bins from the base x axis): ' + ' '.join(f'{x * cell:.0f}' for x in h))
for name, P in ((a.old, Po), (a.new, Pn)):
    print(f'{name}: height {P[:, 2].min() * 1000:.0f}-{P[:, 2].max() * 1000:.0f} mm, max from the axis '
          f'{np.hypot(P[:, 0], P[:, 1]).max() * 1000:.0f} mm, x {P[:, 0].min() * 1000:.0f}-{P[:, 0].max() * 1000:.0f} mm')
