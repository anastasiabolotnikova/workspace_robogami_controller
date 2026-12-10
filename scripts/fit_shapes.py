#!/usr/bin/env python3
"""Simple geometric shapes approximating mc_robogami's arm workspaces, fitted to the voxel grids.

    fit_shapes.py [--arms B B-M B-M-S] [--case geometric] [--plot] [--html] [--reuse]

Shapes, all about the arm base's z axis (x = y = 0), with r = hypot(x, y):
  ellipsoid        (r/a)^2 + ((z - z0)/c)^2 <= 1
  half_ellipsoid   the same, z >= z0 only (flat base at z0, dome up)
  superellipsoid   |r/a|^p + |(z - z0)/c|^q <= 1, with c and q differing above (top) and below (bottom) z0
and each of them "_3lobed": a(phi) = a (1 + e cos(3 phi)), the three-lobed cross-section of the modules' three
legs (e > 0: lobes at phi = 0, 120, 240 deg; e < 0: at 60, 180, 300 deg).

Each shape maximizes the intersection over union (IoU) with the workspace's cells; "missed" is the workspace volume
outside the shape and "extra" the shape volume outside the workspace, both relative to the workspace volume. Writes
results/workspace_shapes.json (merged with the arms/cases already there); with --plot,
results/<arm>_<case>_shape.png (the best non-lobed and best overall shapes on two cross-sections); with --html,
results/<arm>_<case>_shapes.html, an interactive 3D view in any browser (no other files or internet needed). --reuse
takes the saved fits instead of fitting again, when they were made from the same workspace data.

mc_robogami's source folder: --mc-robogami, $MC_ROBOGAMI_DIR, or ../../robot_modules/mc_robogami from this repo.
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.optimize import minimize

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARAMS = {
    'ellipsoid': ['z0', 'a', 'c'],
    'half_ellipsoid': ['z0', 'a', 'c'],
    'superellipsoid': ['z0', 'a', 'c_top', 'c_bottom', 'p', 'q_top', 'q_bottom'],
}


def workspace_module(mc_robogami):
    path = mc_robogami or os.environ.get('MC_ROBOGAMI_DIR') or \
        os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
    sys.path.insert(0, os.path.join(path, 'workspace', 'scripts'))
    import robogami_workspace
    return robogami_workspace, os.path.join(path, 'workspace', 'data')


def inside(kind, p, r, z, phi):
    """Shape membership of points (r, z, phi) for parameters p (PARAMS[kind], then e when lobed)"""
    base = kind.replace('_3lobed', '')
    n = len(PARAMS[base])
    p = np.asarray(p, float)
    a = abs(p[1]) * (1 + p[n] * np.cos(3 * phi)) if kind.endswith('_3lobed') else abs(p[1])
    dz = z - p[0]
    if base == 'superellipsoid':
        up = dz >= 0
        c = np.where(up, abs(p[2]), abs(p[3])) + 1e-12
        q = np.where(up, abs(p[5]), abs(p[6]))
        return np.abs(r / a) ** abs(p[4]) + np.abs(dz / c) ** q <= 1
    m = (r / a) ** 2 + (dz / abs(p[2])) ** 2 <= 1
    return m & (dz >= 0) if base == 'half_ellipsoid' else m


def fit(kind, r, z, phi, occ, starts):
    def iou(p):
        m = inside(kind, p, r, z, phi)
        return (m & occ).sum() / (m | occ).sum()
    best = None
    for x0 in starts:
        res = minimize(lambda p: -iou(p), x0, method='Nelder-Mead',
                       options=dict(maxiter=5000, xatol=1e-4, fatol=1e-5))
        if best is None or res.fun < best.fun:
            best = res
    return best.x


def workspace_grid(ws, case):
    """Cell centres G (N, 3), occupancy (N,), r, z, phi and the grid's dims, padded to hold larger shapes"""
    occ, _ = ws._grids(case)
    v = ws.voxel
    pad = 15
    occ = np.pad(occ, pad)
    G = ws.origin - pad * v + (np.indices(occ.shape).reshape(3, -1).T + 0.5) * v
    return G, occ.ravel(), np.hypot(G[:, 0], G[:, 1]), G[:, 2], np.arctan2(G[:, 1], G[:, 0]), occ.shape


def fit_workspace(ws, case):
    grid = workspace_grid(ws, case)
    G, occ, r, z, phi, _ = grid
    v = ws.voxel
    P_r, P_z = r[occ], z[occ]
    zw = P_z[np.argmax(P_r)]                            # height of the widest point
    R, H = P_r.max(), (P_z.max() - P_z.min()) / 2
    zmid = (P_z.max() + P_z.min()) / 2
    starts = {
        'ellipsoid': [[zmid, s * R, s * H] for s in (0.8, 1.0)],
        'half_ellipsoid': [[z0, s * R, P_z.max() - z0] for z0 in (P_z.min(), zw, zmid) for s in (0.9, 1.0)],
        'superellipsoid': [[zw, R, P_z.max() - zw, max(zw - P_z.min(), v), pr, 2.0, qb]
                           for pr in (1.5, 2.0, 3.0) for qb in (1.0, 2.0)],
    }
    out = {}
    for base in PARAMS:
        x = fit(base, r, z, phi, occ, starts[base])
        out[base] = x
        out[base + '_3lobed'] = fit(base + '_3lobed', r, z, phi, occ, [list(x) + [e] for e in (-0.12, 0.12)])
    shapes = {}
    for kind, x in out.items():
        m = inside(kind, x, r, z, phi)
        names = PARAMS[kind.replace('_3lobed', '')] + (['e'] if kind.endswith('_3lobed') else [])
        vals = [float(x[0])] + [abs(float(t)) for t in x[1:len(names) - kind.endswith('_3lobed')]]
        if kind.endswith('_3lobed'):
            vals.append(float(x[-1]))
        shapes[kind] = dict(params=dict(zip(names, [round(t, 5) for t in vals])),
                            iou=round(float((m & occ).sum() / (m | occ).sum()), 4),
                            missed=round(float((occ & ~m).sum() / occ.sum()), 4),
                            extra=round(float((m & ~occ).sum() / occ.sum()), 4),
                            volume_cm3=round(float(m.sum() * v ** 3 * 1e6), 1))
    return dict(voxel=v, volume_cm3=round(float(occ.sum() * v ** 3 * 1e6), 1), shapes=shapes), grid


def plot(path, title, res, grid, voxel):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    G, occ, r, z, phi, dims = grid
    X, O = G.reshape(dims + (3,)), occ.reshape(dims)
    simple = max((k for k in res['shapes'] if not k.endswith('_3lobed')), key=lambda k: res['shapes'][k]['iou'])
    best = max(res['shapes'], key=lambda k: res['shapes'][k]['iou'])
    masks = {k: inside(k, list(res['shapes'][k]['params'].values()), r, z, phi).reshape(dims) for k in (simple, best)}
    zs = res['shapes'][simple]['params']['z0']
    if simple == 'half_ellipsoid':                       # the base plane holds only part of the dome: a bit above it
        zs += 0.25 * res['shapes'][simple]['params']['c']
    jy = int(np.argmin(np.abs(X[0, :, 0, 1])))
    kz = int(np.argmin(np.abs(X[0, 0, :, 2] - zs)))
    views = [(O[:, jy, :], X[:, jy, :, 0], X[:, jy, :, 2], lambda m: m[:, jy, :], ('x', 'z'), 'y = 0'),
             (O[:, :, kz], X[:, :, kz, 0], X[:, :, kz, 1], lambda m: m[:, :, kz], ('x', 'y'),
              f'z = {X[0, 0, kz, 2] * 1000:.0f} mm')]
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.5))
    for ax, (o, U, V, cut, lab, ttl) in zip(axes, views):
        ax.contourf(U * 1000, V * 1000, o.astype(float), levels=[0.5, 1.5], colors=['0.8'])
        ax.contour(U * 1000, V * 1000, o.astype(float), levels=[0.5], colors=['0.45'], linewidths=0.8)
        ax.plot([], [], c='0.6', lw=6, label=f'workspace ({res["volume_cm3"]:.0f} cm3)')
        for kind, color in ((simple, 'C0'), (best, 'C3')):
            ax.contour(U * 1000, V * 1000, cut(masks[kind]).astype(float), levels=[0.5], colors=[color], linewidths=1.8)
            ax.plot([], [], c=color, label=f'{kind} (IoU {res["shapes"][kind]["iou"]:.2f})')
        ax.set_xlabel(f'{lab[0]} (mm)')
        ax.set_ylabel(f'{lab[1]} (mm)')
        ax.set_title(ttl)
        ax.set_aspect('equal')
        ax.legend(fontsize=8, loc='lower left')
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


COLORS = [(0.85, 0.2, 0.15), (0.1, 0.45, 0.85), (0.95, 0.6, 0.1), (0.2, 0.65, 0.3), (0.6, 0.3, 0.75),
          (0.0, 0.65, 0.7)]


def write_html(path, title, res, grid, voxel, boundary_mesh, compare=()):
    """Standalone interactive 3D view (scripts/shape_viewer.html): the workspace surface, every fitted shape and the
    compare workspaces ((name, occupancy, origin, voxel), same base frame: e.g. the arm without connection yaws)"""
    import base64
    G, occ, r, z, phi, dims = grid
    origin = G[0] - 0.5 * voxel

    def mesh(mask):
        v, t = boundary_mesh(mask.reshape(dims), origin, voxel)
        return dict(v=base64.b64encode(np.asarray(v * 1000, np.float32).tobytes()).decode(),
                    t=base64.b64encode(np.asarray(t, np.uint32).tobytes()).decode())

    ranked = sorted(res['shapes'], key=lambda k: -res['shapes'][k]['iou'])
    simple = next(k for k in ranked if not k.endswith('_3lobed'))
    meshes = [dict(name=f'workspace ({res["volume_cm3"]:.0f} cm3)', workspace=True, visible=True,
                   color=(0.55, 0.58, 0.62), **mesh(occ))]
    for name, c_occ, c_origin, c_voxel in compare:
        v, t = boundary_mesh(c_occ, c_origin, c_voxel)
        meshes.append(dict(name=f'{name} workspace ({c_occ.sum() * c_voxel ** 3 * 1e6:.0f} cm3)', compare=True,
                           visible=True, color=(0.85, 0.15, 0.65),
                           v=base64.b64encode(np.asarray(v * 1000, np.float32).tobytes()).decode(),
                           t=base64.b64encode(np.asarray(t, np.uint32).tobytes()).decode()))
    for i, kind in enumerate(ranked):
        s = res['shapes'][kind]
        meshes.append(dict(name=kind, visible=kind == simple and not compare, color=COLORS[i % len(COLORS)],
                           iou=s['iou'], missed=s['missed'], extra=s['extra'], params=s['params'],
                           **mesh(inside(kind, list(s['params'].values()), r, z, phi))))
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'shape_viewer.html')) as f:
        html = f.read()
    html = html.replace('__TITLE__', title).replace('__DATA__', json.dumps(dict(volume_cm3=res['volume_cm3'],
                                                                                 meshes=meshes)))
    with open(path, 'w') as f:
        f.write(html)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arms', nargs='+', default=['B', 'B-M', 'B-M-S', 'B-M-S-yaw60'])
    ap.add_argument('--case', default='geometric', help='workspace case (geometric, x_up, ...)')
    ap.add_argument('--plot', action='store_true', help='cross-sections, results/<arm>_<case>_shape.png')
    ap.add_argument('--html', action='store_true', help='interactive 3D view, results/<arm>_<case>_shapes.html')
    ap.add_argument('--reuse', action='store_true',
                    help='take the fits from results/workspace_shapes.json when made from the same workspace data')
    ap.add_argument('--out-dir', default=os.path.join(REPO, 'results'))
    ap.add_argument('--mc-robogami', help="mc_robogami's source folder")
    ap.add_argument('--compare', nargs='*', help='html: other arms to show with each arm (default: for an arm with '
                    'connection yaws, the same modules without, e.g. B-M-S for B-M-S-yaw60)')
    a = ap.parse_args()
    rw, data = workspace_module(a.mc_robogami)
    os.makedirs(a.out_dir, exist_ok=True)
    path = os.path.join(a.out_dir, 'workspace_shapes.json')
    allres = json.load(open(path)) if os.path.exists(path) else {}
    for arm in a.arms:
        ws = rw.Workspace.load(os.path.join(data, f'{arm}.npz'))
        made_from = dict(samples=ws.header['samples'], generated=ws.header['generated'],
                         joint_security_fraction=ws.header.get('joint_security_fraction'))
        old = allres.get(arm, {}).get(a.case)
        if a.reuse and old and old.get('generated_with') == made_from:
            res, grid = old, workspace_grid(ws, a.case)
            print(f'{arm} {a.case}: fits from {path}')
        else:
            if a.reuse:
                print(f'{arm} {a.case}: no saved fits from this workspace data, fitting')
            res, grid = fit_workspace(ws, a.case)
            res['generated_with'] = made_from
        allres.setdefault(arm, {})[a.case] = res
        print(f'{arm} {a.case} ({res["volume_cm3"]:.0f} cm3)')
        for kind, s in sorted(res['shapes'].items(), key=lambda kv: -kv[1]['iou']):
            prm = ', '.join(f'{n} {x * 1000:.0f}' if n in ('z0', 'a', 'c', 'c_top', 'c_bottom') else f'{n} {x:.2f}'
                            for n, x in s['params'].items())
            print(f'   {kind:22s} IoU {s["iou"]:.3f}  missed {s["missed"] * 100:4.1f}%  extra {s["extra"] * 100:4.1f}%  '
                  f'({prm}; lengths in mm)')
        if a.plot:
            png = os.path.join(a.out_dir, f'{arm}_{a.case}_shape.png')
            plot(png, f'{arm} workspace ({a.case}) and fitted shapes', res, grid, ws.voxel)
            print(f'   wrote {png}')
        if a.html:
            page = os.path.join(a.out_dir, f'{arm}_{a.case}_shapes.html')
            others = a.compare if a.compare is not None else \
                [rw.arm_name(ws.header['modules'])] if any(ws.header.get('yaw', [])) else []
            compare = []
            for o in others:
                if o == arm or not os.path.exists(os.path.join(data, f'{o}.npz')):
                    continue
                ow = rw.Workspace.load(os.path.join(data, f'{o}.npz'))
                compare.append((o, ow._grids(a.case)[0], ow.origin, ow.voxel))
            write_html(page, f'{arm} workspace ({a.case}) and fitted shapes', res, grid, ws.voxel, rw.boundary_mesh,
                       compare)
            print(f'   wrote {page} ({os.path.getsize(page) / 1e6:.1f} MB)')
    with open(path, 'w') as f:
        json.dump(allres, f, indent=2)
    print(f'wrote {path}')


if __name__ == '__main__':
    main()
