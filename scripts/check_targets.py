#!/usr/bin/env python3
"""Targets for the checking controller (WorkspaceRobogamiController) and comparison of its results with mc_robogami's
precomputed workspace (mc_robogami/workspace).

    check_targets.py targets --arm B-M-S --case x_up [--inside 15 --outside 15]
    check_targets.py compare --results results/B-M-S_x_up_targets_results.csv

mc_robogami's source folder: --mc-robogami, $MC_ROBOGAMI_DIR, or ../../../robot_modules/mc_robogami from this repo.
"""
import argparse
import csv
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def workspace_module(mc_robogami):
    path = mc_robogami or os.environ.get('MC_ROBOGAMI_DIR') or \
        os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
    sys.path.insert(0, os.path.join(path, 'workspace', 'scripts'))
    import robogami_workspace
    return robogami_workspace, os.path.join(path, 'workspace', 'data')


def make_targets(ws, case, n_inside, n_outside, seed, out_dir):
    """End-effector positions of feasible sampled configurations near the boundary (expected reachable) and empty
    cells just outside (expected unreachable), half of them where only the torque limit excludes them when there are
    such cells. Ordered as a short path."""
    from scipy import ndimage
    rng = np.random.default_rng(seed)
    v = ws.voxel
    occ, _ = ws._grids(case)
    pos = ws.d['sample_pos'][ws.sample_feasible(case)]
    dist = np.array([ws.distance_to_boundary(p, case) for p in pos])
    near = pos[(dist < -1.0 * v) & (dist > -3.5 * v)]
    inside = near[rng.choice(len(near), min(n_inside, len(near)), replace=False)]

    edt_out = ndimage.distance_transform_edt(~occ) * v
    shell = (edt_out >= 1.5 * v) & (edt_out <= 3.0 * v)
    torque_only = shell & ws.d['occ_geometric'] if case != 'geometric' else np.zeros_like(shell)
    cells = {'torque': np.argwhere(torque_only), 'outside': np.argwhere(shell & ~torque_only)}
    n_torque = min(len(cells['torque']), n_outside // 2)
    outside, kinds = [], []
    for kind, n in (('torque', n_torque), ('outside', n_outside - n_torque)):
        c = cells[kind]
        if len(c) and n:
            pick = c[rng.choice(len(c), min(n, len(c)), replace=False)]
            outside.append(ws.origin + (pick + 0.5) * v)
            kinds += [kind] * len(pick)
    outside = np.vstack(outside) if outside else np.zeros((0, 3))

    P = np.vstack([inside, outside])
    kind = ['inside'] * len(inside) + kinds
    # greedy nearest-neighbour path from the highest target (the arm starts stretched out along its axis)
    order, left = [int(np.argmax(P[:, 2]))], set(range(len(P)))
    left.discard(order[0])
    while left:
        last = P[order[-1]]
        nxt = min(left, key=lambda i: np.linalg.norm(P[i] - last))
        order.append(nxt)
        left.discard(nxt)
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f'{ws.header["arm"]}_{case}_targets.csv')
    with open(out, 'w') as f:
        f.write('x,y,z,expected,kind,model_distance\n')
        for i in order:
            f.write(f'{P[i, 0]:.5f},{P[i, 1]:.5f},{P[i, 2]:.5f},{int(kind[i] == "inside")},{kind[i]},'
                    f'{ws.distance_to_boundary(P[i], case):.5f}\n')
    print(f'wrote {out}: {len(inside)} inside, {kinds.count("torque")} outside by torque only, '
          f'{kinds.count("outside")} outside')
    print(f'controller config: modules {ws.header["modules"]}, dynamics.enabled {case != "geometric"}, '
          f'stallTorqueFraction {ws.stall_fraction:g}, a torsoTiltDeg whose gravity matches case {case}')
    return out


def compare(path, tolerance):
    """Model vs controller (a <targets>_results.csv written by RobogamiWorkspaceTargets)"""
    rows = list(csv.DictReader(open(path)))
    print(f'{path}: {len(rows)} targets, reached = final error < {tolerance * 1000:.1f} mm')
    print(f'{"kind":8s} {"n":>3s} {"reached":>8s} {"error mm (median, max)":>24s} {"max torque/stall":>17s}')
    kinds = ['inside', 'torque', 'outside'] + sorted({x['kind'] for x in rows} - {'inside', 'torque', 'outside'})
    for kind in kinds:   # e.g. gain (scripts/gain_targets.py)
        r = [x for x in rows if x['kind'] == kind]
        if not r:
            continue
        err = np.array([float(x['error']) for x in r]) * 1000
        ratio = np.array([float(x['max_torque_stall_ratio']) for x in r])
        print(f'{kind:8s} {len(r):3d} {int((err < tolerance * 1000).sum()):8d} {np.median(err):12.1f} {err.max():10.1f} '
              f'{ratio.max():17.2f}')
    bad = [x for x in rows if (float(x['error']) < tolerance) != (x['expected'] == '1')]
    for x in bad:
        print(f'  disagrees: {x["kind"]} target ({float(x["x"]) * 1000:.0f}, {float(x["y"]) * 1000:.0f}, '
              f'{float(x["z"]) * 1000:.0f}) mm, model distance {float(x["model_distance"]) * 1000:+.0f} mm, '
              f'reached error {float(x["error"]) * 1000:.1f} mm, settled {x["settled"]}')
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['targets', 'compare'])
    ap.add_argument('--mc-robogami', help="mc_robogami's source folder")
    ap.add_argument('--arm', help='targets: arm name (mc_robogami/workspace/workspaces.yaml)')
    ap.add_argument('--data-dir', help="targets: folder of the arm's .npz (default: mc_robogami/workspace/data)")
    ap.add_argument('--case', default='geometric', help='targets: workspace case (geometric, x_up, ...)')
    ap.add_argument('--inside', type=int, default=15, help='targets: number of reachable targets')
    ap.add_argument('--outside', type=int, default=15, help='targets: number of unreachable targets')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--results', help='compare: <targets>_results.csv from the controller')
    ap.add_argument('--tolerance', type=float, default=0.005, help='compare: reached when the error is below (m)')
    a = ap.parse_args()
    if a.command == 'compare':
        compare(a.results, a.tolerance)
        return
    rw, data = workspace_module(a.mc_robogami)
    ws = rw.Workspace.load(os.path.join(a.data_dir or data, f'{a.arm}.npz'))
    make_targets(ws, a.case, a.inside, a.outside, a.seed, os.path.join(REPO, 'results'))


if __name__ == '__main__':
    main()
