#!/usr/bin/env python3
"""A workspace configuration reaching a target within the torque limit, as a start posture for the controller
(initialPostureFile), to check a target the controller missed from its default start.

    start_configuration.py --results results/B-M-M-S_x_up_tilt45_results.csv [--miss 0]
    start_configuration.py --arm B-M-M-S --case x_up_tilt45 --target 0.162 0.227 0.283

Writes results/<arm>_<case>_start<k>_posture.yaml (initialPosture) and ..._target.csv (that one target). The search
starts from the random configurations closest to the target and moves one module one grid step at a time,
minimizing  distance + 2 m * max(0, torque/stall - limit). The hinges l2TopMove/l3TopMove are written in
mc_robogami's convention (from its default stance).

mc_robogami's source folder: --mc-robogami, $MC_ROBOGAMI_DIR, or ../../robot_modules/mc_robogami from this repo.
"""
import argparse
import csv
import math
import os
import re
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CASE_RE = re.compile(r'^(?P<arm>[BMS](?:-[BMS])*)_(?P<case>.+)_results\.csv$')


def load_modules(mc_robogami):
    path = mc_robogami or os.environ.get('MC_ROBOGAMI_DIR') or \
        os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
    sys.path.insert(0, os.path.join(path, 'workspace', 'scripts'))
    import robogami_kinematics
    import robogami_workspace
    return robogami_workspace, robogami_kinematics, os.path.join(path, 'workspace', 'workspaces.yaml')


def top_base_angle(m, stance_top_height):
    """The legs' top hinge angle in mc_robogami's default stance (src/robogami.in.cpp), from which its l2TopMove and
    l3TopMove are measured"""
    p0, o, tp = m.origins['l1'], m.origins['leg1_joint'], m.origins['leg1TopPlate_joint']
    L = float(np.linalg.norm(m.origins['l1topBase']))
    d = float(np.linalg.norm(m.origins['topCenter'])) - math.hypot(p0[0], p0[1])
    H = stance_top_height + tp[2] - p0[2]
    D = math.hypot(d, H)
    arm = L - o[0]
    R = math.hypot(arm, o[2])
    leg = math.atan2(H, d) - math.acos((D * D + R * R - L * L) / (2 * D * R)) - math.atan2(o[2], arm)
    b = math.atan2(H - arm * math.sin(leg) - o[2] * math.cos(leg), d - arm * math.cos(leg) + o[2] * math.sin(leg))
    return math.pi - b


def search(rw, cfg, arm, sets, target, gravity, limit, rng, n_random=8, n_seeds=40, max_steps=200):
    mods = arm['modules']
    nbs = {v: rw.grid_neighbours(sets[v]['motors']) for v in set(mods)}
    sizes = [len(sets[v]['motors']) for v in mods]

    def cost(idx):
        pos, _, ratio = rw.arm_poses_and_torques(cfg, arm, sets, [np.asarray(i) for i in idx], [gravity])
        return np.linalg.norm(pos - target, axis=1) + 2.0 * np.maximum(0.0, ratio[0] - limit), pos, ratio[0]

    seeds = []
    for _ in range(n_random):
        idx = [rng.integers(0, s, 1000000) for s in sizes]
        f, _, _ = cost(idx)
        seeds += [(f[i], [int(k[i]) for k in idx]) for i in np.argsort(f)[:n_seeds // 2]]
    found = []
    for _, cur in sorted(seeds)[:n_seeds]:
        for _ in range(max_steps):
            cands = [cur] + [cur[:k] + [int(j)] + cur[k + 1:] for k, v in enumerate(mods) for j in nbs[v][cur[k]] if j >= 0]
            f, pos, ratio = cost(np.array(cands).T)
            b = int(np.argmin(f))
            if b == 0:
                break
            cur = cands[b]
        found.append((float(f[0]), float(np.linalg.norm(pos[0] - target)), float(ratio[0]), cur))
    return min(found)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--results', help='a <arm>_<case>_results.csv: start configuration for one of its missed inside targets')
    ap.add_argument('--miss', type=int, default=0, help='with --results: which missed inside target (in file order)')
    ap.add_argument('--tolerance', type=float, default=0.005, help='with --results: missed when the error is above (m)')
    ap.add_argument('--arm', help='arm name (mc_robogami/workspace/workspaces.yaml), from --results by default')
    ap.add_argument('--case', help='workspace case, from --results by default')
    ap.add_argument('--target', type=float, nargs=3, help='target (m, arm base frame) instead of --results')
    ap.add_argument('--limit', type=float, default=0.29, help='torque/stall wanted, below the controller\'s 0.30')
    ap.add_argument('--seed', type=int, default=2)
    ap.add_argument('--out-dir', default=os.path.join(REPO, 'results'))
    ap.add_argument('--mc-robogami', help="mc_robogami's source folder")
    a = ap.parse_args()

    rw, rk, cfg_path = load_modules(a.mc_robogami)
    cfg = rw.load_config(cfg_path)
    arm_name, case, model_distance = a.arm, a.case, None
    if a.results:
        m = CASE_RE.match(os.path.basename(a.results))
        if m:
            arm_name, case = arm_name or m['arm'], case or m['case']
        missed = [r for r in csv.DictReader(open(a.results))
                  if r['kind'] == 'inside' and float(r['error']) > a.tolerance]
        if not missed:
            sys.exit(f'{a.results}: no missed inside target')
        r = missed[a.miss]
        target = np.array([float(r['x']), float(r['y']), float(r['z'])])
        model_distance = r['model_distance']
        print(f'missed target {a.miss + 1}/{len(missed)}: {np.round(target * 1000, 1)} mm, '
              f'controller error {float(r["error"]) * 1000:.1f} mm')
    elif a.target:
        target = np.array(a.target)
    else:
        sys.exit('--results or --target')
    if not arm_name or not case:
        sys.exit('--arm and --case (not found in the results file name)')
    arm = cfg['arms'][arm_name]
    gravity = rw.G * np.asarray(cfg['cases'][case])
    sets = {v: rw.module_set(cfg, v) for v in set(arm['modules'])}

    _, dist, ratio, idx = search(rw, cfg, arm, sets, target, gravity, a.limit, np.random.default_rng(a.seed))
    print(f'configuration: tip {dist * 1000:.2f} mm from the target, torque {ratio * 100:.1f}% of stall '
          f'(case {case})')
    if ratio > cfg['torque']['stall_fraction'] + 1e-9 or dist > 0.005:
        print('warning: no configuration within 5 mm and the stall fraction found')

    stance_top_height = rw.robogami_constants()['stanceTopHeight']
    lines = [f'# {arm_name} {case}: workspace configuration {dist * 1000:.2f} mm from target '
             f'{np.round(target, 5).tolist()} m at {ratio * 100:.1f}% of stall (scripts/start_configuration.py)',
             'initialPosture:']
    for k, (v, i) in enumerate(zip(arm['modules'], idx)):
        m = rk.Module(os.path.join(cfg['urdf_dir'], f'robogami_{v}.urdf'))
        mot = sets[v]['motors'][i][None]
        s = m.solve(mot, margin=cfg['joint_security_fraction'])
        if not s['ok'][0]:
            sys.exit(f'module {k + 1} ({v}): configuration {i} does not solve')
        q = {n: float(mot[0, j]) for j, n in enumerate(rk.MOTORS)}
        q.update({n: float(s['p'][0, j]) for j, n in enumerate(rk.PASSIVE)})
        tb = top_base_angle(m, stance_top_height)
        q.update({n: float(s['hinge'][n][0]) - tb for n in ('l2TopMove', 'l3TopMove')})
        lines.append(f'  robogami_{k + 1}: {{' + ', '.join(f'{n}: {x:.8f}' for n, x in q.items()) + '}')

    os.makedirs(a.out_dir, exist_ok=True)
    stem = os.path.join(a.out_dir, f'{arm_name}_{case}_start{a.miss if a.results else "_target"}')
    with open(stem + '_posture.yaml', 'w') as f:
        f.write('\n'.join(lines) + '\n')
    with open(stem + '_target.csv', 'w') as f:
        md = model_distance if model_distance is not None else ''
        f.write('x,y,z,expected,kind,model_distance\n')
        f.write(f'{target[0]:.5f},{target[1]:.5f},{target[2]:.5f},1,inside,{md}\n')
    print(f'wrote {stem}_posture.yaml and {stem}_target.csv')
    print(f'controller config: modules {arm["modules"]}, the torsoTiltDeg of case {case}, '
          f'initialPostureFile: "{stem}_posture.yaml", CheckTargets.targetsFile: "{stem}_target.csv"')


if __name__ == '__main__':
    main()
