#!/usr/bin/env python3
"""Model vs mc_rtc motor torques at the end of each target of a WorkspaceRobogamiController run (a check of
mc_robogami's workspace torque model; needs a run with dynamics enabled).

  python3 scripts/torque_compare.py LOG TARGETS_CSV --case x_up --modules big medium medium small [--yaw 0 0 0]

LOG: the run's .bin log (logs/mc-control-WorkspaceRobogamiController-*.bin) or a CSV of it (mc_bin_to_log). For each
target, the logged motor angles of every module (last sample of the target) go through the Python model's closed
chains and static torques for the case's gravity; compared with the controller's maxTorqueStallRatio and tauOut.
Columns: controller max ratio, max |tauOut| / stall, model max ratio, largest gap between the logged and the model's
passive joints (rad), then per module the max |tauOut| / stall (%)."""
import argparse
import csv
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('log'); ap.add_argument('targets')
ap.add_argument('--case', required=True, help='workspace case: its gravity (x_up, x_up_tilt45, ...)')
ap.add_argument('--modules', nargs='+', required=True, help='module sizes, base to tip')
ap.add_argument('--yaw', nargs='*', type=float, help='connection yaws, deg (default 0)')
ap.add_argument('--mc-robogami', help="mc_robogami's source folder")
a = ap.parse_args()
path = a.mc_robogami or os.environ.get('MC_ROBOGAMI_DIR') or os.path.join(REPO, '..', '..', 'robot_modules', 'mc_robogami')
ws_dir = os.path.join(os.path.abspath(path), 'workspace')
sys.path.insert(0, os.path.join(ws_dir, 'scripts'))
import robogami_workspace as rw  # noqa: E402
from robogami_kinematics import Module, PASSIVE  # noqa: E402

cfg = rw.load_config(os.path.join(ws_dir, 'workspaces.yaml'))
g = rw.G * np.asarray(cfg['cases'][a.case])
QORDER = ['l1', 'x_l1rotx', 'x_l1roty', 'x_l1top', 'l1topBase', 'l2', 'x_l2rotx', 'x_l2roty', 'x_l2top', 'l2TopMove',
          'l3', 'x_l3rotx', 'x_l3roty', 'x_l3top', 'l3TopMove']
MOT = [QORDER.index(m) for m in ('l1', 'l2', 'l3')]

if a.log.endswith('.bin'):
    import mc_log_ui
    d = mc_log_ui.read_log(a.log)
else:
    d = np.genfromtxt(a.log, delimiter=';', names=True)
idx = np.asarray(d['WorkspaceTargets_index']).astype(int)
rows = list(csv.DictReader(open(a.targets)))
mods = [Module(os.path.join(cfg['urdf_dir'], f'robogami_{v}.urdf')) for v in a.modules]


def q(i, k):
    return np.array([d[f'robogami_{i + 1}_qOut_{j}'][k] for j in range(15)])


def tau(i, k):
    return np.array([d[f'robogami_{i + 1}_tauOut_{j}'][k] for j in range(15)])


print(f'{"t":>2s} {"kind":7s} {"ctrl max":>8s} {"tauOut max":>10s} {"model":>6s} {"passive |dq| max":>16s}  '
      'per module max |tauOut| (% of stall)')
for t in range(len(rows)):
    ks = np.nonzero(idx == t)[0]
    if not len(ks):
        continue
    k = ks[-1]
    sets, worst_log, permodule_log, passive_err = {}, 0.0, [], 0.0
    for i, m in enumerate(mods):
        qi = q(i, k)
        mot = qi[MOT][None, :]
        s = m.solve(mot)
        pl = np.array([qi[QORDER.index(n)] for n in PASSIVE])
        passive_err = max(passive_err, float(np.abs(s['p'][0] - pl).max()) if s['closed'][0] else np.inf)
        st = m.statics(mot, s['p'])
        sets[f'm{i}'] = dict(T_top=st['T_top'], mc=st['mc'], dmc=st['dmc'], J_top=st['J_top'], mass=np.float64(m.mass),
                             stall=m.stall)
        r = np.abs(tau(i, k)[MOT]) / m.stall
        permodule_log.append(r)
        worst_log = max(worst_log, r.max())
    arm = dict(modules=[f'm{i}' for i in range(len(mods))])
    if a.yaw:
        arm['yaw'] = a.yaw
    _, _, ratio = rw.arm_poses_and_torques(cfg, arm, sets, [np.array([0])] * len(mods), [g])
    print(f'{t + 1:2d} {rows[t]["kind"]:7s} {d["maxTorqueStallRatio"][k] * 100:7.1f}% {worst_log * 100:9.1f}% '
          f'{ratio[0][0] * 100:5.1f}% {passive_err:16.2e}  ' + ' '.join(f'{100 * x.max():4.0f}' for x in permodule_log))
