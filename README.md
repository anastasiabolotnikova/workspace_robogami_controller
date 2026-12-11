# workspace_robogami_controller

Checks mc_robogami's precomputed arm workspaces (`mc_robogami/workspace`, `<mc_robogami/workspace.h>`) in mc_rtc. A
Robogami arm (a chain of big / medium / small modules) worn on a torso's `Front` surface is driven to targets just
inside and just outside the workspace. Reaching the inside targets but not the outside ones confirms the model.

How the workspaces are computed, and how to regenerate them: `mc_robogami/workspace/README.md`.

## Running a check

```bash
source ~/.mc-rtc-venv/bin/activate
python3 scripts/check_targets.py targets --arm B-M-S --case x_up     # writes results/B-M-S_x_up_targets.csv
```

Set `modules`, `torsoTiltDeg` (the case's gravity: 0 for `x_up`, 45 for `x_up_tilt45`) and
`CheckTargets.targetsFile` in `etc/WorkspaceRobogamiController.in.yaml`, build and install the controller, and run
it. When it is done:

```bash
python3 scripts/check_targets.py compare --results results/B-M-S_x_up_targets_results.csv
```

Or, without installing, run it headless from the build tree (options and paths: the script's header):

```bash
scripts/run_headless.sh /tmp/run results/B-M-S-yaw60_x_up_targets.csv --modules "[big, medium, small]" --arm B-M-S-yaw60 --yaw "60.0, 0.0"
python3 scripts/check_targets.py compare --results /tmp/run/results.csv
python3 scripts/torque_compare.py /tmp/run/logs/*.bin results/B-M-S-yaw60_x_up_targets.csv --case x_up --modules big medium small --yaw 60 0
```

`torque_compare.py` compares the Python model's motor torques with the controller's at each target (needs dynamics on).

The script finds mc_robogami's source next to this repo (`../../robot_modules/mc_robogami`), or at
`$MC_ROBOGAMI_DIR` / `--mc-robogami`.

The targets file has:

- inside targets: positions of feasible sampled configurations, 1 to 3.5 cells inside the boundary;
- outside targets: 1.5 to 3 cells outside the boundary;
- "torque" targets, where any exist: inside the geometric workspace but outside the torque-limited one.

The controller holds the torso at `torsoTiltDeg` and uses the same torque limits as `pbvs_robogami_controller`
(`dynamics` block). It moves the end-effector to each target with a position task, waits until it settles or times
out, and logs the reached position, the error and the worst torque/stall ratio. At start it prints gravity in the
arm base frame and shows the workspace case for it in the GUI (`workspace` block; geometric without torque limits).
It warns if `stallTorqueFraction` differs from the one the workspace was made with.

## Starting from a workspace configuration

To check a target the controller missed, start the arm in a configuration from the model that reaches it:

```bash
python3 scripts/start_configuration.py --results results/B-M-M-S_x_up_tilt45_results.csv --miss 0
```

This writes `results/<arm>_<case>_start<k>_posture.yaml` (the model's joint angles for every module, closing the leg
chains) and `..._target.csv` (only that target). Set `initialPostureFile` to the first, `CheckTargets.targetsFile` to
the second and `modules`/`torsoTiltDeg` to the case's, and run as above. Raise `CheckTargets.minTime` (e.g. 6) to see it
hold. `initialPosture: {robogami_<i>: {joint: angle, ...}}` can also be set in the config directly.

## Turned connections

`connectionYawDeg` turns each module on the one below about the connection axis (deg, one per connection), as the
`yaw` of mc_robogami's arms. The study behind mc_robogami's `B-M-S-yaw60` (medium turned 60° on big):

| Step | Script | Result |
|---|---|---|
| volume vs yaw | `scripts/yaw_sweep.py --yaws "0,0;60,0;..."` | `results/B-M-S_yaw_sweep.csv` |
| collisions between modules | `scripts/module_collisions.py --yaws "0,0;60,0"` (mc_rtc's venv: sch) | `results/B-M-S_module_collisions.txt` |
| lost / gained regions | `scripts/compare_workspaces.py` | `results/B-M-S-yaw60_vs_B-M-S.txt` |
| mc_rtc: boundary targets | `scripts/check_targets.py targets --arm B-M-S-yaw60 --case x_up` | `results/B-M-S-yaw60_x_up_{targets,results}.csv` |
| mc_rtc: targets only the turned arm has | `scripts/gain_targets.py` | `results/B-M-S-yaw60_x_up_gain_targets.csv`, `..._gain_results.csv` (turned), `results/B-M-S_x_up_gain_results.csv` (unturned) |

For the mc_rtc runs set `connectionYawDeg: [60.0, 0.0]` (or `[0.0, 0.0]`), `workspace.arm: B-M-S-yaw60` and the
targets file. Results:
- **Turned arm:** 15/15 inside targets reached (0.2 mm), 0/15 outside (21-24 mm short), and 15/15 of the targets only
  it has.
- **Unturned arm:** misses those 15 by 19-37 mm.

`B-M-S-yaw30-30` (medium 30° on big, small 30° on medium), same steps: `results/B-M-S-yaw30-30_*`. No collisions
between modules; it loses half as much of B-M-S's lobe tips as `B-M-S-yaw60` and gains less between the lobes
(`..._vs_B-M-S.txt`, `..._vs_B-M-S-yaw60.txt`). With `connectionYawDeg: [30.0, 30.0]` and `workspace.arm:
B-M-S-yaw30-30`: 15/15 inside targets reached (0.2 mm), 0/15 outside (20-25 mm short).

The controller warns when `connectionYawDeg` differs from the workspace's yaw. The sweep and collision runs use
300 000 samples, about 1 % below a full build.

## Shape approximations

```bash
python3 scripts/fit_shapes.py --plot     # B, B-M, B-M-S, B-M-S-yaw60, geometric; --arms ... --case ...
python3 scripts/fit_shapes.py --reuse --html   # interactive 3D views of the saved fits
```

Fits simple shapes about the arm base's z axis to the workspace cells (largest intersection over union, IoU), and
writes the parameters to `results/workspace_shapes.json`, cross-sections to `results/<arm>_<case>_shape.png` and,
with `--html`, a standalone 3D view to `results/<arm>_<case>_shapes.html` (any browser, offline: toggle shapes, opacity,
section cut). For an arm with connection yaws the view also shows the same modules without them (B-M-S in
`B-M-S-yaw60`'s, magenta, own opacity slider); `--compare ARM ...` picks other arms. Each shape also has a
three-lobed version: the radius varies as `a (1 + e cos 3φ)`, following the
modules' three legs. Best fits (mm, base frame), geometric case (up to 3 modules it equals every torque case):

| arm   | simple shape                           | IoU  | three-lobed (e)          | IoU  |
|-------|----------------------------------------|------|--------------------------|------|
| B     | ellipsoid, z0 92, radius 22, c 36      | 0.71 | ellipsoid (0.18)         | 0.80 |
| B-M   | ellipsoid, z0 177, radius 102, c 76    | 0.76 | ellipsoid (0.16)         | 0.86 |
| B-M-S | half ellipsoid, base z0 152, radius 227, height 239 | 0.79 | half ellipsoid (0.09) | 0.86 |
| B-M-S-yaw60 | half ellipsoid, base z0 136, radius 233, height 255 | 0.88 | half ellipsoid (0.05) | 0.91 |

A two-part superellipsoid (separate height and exponent above and below the widest point) reaches 0.86 to 0.88
with lobes (0.93 for B-M-S-yaw60, rounder). Not captured: B-M-S's ring below the dome's base, at 170 to 240 mm from
the axis (B-M-S-yaw60 loses most of it).

## Limitations

- **Static vs dynamic torques.** The workspace counts static torques; the controller's limit also includes dynamic
  torques, so the targets are approached slowly.
- **Cell resolution.** A reachable "outside" target within 1 to 2 cells of the boundary is not a contradiction.
- **Controller false negatives near the torque boundary.** The workspace contains a target when *some* configuration
  reaches it within the torque limit. The controller is a local QP and doesn't steer the arm's redundancy toward
  low-torque configurations, so it can hit the torque limit short of such a target. B-M-M-S at tilt 45: 3 of 15
  inside targets missed by 15–36 mm, each with the arm at 30% of stall. The torque model itself matches mc_rtc: at the
  logged poses the model's static torques equal mc_rtc's to 0.1% where the arm is at rest. Started in the model's
  configuration for the worst miss (`results/B-M-M-S_x_up_tilt45_start0_*`), the controller reaches it (0.002 mm)
  and holds it at 29% of stall; from the default stance it stops 33 mm short at 30%.
