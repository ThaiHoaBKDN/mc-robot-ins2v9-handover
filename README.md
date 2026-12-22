# MC robot: Simulink handover (code only)

**© AI Field Robotics Laboratory, CNU – unpublished results, do not cite/reuse.** See `LICENSE` (all rights reserved).

Handover document (v5, 2026-12-22): [`docs/Magnetic_Robot_Handover_EN_v5_20261222.pdf`](docs/Magnetic_Robot_Handover_EN_v5_20261222.pdf)

Magnetic wall-climbing tracked robot (MC) on a vertical steel wall, ZeroKey positioning, ROS 2, optional Zaber XY
stage with a pen. One model folder (complete, self-contained) and the robot-computer code:

| Folder | Version | Use |
|---|---|---|
| `INS2v9_MC_XY_pen/` | INS2v9 (2026-12-07, revision 2.505) | **Robot + XY stage + pen** (current model). `U.xy_enable = 0` runs it without the stage |
| `NUC_side/` | NUC code (2026-11-17 .. 12-07) | ROS 2 bridges (ZeroKey, Arduino), XY stage node v2, diagnostics, Arduino sketches, pen drafts. See `NUC_side/README.md` |

MATLAB / Simulink **R2024b** (the model is saved in R2024b; do not open and save it in a newer release).
ROS 2 Jazzy on the robot computer; ROS Toolbox on the PC.

## Not included
Run data (`logs/`: run.csv, config.json, .mat, figures), backups, Simulink caches (`slprj/`, `*.slxc`), and any
credentials. ZeroKey gateway settings and network passwords: see `config/secrets.yaml` on the robot computer.

## How to run
The model folder has its own `HOWTO_RUN.md`, `setup_run.m` (user settings; the only file to edit before a run) and
`params_internal.m` (internal gains; change only in a new copy of the folder). Short version:
1. Copy the folder to a short local path; in MATLAB `cd` into it (only this model folder on the path).
2. Edit `setup_run.m` (waypoints `U.WP`, speed `U.v_max_run`, `U.crab_ff_deg`; section 8 XY stage).
3. Set `ROS_DOMAIN_ID` as on the robot computer, open the `.slx`, press Run. The model InitFcn runs `setup_run`
   and a path guard. The StopFcn saves `logs/<date_time>/run.csv` + `config.json` and draws the post-run figures.
4. Before ARM: ZeroKey position flag pf = 43. RC CH6 is the motor kill (it does not stop the XY stage).

`INS2v9_MC_XY_pen/pen_node/pen_logic_node.py`: ROS 2 pen node for the robot computer (use `sim_version:=v9`).

## Notes for the next user
- Path strings in the docs are written as `<path-to-project>`; set your own path.
- The dashboard banner image paths inside both `.slx` were made relative (`.\...\dash_v6\banner_XX.png`): they
  resolve when MATLAB's current folder is the model folder.
- INS2v9 revision 2.505, known behaviour: the Goto_Start_Position mode drives to a fixed point `[0.2; 1.0]` m written
  inside the block (not `U.WP` row 1): keep `U.WP` row 1 = `[0.2 1.0]`.
- Signal list: `INS2v9_MC_XY_pen/SIGNALS.md`.
