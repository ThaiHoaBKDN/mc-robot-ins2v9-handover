# tbh_mc: MC robot runtime (NUC)

This is the runtime folder for the **magnetic wall-climbing tracked robot (MC robot)** on the NUC (Ubuntu, ROS 2 Jazzy, `ROS_DOMAIN_ID=63`). It contains:
- the ZeroKey and Arduino bridges
- the IMU heading-hold runner
- the zk_diag recorder and analyzer
- config, a reference copy of the firmware, and logs

The old location `~/test` remains as a fallback.

## Quick start

> Safety: hand on the RC kill switch **CH6**, with **CH5 = AUTO** for PC control. Simulink must be **OFF** during heading hold or teleop. `zk_diag --teleop` only with `--rate 20`.

```bash
~/tbh_mc/launch/run_mc.sh      # T1 Xsens, T2 arduino_bridge, T3 zerokey_bridge (gnome-terminal tabs; --print to only show the commands)
```

Each new terminal first runs:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=63
```

Then:

```bash
cd ~/tbh_mc/src/mc
# T4: recorder (start first)
python3 zk_diag.py record --tag <tag> --insmode <0|1|2> --fw "<fw>" --note "..."
# T5: heading hold (10–25 s later)
python3 heading_hold.py --v 0.10 --legs 4 --leg-time 15 --still-start 45 --still-end 30 \
    | tee ~/tbh_mc/logs/hold_logs/console_$(date +%H%M%S).txt
```

Logs are written to `~/tbh_mc/logs/zk_logs/` and `~/tbh_mc/logs/hold_logs/`.

## Notes
- Copy of the NUC `~/tbh_mc` taken 2026-11-17 (no logs, no `secrets.yaml`).
- Sketch `firmware/mc_motor_controller/mc_motor_controller.ino` is the one flashed on the robot Arduino (phase 3a).

## Docs
- [docs/README.md](docs/README.md): folder map, run procedure, topic and port table, config, known issues
- [launch/README_run.md](launch/README_run.md): exact T1–T5 commands and expected console messages
