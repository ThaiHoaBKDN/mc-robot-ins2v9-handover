# Running the MC robot from ~/tbh_mc

Every terminal needs this first (`run_mc.sh` already does it for T1–T3):

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=63
```

## T1–T3: base processes

```bash
~/tbh_mc/launch/run_mc.sh          # opens 3 gnome-terminal tabs
~/tbh_mc/launch/run_mc.sh --print  # only prints the 3 commands
```

| Tab | Command |
|---|---|
| T1 | `ros2 launch xsens_mti_ros2_driver xsens_mti_node.launch.py` |
| T2 | `python3 ~/tbh_mc/src/common/arduino_bridge.py` |
| T3 | `python3 ~/tbh_mc/src/common/zerokey_bridge.py` |

T2 and T3 print `[config] loaded ...` on stderr at startup. If you see `[config] WARNING`, the script is using its old built-in defaults.

Expected startup messages. These are in English since phase 3a.1; the old `~/test` scripts still print Korean.

| Tab | OK | Failure |
|---|---|---|
| T2 | `✅ Arduino connected`, then `Waiting for /motor_pwm` | `❌ Arduino connection failed: <err>` (script exits) |
| T3 | `🔑 1. Logging in to ECD ...` → `✅ Token received` → `✅ Endpoint ID received [...]` → `✅ ZeroKey hub connection open`, then one `rf_cmd_update_position: ...` line per sample | `Authentication error (check the ECD IP address): <err>` / `❌ Failed to get Endpoint ID. Stopping the node.` / `⚠️ ZeroKey hub connection closed` |

## T4: zk_diag recorder (start first)

```bash
cd ~/tbh_mc/src/mc
python3 zk_diag.py record --tag logv_ins0_hold1 --insmode 0 --fw "2.9.1-f9408527" --note "..."
# -> ~/tbh_mc/logs/zk_logs/YYYYMMDD_HHMMSS_<tag>/
```

Teleop: use `--teleop --rate 20`. **Do not use the default `--rate 100`**, because there is no bridge rate limit and no firmware watchdog (see docs/README.md, Known issues).

## T5: heading hold (start 10–25 s after T4)

RC: CH5 = AUTO (down), keep a hand on CH6 (kill). **Simulink must be OFF.**

```bash
cd ~/tbh_mc/src/mc
mkdir -p ~/tbh_mc/logs/hold_logs
python3 heading_hold.py --v 0.10 --legs 4 --leg-time 15 --still-start 45 --still-end 30 \
    | tee ~/tbh_mc/logs/hold_logs/console_$(date +%H%M%S).txt
# -> ~/tbh_mc/logs/hold_logs/YYYYMMDD_HHMMSS_hold/{hold_log.csv, phases.txt}
```

Dry run (no PWM sent, only checks the IMU heading): `python3 heading_hold.py --dry-run`

## Analyze (works without ROS)

```bash
python3 ~/tbh_mc/src/mc/zk_diag.py analyze ~/tbh_mc/logs/zk_logs/<run_dir>
```
