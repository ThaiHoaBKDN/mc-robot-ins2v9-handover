#!/usr/bin/env bash
# run_mc.sh — start the 3 MC robot base processes (T1 Xsens, T2 Arduino bridge, T3 ZeroKey bridge)
# in gnome-terminal tabs. T4 (zk_diag record) and T5 (heading_hold) are started by hand:
# see launch/README_run.md.
#
#   ./launch/run_mc.sh          open the tabs (falls back to printing if gnome-terminal / display missing)
#   ./launch/run_mc.sh --print  only print the commands
#
# SAFETY: robot not on the wall / tracks lifted for bench tests, hand on RC kill (CH6).

ENV='source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=63'

T1='ros2 launch xsens_mti_ros2_driver xsens_mti_node.launch.py'
T2='python3 ~/tbh_mc/src/common/arduino_bridge.py'
T3='python3 ~/tbh_mc/src/common/zerokey_bridge.py'

print_cmds() {
    echo "Run each in its own terminal:"
    echo
    echo "# T1 Xsens IMU"
    echo "$ENV && $T1"
    echo
    echo "# T2 Arduino bridge (/motor_pwm -> serial)"
    echo "$ENV && $T2"
    echo
    echo "# T3 ZeroKey bridge (ECD -> /zerokey/*)"
    echo "$ENV && $T3"
}

if [ "$1" = "--print" ]; then
    print_cmds; exit 0
fi

if ! command -v gnome-terminal >/dev/null 2>&1 || { [ -z "$DISPLAY" ] && [ -z "$WAYLAND_DISPLAY" ]; }; then
    echo "gnome-terminal or display not available."
    print_cmds; exit 0
fi

# 'exec bash' keeps the tab open after the process ends/crashes so the error stays readable.
gnome-terminal --window --title="T1 xsens"   -- bash -c "$ENV && echo '[T1] $T1' && $T1; exec bash"
sleep 1
gnome-terminal --tab    --title="T2 arduino" -- bash -c "$ENV && echo '[T2] $T2' && $T2; exec bash"
sleep 1
gnome-terminal --tab    --title="T3 zerokey" -- bash -c "$ENV && echo '[T3] $T3' && $T3; exec bash"

echo "Started T1-T3. Next: launch/README_run.md (T4 zk_diag record, T5 heading_hold)."
