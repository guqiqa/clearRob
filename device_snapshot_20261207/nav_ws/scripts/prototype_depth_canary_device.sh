#!/bin/bash
# Device-side lifecycle for the attended prototype depth canary.
# It never changes systemd or enables autonomous mode during start.
set -eo pipefail

ACTION="${1:-status}"
ROOT=/root/prototype_depth_canary
NAV_PID_FILE="$ROOT/navigation.pid"
DEPTH_ROOT=/root/stereonet_depth_20261106
DEPTH_PID_FILE="$DEPTH_ROOT/supervisor.pid"
DEPTH_SHM=/dev/shm/bestmow_stereonet_depth.bin
DEPTH_OWNED="$ROOT/depth_owned"

source /root/nav_ws/env.sh
if [ -f /root/prototype_nav_ws/install/setup.bash ]; then
  source /root/prototype_nav_ws/install/setup.bash
fi
set -u
mkdir -p "$ROOT"

topic_publishers() {
  timeout 8 ros2 topic info "$1" 2>/dev/null | awk '/Publisher count/ {print $3}' | tail -1
}

topic_subscribers() {
  timeout 8 ros2 topic info "$1" 2>/dev/null | awk '/Subscription count/ {print $3}' | tail -1
}

disable_motion() {
  timeout 5 ros2 service call /control/set_autonomous_mode std_srvs/srv/SetBool \
    "{data: false}" >/dev/null 2>&1 || true
  timeout 5 ros2 service call /chassis/set_autonomous_mode std_srvs/srv/SetBool \
    "{data: false}" >/dev/null 2>&1 || true
}

configure_depth_ros() {
  for _ in $(seq 1 100); do
    ros2 node list 2>/dev/null | grep -qx /stereonet_depth_ros && break
    sleep 0.1
  done
  ros2 node list 2>/dev/null | grep -qx /stereonet_depth_ros
  ros2 param set /stereonet_depth_ros fx 375.92669147234295 >/dev/null
  ros2 param set /stereonet_depth_ros fy 243.24668271739836 >/dev/null
  ros2 param set /stereonet_depth_ros cx 331.8377914428711 >/dev/null
  ros2 param set /stereonet_depth_ros cy 179.31985305337344 >/dev/null
  ros2 param set /stereonet_depth_ros camera_x_m 0.25 >/dev/null
  ros2 param set /stereonet_depth_ros camera_y_m 0.0 >/dev/null
  ros2 param set /stereonet_depth_ros camera_z_m 0.3721975694052604 >/dev/null
  ros2 param set /stereonet_depth_ros camera_roll_rad 0.0 >/dev/null
  ros2 param set /stereonet_depth_ros camera_pitch_rad 0.19039824541332276 >/dev/null
  ros2 param set /stereonet_depth_ros camera_yaw_rad 0.0 >/dev/null
  ros2 param set /stereonet_depth_ros max_age_s 0.75 >/dev/null
  ros2 param set /stereonet_depth_ros corridor_half_width_m 0.50 >/dev/null
  ros2 param set /stereonet_depth_ros slow_m 1.30 >/dev/null
}

stop_all() {
  disable_motion
  if [ -s "$NAV_PID_FILE" ]; then
    nav_pid=$(cat "$NAV_PID_FILE")
    kill -- "-$nav_pid" 2>/dev/null || kill "$nav_pid" 2>/dev/null || true
    for _ in $(seq 1 30); do
      kill -0 "$nav_pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  rm -f "$NAV_PID_FILE"
  if [ -s "$DEPTH_PID_FILE" ]; then
    depth_pid=$(cat "$DEPTH_PID_FILE")
    kill "$depth_pid" 2>/dev/null || true
    for _ in $(seq 1 50); do
      kill -0 "$depth_pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  if [ -e "$DEPTH_OWNED" ] && ! pgrep -f '[s]tereonet_stream_daemon|[n]ative_nv12_to_stereonet.py|[x]5_native_nv12_sender' >/dev/null; then
    rm -f "$DEPTH_SHM" /tmp/stereonet_depth.sock /tmp/stereonet_stream.sock
    rm -f "$DEPTH_OWNED"
  fi
}

status() {
  echo "S90=$(systemctl is-active S90cam-service.service 2>/dev/null || true)"
  echo "chassis=$(systemctl is-active laifei-chassis-v4.service 2>/dev/null || true)"
  echo "depth_processes=$(pgrep -fc '[s]tereonet_stream_daemon|[n]ative_nv12_to_stereonet.py|[x]5_native_nv12_sender' || true)"
  echo "bmd1=$([ -e "$DEPTH_SHM" ] && echo present || echo absent)"
  echo "navigation_processes=$(pgrep -fc '[p]rototype_depth_canary.launch.py|[s]tereonet_live_depth_bridge|[n]avigation_node|[s]afety_supervisor_node' || true)"
  echo "cmd_vel_publishers=$(topic_publishers /cmd_vel || echo unknown)"
  echo "safe_motion_publishers=$(topic_publishers /safety/safe_motion_command || echo unknown)"
  echo "motion_request_publishers=$(topic_publishers /navigation/motion_request || echo unknown)"
  echo "goal_subscribers=$(topic_subscribers /navigation/goal || echo unknown)"
  timeout 5 ros2 topic echo /depth_obstacle/state --once 2>/dev/null || true
  timeout 5 ros2 topic echo /bestmow/stereonet/live_bridge_status --once 2>/dev/null || true
}

case "$ACTION" in
  stop)
    stop_all
    status
    ;;
  status)
    status
    ;;
  start-observe)
    [ "$(systemctl is-active S90cam-service.service)" = active ]
    [ "$(systemctl is-active laifei-chassis-v4.service)" = active ]
    [ "$(topic_publishers /cmd_vel || echo unknown)" = 0 ]
    [ "$(topic_publishers /safety/safe_motion_command || echo unknown)" = 0 ]
    ! pgrep -f '[s]tereonet_stream_daemon|[n]ative_nv12_to_stereonet.py|[x]5_native_nv12_sender' >/dev/null
    [ ! -e "$DEPTH_SHM" ]
    ! pgrep -f '[p]rototype_depth_canary.launch.py|[s]tereonet_live_depth_bridge|[n]avigation_node|[s]afety_supervisor_node' >/dev/null
    disable_motion
    cd "$DEPTH_ROOT"
    touch "$DEPTH_OWNED"
    X5_NATIVE_CONFIG="$ROOT/robot_native_sender_depth_prototype.yaml" \
      X5_NATIVE_START_ATTEMPTS=1 X5_NATIVE_RESET_S90=0 STEREONET_SEND_FPS=4 \
      STEREONET_WARN_TEMP_MC=78000 STEREONET_MAX_TEMP_MC=85000 \
      nohup ./start_x5_stereonet_depth_prototype.sh >run/prototype_canary_supervisor.log 2>&1 < /dev/null &
    ready=0
    for _ in $(seq 1 120); do
      if [ -s "$DEPTH_SHM" ]; then ready=1; break; fi
      sleep 0.5
    done
    [ "$ready" = 1 ] || { stop_all; echo "BMD1 readiness timeout" >&2; exit 2; }
    configure_depth_ros
    cd /root/nav_ws
    setsid ros2 launch navigation_ros2 prototype_depth_canary.launch.py \
      metadata_file:=/root/nav_ws/config/stereonet_metadata_provisional_20261113.json \
      allow_provisional:=true >"$ROOT/navigation.log" 2>&1 < /dev/null &
    nav_pid=$!
    echo "$nav_pid" >"$NAV_PID_FILE"
    sleep 5
    disable_motion
    [ "$(topic_publishers /cmd_vel || echo unknown)" = 0 ]
    [ "$(topic_publishers /safety/safe_motion_command || echo unknown)" = 1 ]
    [ "$(topic_publishers /navigation/motion_request || echo unknown)" = 1 ]
    [ "$(topic_publishers /depth_obstacle/state || echo unknown)" = 1 ]
    [ "$(topic_subscribers /navigation/goal || echo unknown)" = 1 ]
    timeout 12 ros2 topic echo /navigation/occupancy_grid --once >/dev/null
    timeout 12 ros2 topic echo /depth_obstacle/state --once >/dev/null
    status
    echo "OBSERVE_READY manual_mode=true max_linear_mps=0.04 provisional=true"
    ;;
  *)
    echo "usage: $0 {start-observe|status|stop}" >&2
    exit 2
    ;;
esac
