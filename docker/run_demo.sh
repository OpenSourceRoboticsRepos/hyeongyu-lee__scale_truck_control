#!/bin/bash
# Headless, self-terminating Cyclops platoon demo (no trucks needed).
# RUNS = list of <variant>:<scenario>
#   variant  upstream = repo code as released (only CPU/CMake image patches)
#            fixed    = + one-line LV/FV branch fix in ScaleTruckController.cpp (/ws_fix overlay)
#   scenario s2 = paper Scenario 2 (1.0 m/s, gap 1.2 -> 0.6 m), s1 = Scenario 1 (LV 0.6 -> 1.2 m/s, gap 1.2 m)
# Final "[demo] RESULT:" = upstream:s2 ; "[demo] RESULT_FIXED:" = fixed:s2.
# Outputs (CSV per run, synthetic camera PNGs, LRC logs) in $OUT_DIR.
export ROS_MASTER_URI=http://localhost:${ROS_PORT:-11571}
export ROS_LOG_DIR=/tmp/roslog
OUT_DIR=${OUT_DIR:-/tmp/cyclops_out}
RUNS=${RUNS:-"upstream:s2 fixed:s2 fixed:s1"}
mkdir -p "$OUT_DIR"
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash
roscore -p ${ROS_PORT:-11571} >/tmp/roscore.log 2>&1 &
CORE=$!
until rostopic list >/dev/null 2>&1; do sleep 0.5; done
# Central Resiliency Coordinator (etc/Controller/crc, UDP multicast 239.255.255.250:9392)
/ws/crc/crc >/dev/null 2>&1 &
CRC=$!
res_up=NOT_RUN; res_fix=NOT_RUN
for run in $RUNS; do
  v=${run%%:*}; s=${run##*:}
  case $s in s1) rv=0.6;; *) rv=1.0;; esac
  ( if [ "$v" = fixed ]; then source /ws_fix/devel/setup.bash; else source /ws/devel/setup.bash; fi
    echo "[demo] ===== variant $v, scenario $s (preceding-truck ref_vel=$rv) — scale_truck_control: $(rospack find scale_truck_control) ====="
    mkdir -p $OUT_DIR/$v
    timeout 200 roslaunch cyclops_sim platoon_demo.launch scenario:=$s ref_vel:=$rv out_dir:=$OUT_DIR/$v 2>&1 \
      | grep --line-buffered -E "^\[demo\]|^\[sim\]|Traceback|exception|rror" | grep -v "zmq::error_t\|^\[demo\] RESULT" )
  r=$(cat $OUT_DIR/$v/result_$s.txt 2>/dev/null || echo FAIL)
  echo "[demo] variant $v scenario $s: $r"
  [ "$run" = upstream:s2 ] && res_up=$r
  [ "$run" = fixed:s2 ] && res_fix=$r
  sleep 2
done
kill $CRC $CORE 2>/dev/null; wait 2>/dev/null
echo "[demo] RESULT_FIXED: $res_fix   (fixed variant, paper Scenario 2)"
echo "[demo] RESULT: $res_up   (repository code as released, paper Scenario 2)"
