#!/bin/bash
# Runs the micro-ROS agent and the keyboard page. Used by the cda1tenth-keyboard unit.
cd "$(dirname "$(readlink -f "$0")")"
source /opt/vulcanexus/humble/setup.bash; source ~/cda_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=~/controller_logs/fastdds_udp_only.xml
[ -s token ] || (umask 077; head -c 9 /dev/urandom | base64 | tr -d '/+=' > token)
PORT=/dev/ttyACM0
ALIVE=$PWD/last_data  # touched by the page whenever the board sends data
python3 keyboard_drive.py "$(cat token)" & PAGE=$!
trap 'kill $PAGE $AGENT 2>/dev/null; wait' EXIT
trap 'exit 0' INT TERM
while kill -0 $PAGE 2>/dev/null; do
  if [ -e $PORT ]; then
    /opt/vulcanexus/humble/lib/micro_ros_agent/micro_ros_agent serial --dev $PORT -b 921600 -v4 & AGENT=$!
    # Restart the agent when the board is unplugged or comes back as a new device.
    ID=$(stat -c %i $PORT 2>/dev/null)
    # Also restart it when no data arrives: the board can miss that the port was opened.
    # A board that has just started needs about 15 s before it sends anything.
    GOOD=$SECONDS
    while kill -0 $AGENT 2>/dev/null && [ "$(stat -c %i $PORT 2>/dev/null)" = "$ID" ]; do
      [ -n "$(find $ALIVE -newermt '-3 seconds' 2>/dev/null)" ] && GOOD=$SECONDS
      [ $((SECONDS - GOOD)) -ge 25 ] && { echo "no data from the board for 25 s: reopening $PORT"; break; }
      sleep 0.2
    done
    kill $AGENT 2>/dev/null; sleep 0.5; kill -KILL $AGENT 2>/dev/null; wait $AGENT 2>/dev/null; sleep 1
  fi
  sleep 0.5
done
