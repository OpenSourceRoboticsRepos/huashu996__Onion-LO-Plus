#!/bin/bash
# Headless Onion-LO++ demo: play a Livox CustomMsg bag into onion_lo_plus_node and evaluate the trajectory.
# Env: BAG (default /data/avia_500ms_indoor.bag), RATE (rosbag play rate, default 1.0),
#      OUT (default /data/out), DRIFT_MAX (m, default 0.5), GT (optional TUM ground truth for evo APE),
#      CONFIG (yaml, default the repo's config/livox.yaml), TOPIC (topic played from the bag, default /livox/lidar)
#      RELAY_FIELD (optional: start time_field_relay.py TOPIC -> /points_time renaming RELAY_FIELD to 'time',
#                   for PointCloud2 LiDARs, used with CONFIG=/opt/demo/hilti.yaml), MIN_RANGE (m, relay only)
set -u
BAG=${BAG:-/data/avia_500ms_indoor.bag}; RATE=${RATE:-1.0}; OUT=${OUT:-/data/out}
DRIFT_MAX=${DRIFT_MAX:-0.5}; GT=${GT:-}; TOPIC=${TOPIC:-/livox/lidar}
CONFIG=${CONFIG:-/ws/src/onion-lo++/config/livox.yaml}
source /ws/devel/setup.bash
export ROS_HOME=$OUT/ros_home
mkdir -p "$OUT"
if [ ! -s "$BAG" ]; then echo "[demo] bag $BAG not found (mount <data> on /data, see docker/fetch_data.sh)"; echo "[demo] RESULT: FAIL"; exit 1; fi
TRAJ=/ws/src/onion-lo++/results/Onion.txt   # the node appends here (ROOT_DIR/results/Onion.txt)
rm -f $TRAJ $OUT/stamps.txt
roscore > $OUT/roscore.log 2>&1 &
RC=$!
for i in $(seq 100); do rosparam list >/dev/null 2>&1 && break; sleep 0.2; done
roslaunch /opt/demo/onion_headless.launch config:=$CONFIG prefix:="${LAUNCH_PREFIX:-}" > $OUT/node.log 2>&1 &
LP=$!
if [ -n "${RELAY_FIELD:-}" ]; then
  python3 /opt/demo/time_field_relay.py $TOPIC /points_time $RELAY_FIELD ${MIN_RANGE:-0} $OUT/stamps.txt > $OUT/relay.log 2>&1 &
fi
sleep 3
NSCANS=$(python3 -c "import rosbag,sys; print(rosbag.Bag(sys.argv[1]).get_message_count(sys.argv[2]))" "$BAG" "$TOPIC")
echo "[demo] bag $(basename $BAG): $NSCANS scans on $TOPIC, playing at rate $RATE"
T0=$(date +%s)
rosbag play -q -r $RATE --topics $TOPIC -- "$BAG" > $OUT/play.log 2>&1
echo "[demo] bag finished after $(( $(date +%s) - T0 )) s wall"
# wait until the node has drained its subscriber queue (trajectory file stops growing)
prev=-1
for i in $(seq 120); do
  n=$(wc -l < $TRAJ 2>/dev/null || echo 0)
  [ "$n" -ge "$NSCANS" ] && break
  [ "$n" = "$prev" ] && [ $i -gt 5 ] && break
  prev=$n; sleep 2
done
kill -INT $LP; wait $LP 2>/dev/null
pkill -f time_field_relay.py 2>/dev/null
kill -INT $RC; wait $RC 2>/dev/null
cp $TRAJ $OUT/onion_traj.txt 2>/dev/null || touch $OUT/onion_traj.txt
python3 /opt/demo/analyze.py --traj $OUT/onion_traj.txt --log $OUT/node.log --nscans $NSCANS \
    --drift-max $DRIFT_MAX --stamps $OUT/stamps.txt ${GT:+--gt $GT} --out $OUT
