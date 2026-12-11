#!/bin/bash
# One MRP-Bench run, headless: plan (MAPF via libMultiRobotPlanning/EECBS) -> spawn TurtleBot3s in
# Gazebo -> execute with RMF/free_fleet/Nav2 -> record /fleet_states -> analyze the bag.
cd ${MRP_BENCH_ROOT:-/mrp_bench}/${REPO_NAME:-mrp_bench}
source /opt/ros/galactic/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-43}
CFG=install/bench_pkg/share/bench_pkg/param/config.yaml
python3 /usr/local/bin/demo_config.py $CFG || exit 1
MAP=${MAP:-warehouse}
test -s launch/mrp_bench_maps/maps/$MAP/$MAP.pgm || trace_map.sh $MAP || exit 1
OUT=/experiments
mkdir -p $OUT
before=$(ls $OUT/*.yaml 2>/dev/null | wc -l)
rm -f /tmp/*_flag.txt
t0=$(date +%s)
timeout -s INT $(( ${RECORDING_TIMEOUT:-600} + 600 )) python3 launch/top_level_launch.py 2>&1 | tee /tmp/top_level.log \
  | grep --line-buffered -v "Converter.cc\|Calling libMultiRobotPlanning with" \
  | grep --line-buffered -E "Start$|edges:|nodes:|Calling|called|Allocation|grid stats|numRobots|Seeing all|All agents seen|Robots at goal|signalled|Stopping|Timeout|Failure|Error|ERROR" \
  | grep --line-buffered -v "Checking for" | awk '!seen[$0]++ { print; fflush() }'
echo "[demo] benchmark run finished after $(( $(date +%s) - t0 )) s"
# make sure nothing of the simulation survives
pkill -INT -f "ros2 bag" 2>/dev/null; sleep 3
pkill -9 -f gzserver 2>/dev/null; pkill -9 -f "ros2 launch" 2>/dev/null
pkill -9 -f "/opt/ros/galactic/lib|/mrp_bench/" 2>/dev/null; sleep 2
LAST=$(ls $OUT/*.yaml 2>/dev/null | sort | tail -1)
if [ -z "$LAST" ] || [ $(ls $OUT/*.yaml | wc -l) -le $before ]; then echo "[demo] no new experiment yaml"; echo "[demo] RESULT: FAIL"; exit 1; fi
NAME=$(basename $LAST .yaml)
echo "[demo] experiment: $LAST"
# experiments/analyze_bags_folder.py analyzes every experiment folder in the given folder
A=$(mktemp -d); cp -r $OUT/$NAME $OUT/$NAME.yaml $A/ 2>/dev/null
python3 experiments/analyze_bags_folder.py -f $A 2>&1 | tail -n 5
cp $A/$NAME.yaml $OUT/$NAME.yaml
python3 - $OUT/$NAME.yaml <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
m = d['metrics']
c = d['config']
print(f"[demo]   map: {c['common']['mapName']}, algorithm: {c['pathPlanning']['algorithmToCall']}, agents: {c['common']['random']['numAgents']}, seed: {c['common']['random']['randomSeed']}")
for sg in m.get('startsAndGoals', []):
    print(f"[demo]   {sg['assignedAgent']}: {sg['start_name']} {sg['start_grid']} -> {sg['goal_name']} {sg['goal_grid']}")
keys = ['numGoals','validScheduleFound','timeToCalculateSchedule','pathPlanningTimeoutReached','makespanPreSmoothing','makespanPostSmoothing','costPreSmoothing','costPostSmoothing',
        'maxRobotsSeen','goalsReached','allGoalReached','totalTimeForScheduleExecution','minDistanceBetweenTwoAgents',
        'timeBlockedTotal','timeBlockedPerAgent','executionTimeoutReached','invalidRun']
for k in keys:
    if k in m: print(f'[demo]   {k}: {m[k]}')
ok = bool(m.get('validScheduleFound')) and bool(m.get('allGoalReached')) and not m.get('invalidRun')
print('[demo] RESULT:', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
PY
