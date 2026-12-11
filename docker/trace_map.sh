#!/bin/bash
# Re-create launch/mrp_bench_maps/maps/<map>/<map>.pgm with the repo's grid_creator_plugin
# (replacement for the pre-traced maps.zip, whose download URL is dead).
# The plugin ray-traces the Gazebo world in Load() and writes ./map.pgm if none exists in cwd.
set -e
MAP=${1:-warehouse}
REPO=${MRP_BENCH_ROOT:-/mrp_bench}/${REPO_NAME:-mrp_bench}
source /opt/ros/galactic/setup.bash
source $REPO/install/setup.bash
SHARE=$(ros2 pkg prefix mrp_bench_maps)/share/mrp_bench_maps/maps/$MAP
WORLD=$SHARE/$MAP.world
grep -q grid_creator_plugin $WORLD || { echo "[trace] plugin missing in $WORLD"; exit 1; }
export GAZEBO_MODEL_PATH=$SHARE/models:$(ros2 pkg prefix rmf_demos_assets)/share/rmf_demos_assets/models:/usr/share/gazebo-11/models
export GAZEBO_RESOURCE_PATH=$(ros2 pkg prefix rmf_demos_assets)/share/rmf_demos_assets:/usr/share/gazebo-11
export GAZEBO_PLUGIN_PATH=$(ros2 pkg prefix grid_creator_plugin)/lib/grid_creator_plugin:$(ros2 pkg prefix rmf_robot_sim_gazebo_plugins)/lib/rmf_robot_sim_gazebo_plugins:$(ros2 pkg prefix rmf_building_sim_gazebo_plugins)/lib/rmf_building_sim_gazebo_plugins:/usr/share/gazebo-11
export GAZEBO_MODEL_DATABASE_URI=""
export MENGE_RESOURCE_PATH=$SHARE/config_resource
TMP=$(mktemp -d); cd $TMP
echo "[trace] ray-tracing $WORLD in $TMP"
t0=$(date +%s)
gzserver --verbose -s libgazebo_ros_init.so $WORLD > gz.log 2>&1 &
GZ=$!
# the plugin writes map.pgm (binary P5) at the end of Load(); wait until it is complete
for i in $(seq 1 3600); do
  if ! kill -0 $GZ 2>/dev/null; then echo "[trace] gzserver exited"; tail -30 gz.log; break; fi
  if [ -f map.pgm ] && python3 -c "
import sys; d=open('map.pgm','rb').read(); h=d.split(b'\\n',2)
w,ht=map(int,h[1].split()[:2]); sys.exit(0 if len(d)>=len(h[0])+len(h[1])+2+w*ht else 1)" 2>/dev/null; then break; fi
  [ $((i % 60)) = 0 ] && grep "Percent complete" gz.log | tail -1
  sleep 1
done
kill -INT $GZ 2>/dev/null || true; sleep 3; kill -9 $GZ 2>/dev/null || true
grep -i "SIM:" gz.log | tail -5 || true
test -s map.pgm || { echo "[trace] no map.pgm"; tail -40 gz.log; exit 1; }
echo "[trace] $MAP: $(head -c 20 map.pgm | head -2 | tr '\n' ' ') ($(( $(date +%s) - t0 )) s)"
for d in $REPO/launch/mrp_bench_maps/maps/$MAP $SHARE; do cp map.pgm $d/$MAP.pgm; done
# upstream Dockerfile also leaves an (empty) map.pgm in the repo root so that the plugin does
# not re-trace on every benchmark run (the plugin looks for ./map.pgm in gzserver's cwd)
touch $REPO/map.pgm
cd /; rm -rf $TMP
