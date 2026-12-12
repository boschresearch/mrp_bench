---
venue: ICRA
year: 2023
repo: boschresearch__mrp_bench
url: https://github.com/boschresearch/mrp_bench
commit: c39c865
paper: A Benchmark for Multi-Robot Planning in Realistic, Complex and Cluttered Environments
languages: Python, C++ (Gazebo plugin)
ros: ROS 2 Galactic
upstream_docker: "Dockerfile broken (unpinned RMF/vendor repos: rosdep fails on pybind11_json_vendor main [ament_cmake_vendor_package]; pre-traced maps.zip download now 404; needs parent folder as context)"
replication_files: docker/Dockerfile.demo, docker/run_demo.sh, docker/demo_config.py, docker/pin_repo.sh, docker/patch_building_py.py, docker/fetch_fuel_models.py, docker/trace_map.sh
base_image: ubuntu:focal
gpu_required: "no"
data: "downloaded at build time: Gazebo Fuel models for the 3 maps (~150 MB); occupancy maps re-traced from the Gazebo world"
demo: "one full benchmark run on the warehouse map: random starts/goals, OR-Tools task allocation, ECBS (libMultiRobotPlanning) schedule on the RMF-graph grid, executed by TurtleBot3s in headless Gazebo via Open-RMF/free_fleet/Nav2, /fleet_states bag analyzed by experiments/analyze_bags_folder.py"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/boschresearch__mrp_bench:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=43 -v $PWD/experiments_out:/experiments osrr/boschresearch__mrp_bench:demo"
result: success
result_detail: "warehouse, ECBS w=1.1, seed 333: 3/3 TurtleBot3s reached their goals in Gazebo (schedule 0.026 s, makespan 60 cells, execution 138 s, min. inter-robot distance 0.34 m, invalidRun false), RESULT: PASS; 2 agents also PASS; a 5-agent run (seed 1) was discarded by the benchmark's own move-timeout rule"
fixes: "pinned all source repos (RMF galactic-devel, vendor pkgs, free_fleet, libMultiRobotPlanning, EECBS) to the last commit before 2023-02-22; COLCON/CATKIN_IGNORE on free_fleet ROS 1 pkgs; rmf_demos_maps built with NO_DOWNLOAD_MODELS; Fuel models fetched with own script (RMF pit_crew downloader finds only page 1 of Fuel); dead maps.zip replaced by re-tracing the .pgm with the repo's grid_creator_plugin (Installation.md building.py patch applied); ortools/networkx pinned for Python 3.8"
image_size: 7.7 GB
build_minutes: ~20
work_minutes: ~110
date: "2026-12-09"
---

## Summary

MRP-Bench (Schaefer, Palmieri, Heuer, Dillmann, Koenig, Kleiner; ICRA 2023, DOI
10.1109/ICRA48891.2023.10161005) benchmarks multi-robot path planning end to end. A MAPF schedule
(CBS/ECBS/A*/CBS-TA/ECBS-TA from libMultiRobotPlanning, or EECBS) is computed on a grid derived from the
Open-RMF navigation graph of a realistic Gazebo world. The schedule is then executed by simulated
TurtleBot3s, each with its own Nav2 stack, through Open-RMF and free_fleet. `/fleet_states` is recorded, and
execution metrics come from the bag: goals reached, execution time, minimum inter-robot distance and
blocked time.

The upstream Dockerfile no longer builds, because of unpinned RMF vendor repos and the dead pre-traced map
download. `docker/Dockerfile.demo` rebuilds the full stack pinned to the upstream date. It regenerates
the missing occupancy map with the repository's own Gazebo ray-tracing plugin. It runs complete
benchmark runs headless on 3 CPU cores. In the warehouse runs with 2 and 3 agents (seed 333), every robot
reached its goal. A 5-agent try (seed 1) planned fine. It was discarded by the benchmark's own rule that
all robots must start moving within 60 s.

## Repository

- `bench_ws/bench_pkg`: Bench Manager node (graph -> cell grid, random starts/goals, task allocation, planner
  call, PathRequests to RMF, completion flags) plus `MetricCollector`/`BagAnalyzer`.
- `launch/top_level_launch.py`: orchestrates the sim (RMF common + Gazebo + bench_node), the fleet server,
  the bag recorder and the robot batches (Nav2 + free_fleet client per robot).
- `launch/mrp_bench_maps`: RMF building maps (office, airport_terminal, warehouse); Nav2 needs `<map>.pgm`
  occupancy maps, which are not in git.
- `gazebo_plugin_ws/src/grid_creator_plugin`: ray-traces the Gazebo world into `map.pgm`.
- `experiments/`: sweep runner and analysis scripts.
- No neural networks. The paper's own pipeline is the demo.

## Steps

1. Read the README, Installation.md and `docker/Dockerfile`. The upstream Dockerfile needs the parent folder
   as build context. It downloads `maps.zip` from `bwsyncandshare.kit.edu`, which now returns HTTP 404. ROS
   Galactic debs are still on packages.ros.org.
2. Built the upstream Dockerfile as-is (context = a copy of the repo as `mrp_bench/`). It failed at the
   rosdep step:
   `pybind11_json_vendor: Cannot locate rosdep definition for [ament_cmake_vendor_package]`, because
   `rmf.repos` (galactic) tracks `main` of the vendor repos. It would next have failed on the 404 maps
   download.
3. Wrote `docker/Dockerfile.demo` (context = repo root):
   - `docker/pin_repo.sh` checks out every cloned repo at its last commit before 2023-02-22 (upstream
     HEAD date). This covers the RMF galactic-devel repos, menge/nlohmann/pybind11 vendors, ros_ign,
     free_fleet (main was rewritten in 2024), libMultiRobotPlanning and EECBS. The upstream nlohmann
     commit pin is kept.
   - Free_fleet's ROS 1 packages break rosdep (`roscpp`, `move_base_msgs`). They get COLCON_IGNORE and
     CATKIN_IGNORE files.
   - `rmf_demos` depends on `rmf_demos_maps`. Skipping that package failed the build
     (`Failed <<< rmf_demos`). It is built with `-DNO_DOWNLOAD_MODELS=ON` instead. The RMF workspace
     builds in about 9 minutes with 3 jobs.
   - `docker/patch_building_py.py` applies the Installation.md patch to `building.py`, which adds
     `libgrid_creator_plugin.so` to the generated worlds.
   - pip: `ortools==9.5.2237`, `networkx==2.8.8`, `dotmap==1.3.30` (Python 3.8).
4. First map trace: the plugin produced a warehouse map with almost no obstacles. RMF's
   `building_map_model_downloader` reported the shelves etc. as `missing (not in local or Fuel)`.
   Its pit_crew cache only crawls page 1 of the renamed Fuel server. `docker/fetch_fuel_models.py`
   fetches every model in the `.building.yaml` files from `fuel.gazebosim.org` (all found; the
   Teleport* ones come from rmf_demos_assets).
5. `docker/trace_map.sh warehouse` runs gzserver once headless. The plugin writes a 2216x2707 px map at
   0.01 m resolution in about 6 s. That is 27.07 m high, which matches the `origin` y = -27.07 hard-coded
   in `warehouse_map.yaml`. A downsampled ASCII view shows the outer walls and the rows of shelves.
6. Run 1 (2 agents, seed 333): both goals reached. The run printed FAIL only because the result parser
   read the wrong yaml level (metrics are under `metrics:`). Fixed the parser and set the default to 3
   agents.
7. Run 2 (default: 3 agents, ECBS, seed 333): PASS. Run 3 (5 agents, seed 1): the ECBS schedule was found
   (makespan 89, cost 233, 0.029 s) and all 5 robots spawned. Then bench_node signalled
   `Robots missing signalled (due to move timeout)`: not all robots started moving within
   `firstMoveTimeout` = 60 s. `top_level_launch.py` treats this as a run that does not count. It deletes
   the bag and stops, and `experiments/run_benchmarks.py` would normally retry. 5 Nav2 stacks plus
   Gazebo on 3 cores is the likely cause. It was not retried because the time box was used up.
8. Each `docker run` uses a private bridge network (`osrr_mrpbench_net`), so the DDS traffic stays
   isolated. That covers both ROS_DOMAIN_ID 43 and free_fleet's hard-coded CycloneDDS domain 42.

## Result

Default demo (warehouse, 3 agents, ECBS w=1.1, seed 333), 175 s wall time:

```
[bench_node-1] Calling ECBS
[bench_node-1] grid stats:  {'numTotal': 3886, 'numFree': 914, 'numOccupied': 2972}
[bench_node-1] Seeing all 3 of 3 agents.
[bench_node-1] All agents seen moving!
[bench_node-1] All goals reached signalled.
[demo] benchmark run finished after 175 s
[demo]   map: warehouse, algorithm: ECBS, agents: 3, seed: 333
[demo]   agent0: seal [36, 0] -> seal [36, 0]
[demo]   agent1: bobcat [9, 19] -> puffin [6, 39]
[demo]   agent2: walrus [32, 45] -> platypus [26, 25]
[demo]   validScheduleFound: True
[demo]   timeToCalculateSchedule: 0.025796157101285643
[demo]   makespanPreSmoothing: 65
[demo]   makespanPostSmoothing: 60
[demo]   costPreSmoothing: 122
[demo]   costPostSmoothing: 111
[demo]   goalsReached: 3
[demo]   allGoalReached: True
[demo]   totalTimeForScheduleExecution: 138.000928399
[demo]   minDistanceBetweenTwoAgents: 0.3447152858143357
[demo]   timeBlockedTotal: 105.67873132342858
[demo]   executionTimeoutReached: False
[demo]   invalidRun: False
[demo] RESULT: PASS
```

5-agent try (`-e NUM_AGENTS=5 -e SEED=1`): plan OK (`makespanPostSmoothing: 89`, `costPostSmoothing: 233`),
`Seeing all 5 of 5 agents`, then `Robots missing signalled (due to move timeout)`. The run is discarded by
design, so `run_demo.sh` prints `RESULT: FAIL` with `goalsReached: 0`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/boschresearch__mrp_bench.git
cd boschresearch__mrp_bench
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/boschresearch__mrp_bench:demo .
docker network create osrr_mrpbench_net   # optional: isolates DDS traffic
docker run --rm --name osrr_mrpbench --cpus=3 --network osrr_mrpbench_net \
    -e ROS_DOMAIN_ID=43 -v $PWD/experiments_out:/experiments osrr/boschresearch__mrp_bench:demo
# variants: -e NUM_AGENTS=5 -e SEED=1 -e ALGO=CBS|ECBS|AStar|EECBS|CBS-TA|ECBS-TA -e MAP=office
```

The build needs internet access (GitHub, packages.ros.org, fuel.gazebosim.org). No GPU is needed. On a host
whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`.

## Limitations / notes

- The occupancy maps are re-traced, not the authors' released files, which are gone. The warehouse
  trace matches the size implied by the hard-coded map origin. Only the warehouse map is traced at build
  time. `run_demo.sh` traces office/airport_terminal on first use (`MAP=...`), but only warehouse was
  run here.
- The Fuel models are the current revisions. gzserver logs `Unable to convert from SDF version 1.9 to 1.7`
  for some of them, but the shelves and walls load: they appear in the ray-traced map and Nav2
  navigates around them.
- Harmless errors during the run: rmf_demos_panel's `simple_api_server` dies because there is no dashboard
  config for the custom maps. A Nav2 `map_server` lifecycle transition error appears for agent0, but that
  robot still localizes and is counted. Shutdown errors appear after the run ends.
- Runs with more agents (the paper uses 5 and 9) need more CPU than 3 cores, or a longer
  `firstMoveTimeout`/`nextRobotTimeout` in the config. The 5-agent try on 3 cores hit the 60 s move timeout.
- Seed 333 gives agent0 start == goal, so that agent is trivial in the default run.
- Only single runs were made, not the paper's sweeps (`experiments/run_benchmarks.py`, 5 and 9 agents,
  many seeds and algorithms). No paper numbers were compared. Execution is in simulation time on 3
  CPU cores.
