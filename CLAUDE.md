# CLAUDE.md

## What this is

`target_protection` (Silveria, de Araujo, Nascimento, Givigi, "Decentralized UAV Swarms for Ground Target
Protection in GPS- and Communication-Denied Environments", IROS 2026): ROS 2 (Jazzy/Humble) `ament_python`
package. A decentralized swarm of Crazyflie defenders encircles a moving ground vehicle (AgileX LIMO); when
an attacking Crazyflie is detected the defenders switch to it (flocking + collision avoidance), estimate its
motion from noisy relative measurements, encircle it and collapse the circle if it enters the protected zone.
Each defender runs its own estimators (unicycle EKF for the target, relative phase filter for its
neighbours); there is no GPS and no UAV-to-UAV communication (mocap/sim poses + Gaussian noise emulate
onboard range/bearing sensing).

## Layout

- `target_protection/pipeline_complete.py` - per-defender node (state machine 0 take-off, 1 hover,
  2 encircle target, 3 transition to the other target, 4 land). Publishes `/<cf>/cmd_position`,
  `/<cf>/cmd_velocity_world`, `/<cf>/relative/filtered/{omega,radius,radius_correction}`, `/evader_detection`.
- `target_protection/filters.py` - `FilterUnicycle` (x, y, theta, omega, v, z_ground EKF), `FilterRelativeII`
  (phase gaps to leader/follower), `wrap_to_pi`.
- `target_protection/formation_control.py` - flocking velocity used during the transition.
- `target_protection/gps_scanner_ii.py` - emulated relative sensor (`/poses` -> `/<cf>/gps_scanner_relative_poses`
  in the drone's frame, `/<cf>/initial_pose`).
- `target_protection/evader.py` - attacker node (take-off, fly towards the LIMO on `/evade`).
- `target_protection/agents_order.py` - initial angular ordering of defenders (`/agents_order`).
- `target_protection/sim_point_mass.py` (LIMO on a 2 m circle at 0.2 rad/s, UDP pose to MuJoCo),
  `sim_pose_bridge.py` (`/tf` -> `/poses`), `simulation_experiment_controller.py` (timed mission events from
  `config/simulation_experiment.yaml`).
- `launch/pipeline_complete_launch.py` - whole experiment; `use_sim:=True` starts CrazySim (MuJoCo + one SITL
  firmware per drone) and the CFLib server, randomizes the layout (`simulation_layout_seed`).
- `config/filters.yaml` - filter / controller gains (`FollowLimoEncirclementFilterUnicycle`: radius 1.0 m).
- `target_protection/misc/` - offline analysis/plot scripts for the hardware bags (data not included).

## Dependencies (README)

Crazyswarm2 fork (dimitriasilveria/crazyswarm2), CrazySim fork (dimitriasilveria/CrazySim, firmware with the
LIMO integration), controller_pkg (`watch_dog`), crazy_encirclement_interfaces, motion_capture_tracking
(interfaces), cflib from source + mujoco in `~/venvs/crazyflie`, adapted `limo_ros2` MuJoCo model
(not public).

## Docker (replication)

- `Dockerfile` (`ros:jazzy-ros-base`, CPU only): clones the dependencies at pinned commits into
  `/home/demo/ros2_ws/src`, builds the CrazySim SITL firmware (`cf2`), creates `~/venvs/crazyflie` (cflib from
  source, mujoco 4.2.0), builds the workspace with colcon (skips `crazyflie_server_cpp`, `crazyflie_sim`,
  `crazyflie_examples`, `motion_capture_tracking` node). The MuJoCo viewer flag `--vis` in CrazySim's
  `sitl_multiagent_text.sh` is replaced by `${CRAZYSIM_VIS}` (empty = headless). `rviz2` is installed only
  because the launch file forces it on in simulation; without a display it exits immediately.
  Runs as non-root user `demo`.
- `docker/config/crazyflies_sim.yaml` - 4 enabled vehicles (C23 attacker, C24-C26 defenders, UDP ports
  19850-19853), from the `simulation` branch of the Crazyswarm2 fork.
- `docker/config/limo.xml` - minimal mocap body `LIMO` replacing the unpublished adapted LIMO model.
- `docker/config/simulation_experiment_long_protection.yaml` - optional schedule (`-e DEMO_SCHEDULE=...`) that
  releases the attacker at 80 s instead of 40 s, for a longer moving-target protection phase.
- `docker/demo/run_demo.bash` (CMD) - runs the launch with `use_sim:=True simulation_layout_seed:=$DEMO_SEED`,
  plus `docker/demo/monitor.py` for `DEMO_DURATION` s, then stops everything. The monitor logs `/poses` and the
  mission events, writes `poses.csv`, `summary.txt`, `launch.log` to `$DEMO_OUT` (default: a temp dir) and
  prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build -t osrr/quarrg__target_protection:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=88 osrr/quarrg__target_protection:demo
docker run --rm --cpus=3 -e DEMO_OUT=/out -v $PWD/out:/out -e DEMO_SEED=7 osrr/quarrg__target_protection:demo
docker run --rm -it osrr/quarrg__target_protection:demo bash
```
