# Delta Picker

A 4-axis delta robot that picks items from a moving conveyor belt, then sorts them into bins or packs them
into trays. The repository covers the whole stack: closed-chain simulation, kinematics, motion planning,
vision, drive layer, safety monitor and an HTTP API.

**ROS 2 Jazzy · Gazebo Harmonic · ros2_control · C++ / Python · Ubuntu 24.04**

> **Status:** works in simulation and with mock drives. It has not run on a real robot: the EtherCAT
> connection to the drives is not written yet, and the drive limits are provisional.

## Results

Measured in Gazebo with the provisional drive limits.

| | |
|---|---|
| Sorting at 0.25 m/s belt speed, 300 items | all 229 graspable items picked, each into the right bin |
| Sorting at 0.50 m/s, 300 items | 98.7 % of graspable items |
| 25/305/25 mm pick-and-place cycle, 1 kg | 0.744 s (80.7 per minute) |
| Packing 5 trays of 4 x 6 | 120 of 120 placed; mean position error 0.14 mm, largest 0.31 mm |
| Door switch to standstill, during a move | mean 21.5 ms, longest 29 ms |

*Graspable* means at least as wide as the 30 mm vacuum cup. The default stream has items from 20 to 80 mm, and
about a quarter are too narrow, so roughly 76 % of all items are picked. The simulated drives follow perfectly;
expect larger position errors on real hardware.

## Packages

| Package | What it does |
|---|---|
| `delta_description` | Geometry file, URDF, closed-chain SDF, meshes, `delta_tf` |
| `delta_motion` | Forward and inverse kinematics, workspace check, planner, `pick_place` action |
| `robot_arm_hardware` | ros2_control hardware: homing, limits, brakes; mock drives |
| `robot_simulation` | Gazebo cell: belt, encoder, camera, door, vacuum cup, item stream |
| `robot_tasks` | Vision, sorting, tray packing, safety monitor, HTTP API, benchmark |
| `robot_interfaces` | Messages, services, actions |
| `robot_bringup` | Launch files, controller settings, whole-system tests |

## How it works

```mermaid
flowchart LR
    API[HTTP API] --> T[sort_picker / tray_packer]
    CAM[Camera] --> V[vision_node] --> T
    ENC[Belt encoder] --> T
    T -- pick_place --> M[motion_node]
    ENC --> M
    M -- trajectory --> C[ros2_control]
    C --> G[Gazebo] & H[Mock drives]
    S[safety_monitor] -- safety/stop --> M
```

- **Tracking:** detections are stored in belt coordinates, so an item seen in many images stays one item. The
  picker takes the item that will leave the work zone first.
- **Motion:** each move goes up, over and down with overlapping corners, built from jerk-limited
  [Ruckig](https://github.com/pantor/ruckig) profiles. The whole path is checked against joint, torque and grip
  limits. For belt picks, the sideways move is planned in the belt's frame so the cup meets the item at belt speed.
- **Payload:** acceleration drops for heavier items so that the cup keeps hold.
- **Closed chain:** URDF cannot describe a closed loop, so `delta_tf` places the effector using the forward
  kinematics. The Gazebo model has the complete chain, closed at startup by the `LoopClosure` plugin.

## Install

Clone the repository as the `src` folder of a workspace:

```bash
sudo apt install python3-fastapi python3-uvicorn python3-httpx   # HTTP API and its test
mkdir -p ~/delta_ws && cd ~/delta_ws
git clone https://github.com/pan-k15/delta_robot.git src

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y    # first time: sudo rosdep init; rosdep update
colcon build
source install/setup.bash
```

## Run the simulation

```bash
ros2 launch robot_bringup sim.launch.py
```

Gazebo opens and items come down the belt. Start sorting from a second terminal:

```bash
curl -X POST localhost:8000/delta/sort/start
curl localhost:8000/delta/stats
curl -X POST localhost:8000/delta/sort/stop
```

Or without the HTTP API (source `install/setup.bash` first):

```bash
ros2 action send_goal -f /sort_items robot_interfaces/action/SortItems "{item_count: 50}"
```

To pack trays, launch with the stream of small blocks:

```bash
ros2 launch robot_bringup sim.launch.py items:=items_packing
curl -X POST localhost:8000/delta/pack -H 'Content-Type: application/json' \
     -d '{"tray_rows": 4, "tray_cols": 6, "item_class": "pack_box"}'      # second terminal
```

Common launch arguments (`--show-args` lists all):

| Argument | Default | |
|---|---|---|
| `gui` | `true` | `false` runs without a window |
| `belt_speed` | `0.25` | m/s, 0 to 0.5 |
| `items` | `items` | `items_packing`, `items_cycle`; or `items_file:=` your own YAML |
| `rate`, `seed`, `count` | from the YAML | item stream; the same seed gives the same items |
| `results_dir` | `~/delta_results` | CSV logs; empty = none |

### Without Gazebo

```bash
ros2 launch robot_bringup view.launch.py                             # the model in RViz, with sliders
ros2 launch robot_bringup hardware.launch.py mock:=true gui:=true    # homing and motion on mock drives
```

The mock has no belt, camera or items. `mock:=false` does not work until a real bus is implemented behind
`DriveBus` (`robot_arm_hardware/include/robot_arm_hardware/drive_bus.hpp`).

## HTTP API

Interactive docs: <http://localhost:8000/docs>. The API listens on this computer only and has no login.

| Call | Body |
|---|---|
| `POST /delta/sort/start` | optional `{"item_count": 0, "duration": 0, "class_to_bin": {}}`; 0 = no limit |
| `POST /delta/sort/stop` | also stops packing |
| `POST /delta/pack` | `{"tray_rows": 4, "tray_cols": 6, "item_class": "pack_box", "num_trays": 1}` |
| `GET /delta/status` | state, safety, belt speed, tray progress |
| `GET /delta/stats` | picked, missed, failed by reason, picks per minute |
| `POST /delta/reset` | restart after a safety stop |

## Safety stop

An open door, a lost door signal or the e-stop topic stops the arms and the belt. Nothing moves again until a
reset, which is refused while the cause is still there.

```bash
ros2 service call /cell/open_door std_srvs/srv/SetBool "{data: true}"    # false closes it
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"     # false releases it
curl -X POST localhost:8000/delta/reset
```

**This is software, not a safety function.** On a real machine the e-stop and door switch must cut the drives
through safety-rated hardware (STO).

## Configuration

| File | Contents |
|---|---|
| `delta_description/config/delta_geometry.yaml` | Dimensions, joint and drive limits, masses, work zone |
| `delta_motion/config/motion.yaml` | Speeds, accelerations, dwell times |
| `robot_simulation/config/cell.yaml` | Belt, camera, bins, tray, door |
| `robot_simulation/config/items*.yaml` | Item streams |
| `robot_tasks/config/tasks.yaml` | Colours, class-to-bin mapping, payloads, tray layout |
| `robot_tasks/config/camera.yaml` | Camera calibration |
| `robot_arm_hardware/config/delta.yaml` | Drives, gear ratios, homing |

The SDF files are generated. From the workspace root, run the first command after changing the geometry, and
the second after changing the cell layout or the belt geometry:

```bash
python3 src/delta_description/scripts/generate_sdf.py
python3 src/robot_simulation/scripts/generate_world.py src/delta_description/config/delta_geometry.yaml
```

## Tests and benchmarks

```bash
colcon test && colcon test-result --verbose    # the simulation tests need a graphics card
```

To repeat the measurements, start the simulation with `gui:=false` and the arguments shown, then run in a
second terminal:

```bash
ros2 run robot_tasks benchmark sort --speed 0.25 --items 300    # launch with rate:=1.0
ros2 run robot_tasks benchmark pack --trays 5                   # launch with items:=items_packing
ros2 run robot_tasks benchmark door --times 20
ros2 run robot_tasks benchmark cycle                            # launch with items:=items_cycle
```

## Known limitations

- There is no EtherCAT connection yet, so the real robot cannot run.
- Drive limits and vacuum values are placeholders, not from datasheets. All speeds and cycle times depend on them.
- Items narrower than 30 mm, and cylinders lying on their side, cannot be picked.
- When overfed (0.50 m/s, 3 items/s) the robot still makes about 43 picks per minute, but most items pass by.
- Items picked while the belt changes speed can be missed.
- A plain `kill` of `ros2 launch` can leave Gazebo running; use Ctrl-C, or `pkill -f "gz sim"` before restarting.
