# Autonomous robot navigation

A ROS 2 navigation stack for a simulated differential-drive robot. Click a goal point in Foxglove and the robot maps its surroundings with lidar, plans a path around obstacles with A*, and drives there using pure pursuit.

This is my solution to the [WATonomous](https://wiki.watonomous.ca/) ASD admissions assignment. The simulation, Docker setup, `watod` tooling and `odometry_spoof` node come from the [assignment template](https://github.com/WATonomous/wato_asd_training). I implemented the `costmap`, `map_memory`, `planner` and `control` nodes.

**Built with:** ROS 2 Humble, C++, Gazebo Fortress, Foxglove, Docker

## How it works

```mermaid
flowchart LR
    gazebo[Gazebo] -->|/lidar| costmap
    gazebo -->|/tf| odom[odometry_spoof]
    costmap -->|/costmap| map_memory
    map_memory -->|/map| planner
    foxglove[Foxglove] -->|/goal_point| planner
    planner -->|/path| control
    control -->|/cmd_vel| gazebo
    odom -->|/odom/filtered| map_memory
    odom -->|/odom/filtered| planner
    odom -->|/odom/filtered| control
```

| Node | What it does |
| --- | --- |
| `costmap` | Turns each lidar scan into a 30 m x 30 m grid centred on the robot's lidar, with 0.1 m cells. Cost falls off linearly from each obstacle over 1.5 m. |
| `map_memory` | Merges costmaps into a 60 m x 60 m global map. Checks once per second and updates if the robot has moved at least 0.5 m. Keeps the highest cost seen in each cell, so walls stay on the map when out of view. |
| `planner` | Runs 8-connected A* on the global map, with a penalty for cells near obstacles. Replans every 0.5 s and whenever the map updates, until the robot is within 0.5 m of the goal. |
| `control` | Follows the path with pure pursuit at 10 Hz, using a 1.5 m lookahead and a constant 1.0 m/s. Stops within 0.3 m of the end of the path. |
| `odometry_spoof` | Publishes the robot's pose from the simulator's transforms as odometry. |

The planner first looks for a path that stays about 1.2 m from known obstacles. If there isn't one, it tries again with a clearance of about 0.3 m.

## Getting started

### Prerequisites

- Ubuntu 22.04 or newer, Windows with [WSL](https://learn.microsoft.com/en-us/windows/wsl/install), or macOS
- Git
- Docker with Docker Compose: [Docker Engine](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository) on Linux, or Docker Desktop on macOS
- [Foxglove](https://foxglove.dev/download)

ROS 2 and Gazebo run inside the containers, so you don't need to install them.

### Run the simulation

1. Clone the repo:

   ```bash
   git clone https://github.com/Ixe9230/wato_asd_training.git
   cd wato_asd_training
   ```

2. On an ARM machine, such as an Apple silicon Mac, create a file named `watod-config.local.sh` in the repo root. It replaces `watod-config.sh`, so it needs both lines:

   ```bash
   ACTIVE_MODULES="robot gazebo vis_tools"
   PLATFORM="arm64"
   ```

3. Build and start the containers:

   ```bash
   ./watod up --build
   ```

4. In a second terminal, from the repo root, find the Foxglove port. It depends on your user ID:

   ```bash
   grep FOXGLOVE_BRIDGE_PORT modules/.env
   ```

5. In Foxglove, open a Foxglove WebSocket connection to `ws://localhost:<port>`.
6. Import the layout file from the `config/` folder.

### Send the robot to a goal

Use the publish tool in Foxglove's 3D panel to click a point on the map. The layout already publishes it to `/goal_point`.

If the robot doesn't move, check the terminal running `watod`. The planner logs `No valid path found` when the goal is inside or too close to an obstacle.

To stop everything:

```bash
./watod down
```

## Tuning

These values are set in the C++ source, so rebuild with `./watod up --build` after changing them. The `params.yaml` files aren't used yet.

| Setting | Value | File in `src/robot/` |
| --- | --- | --- |
| Obstacle inflation radius | 1.5 m | `costmap/src/costmap_core.cpp` |
| Distance between map updates | 0.5 m | `map_memory/include/map_memory_node.hpp` |
| Planner cost limits (preferred, fallback) | 20, 80 | `planner/src/planner_core.cpp` |
| Lookahead distance | 1.5 m | `control/src/control_core.cpp` |
| Driving speed | 1.0 m/s | `control/src/control_core.cpp` |

## Known limitations

- The map never clears old obstacles, so anything that moves leaves a permanent mark.
- The planner treats unexplored space as free and replans as obstacles come into view.
- Odometry comes straight from the simulator, so there is no localization or sensor noise handling.

## Project structure

```text
config/        Foxglove layout
docker/        Dockerfiles
modules/       Docker Compose files
src/gazebo/    Simulated world and robot
src/robot/     Navigation nodes and launch file
src/samples/   Example ROS 2 nodes from the template
watod          Wrapper around Docker Compose
```

## License

[Apache 2.0](LICENSE)

## Demo

<img width="560" height="624" alt="demo" src="https://github.com/user-attachments/assets/8ac330e4-dfe7-4e53-a60e-0e82b685be2b" />


