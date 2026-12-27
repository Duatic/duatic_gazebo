# duatic_gazebo
[![Jazzy](https://github.com/Duatic/duatic_gazebo/raw/badges/jazzy.svg)](https://github.com/Duatic/duatic_gazebo/actions/workflows/ci.yml)
[![Kilted](https://github.com/Duatic/duatic_gazebo/raw/badges/kilted.svg)](https://github.com/Duatic/duatic_gazebo/actions/workflows/ci.yml)
[![Lyrical](https://github.com/Duatic/duatic_gazebo/raw/badges/lyrical.svg)](https://github.com/Duatic/duatic_gazebo/actions/workflows/ci.yml)
[![Rolling](https://github.com/Duatic/duatic_gazebo/raw/badges/rolling.svg)](https://github.com/Duatic/duatic_gazebo/actions/workflows/ci.yml)

## Overview

Provides Gazebo simulation worlds, robot spawning, and ROS-Gazebo bridge configuration for Duatic robots. Includes empty world and warehouse environment with AWS RoboMaker assets.

# License

The contents are licensed under the BSD-3-Clause  [license](LICENSE).\
Images in this repository are to be licensed separately if you want to use them for any other usecase than forking this repository. Please open an issue in order to get in touch with us.


## Usage

### Launch Simulation Environment

#### Using ROS Node (Recommended)

The `start_sim` node provides a managed way to start and stop the simulation. It automatically ensures the simulation container is properly shut down when the node terminates.

```bash
# Empty world (default)
ros2 run duatic_gazebo start_sim.py

# Warehouse world
ros2 run duatic_gazebo start_sim.py --ros-args -p world:=warehouse

# Headless simulation
ros2 run duatic_gazebo start_sim.py --ros-args -p world:=warehouse -p headless:=true
```

**Benefits:**
- Automatic cleanup: Docker container is stopped when node shuts down (Ctrl+C)
- ROS integration: Works as a standard ROS node with parameters
- Process management: Proper lifecycle handling

#### Using Launch File Directly

```bash
# Empty world (default)
ros2 launch duatic_gazebo gazebo.launch.py

# Warehouse world
ros2 launch duatic_gazebo gazebo.launch.py world:=warehouse

# Headless simulation
ros2 launch duatic_gazebo gazebo.launch.py world:=warehouse headless:=true
```

### Spawn Robot

Prerequisite: URDF is being published with the topic /{namespace}/robot_description

```bash
# Basic spawn
ros2 launch duatic_gazebo spawn.launch.py namespace:=robot1 spawn_pose:="[0.0, 0.0, 1.0, 0.0]"

# Multiple robots
ros2 launch duatic_gazebo spawn.launch.py namespace:=alpha spawn_pose:="[0.0, 0.0, 1.0, 0.0]" &
ros2 launch duatic_gazebo spawn.launch.py namespace:=beta spawn_pose:="[2.0, 2.0, 1.0, 1.57]" &
```

### ROS-Gazebo Bridge

```bash
# Launch bridge with config file
ros2 launch duatic_gazebo ros_gz_bridge.launch.py \
  namespace:=robot1 \
  world:=warehouse \
  config_file:=/path/to/bridge_config.yaml
```

## Launch Files

| File | Description |
|------|-------------|
| `gazebo.launch.py` | Main simulation environment |
| `spawn.launch.py` | Robot spawning interface |
| `ros_gz_bridge.launch.py` | ROS-Gazebo topic bridge |

## Nodes

### start_sim.py

ROS 2 node that manages the simulation Docker container lifecycle.

**Parameters:**
- `world` (string, default: "empty"): World name to load
- `headless` (bool, default: false): Run simulation without GUI

**Features:**
- Starts simulation container using docker compose
- Automatically stops container on node shutdown
- Proper cleanup with Ctrl+C
- ROS parameter support

**Example:**
```bash
ros2 run duatic_gazebo start_sim.py --ros-args -p world:=warehouse -p headless:=false
```

## Parameters

### gazebo.launch.py
| Parameter | Default | Description |
|-----------|---------|-------------|
| `world` | `"empty"` | World name (empty, warehouse) |
| `headless` | `false` | Run without GUI |
| `gz_models_path` | `""` | A ':'-separated list of Gazebo resource search paths |

### spawn.launch.py
| Parameter | Default | Description |
|-----------|---------|-------------|
| `namespace` | `"empty_namespace"` | Robot namespace |
| `spawn_pose` | `[0.0, 0.0, 0.0, 0.0]` | Spawn pose `[x, y, z, yaw]` (all floats) |

### ros_gz_bridge.launch.py
| Parameter | Default | Description |
|-----------|---------|-------------|
| `namespace` | `"empty_namespace"` | Robot namespace |
| `world` | `"undefined"` | World name |
| `config_file` | - | Bridge configuration file |

## Available Worlds

- **duatic_empty**: Minimal environment for basic testing
- **warehouse**: AWS RoboMaker warehouse with shelves, pallets, and clutter
- **bag_lifting**: Demo booth with a wall, pallet, table, and rice bags, used for pick/place demos
- **bag_sorting**: Six bags on three tables, can be sorted onto the pallets
- **bag_sorting_single**: One bag on the middle table, for general application testing
- **klt_rack_stocking**: Walled 8 m x 6 m room with a roller flow rack at the north wall, its
  loading end toward the room. The DXTR spawns at the origin with a KLT box on its rear deck
- **klt_pallet_picking**: The `klt_rack_stocking` room with a 1.0 m x 1.2 m x 0.144 m pallet
  1 m ahead of the origin, loaded with three layers of five blue KLT boxes each: three side by
  side with the short side toward the robot, then two with the long side toward it. Two more
  stacks are static blocks of the pallet's footprint and 0.975 m height, to the right
  (y = -1.25 m, 0.05 m from the first pallet) and to the left (y = 1.45 m, 0.25 m from it)

A world per scenario beats clearing objects at runtime: with the objects already in place,
a fresh simulation is the reset. Occupancy maps live in `maps/`, one pair per world under
the same basename, and are derived from the world geometry, so move a wall in the `.sdf`
and the map is silently wrong. Maps recorded at a real site are instance data and live in
`/srv/duatic/maps`.

`scripts/sdf_to_map.py` regenerates a world's map by slicing its visual geometry, which is
what a simulated LIDAR renders (default height 0.25 m, override with `--height`). Only outline
cells next to free space connected to the spawn point are occupied; the inside of objects and
the far side of closed walls stay free (default spawn point is the world origin, override with
`--seed X Y`).

```bash
python3 scripts/sdf_to_map.py worlds/warehouse.sdf
```

## Grabbable Models

Stacked dynamic models slow the simulation down. A world can instead hold them static and let
`swap_on_approach.py` make each one dynamic when a gripper comes near. Only a model with no other
grabbable resting on it is swapped, and it stays dynamic afterwards. A grabbable is a direct child
of the world, with box collisions, links at its origin and poses without attributes.

```xml
<sdf version="1.9" xmlns:duatic="http://duatic.com/sdf">
  ...
  <model name="crate_1">
    <static>true</static>
    <duatic:grabbable/>
    ...
  </model>
```

The model needs its inertial and box collisions. `gazebo.launch.py` starts the node, which exits in a
world without grabbable models. Its node parameters are `gripper_links` (regex on link names, default
`(wrist_2|gripper)`) and `reach` (metres from a gripper link to the model, default 0.35).

## Assets

### AWS RoboMaker Models
- Warehouse infrastructure (shelves, walls, ground)
- Props (buckets, lamps, trash cans, pallet jacks)
- Clutter objects for realistic environments

### Bag Lifting Demo Models
- Demo booth (`booth`)
- Pallet, table, and rice bag props (`pallet`, `table`, `bag`)


# Contributing

Please see the [Contributing guide](./CONTRIBUTING.md)
