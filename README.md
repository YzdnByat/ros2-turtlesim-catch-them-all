# Autonomous Multi-Target Pursuit in ROS 2

**ROS 2 Jazzy · Ubuntu 24.04 · Python 3.12 · Turtlesim**
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS-E95420)
![Python](https://img.shields.io/badge/Python-3.12-3776AB)

A simulation-based robotics project implementing autonomous target pursuit through pose feedback, proportional heading control and distributed ROS 2 communication. A master turtle pursues randomly spawned stationary targets, requests their removal upon arrival, and selects the next target dynamically.

Developed as the final practical project of the ROS 2 for Beginners fundamentals course.

## Features

- Closed-loop motion control using a real-time master turtle pose subscription.
- Constant forward speed with proportional angular velocity and angle normalization.
- Configurable nearest-target or first-in-first-out selection.
- Periodic randomized target spawning within simulation boundaries.
- Custom ROS 2 message and service interfaces.
- Asynchronous spawn, catch and kill service communication.
- Callback-group separation for the nested kill request.
- Parameter-based configuration and single-command XML launch.

## Architecture

![ROS 2 topic graph recorded during the local project](docs/ros2_graph.webp)

The provided RQT screenshot shows the topic connections. The following diagram includes the service calls as well.

```mermaid
flowchart LR
    S([turtle_spawner]) -->|publishes| A[/alive_turtles/]
    A -->|subscribes| C([turtle_controller])
    T([turtlesim]) -->|pose feedback| P[/turtle1/pose/]
    P --> C
    C -->|velocity commands| V[/turtle1/cmd_vel/]
    V --> T
    C -. catch_turtle .-> S
    S -. spawn and kill .-> T
```

## Controller

Let the master turtle's position and heading be `(x, y, theta)` and the target be `(xt, yt)`. The controller calculates the Euclidean position error and desired heading.

```text
dx = xt - x
dy = yt - y
distance = hypot(dx, dy)
heading_error = atan2(sin(atan2(dy, dx) - theta),
                      cos(atan2(dy, dx) - theta))
angular_velocity = 4.0 * heading_error
```

At a control rate of 10 Hz, the controller selects a target:

- **Closest:** Evaluate the current distance to all alive targets and select the minimum in O(n).
- **FIFO:** Select the first entry in the alive-target array.

It commands constant forward speed of 1.5 when the heading error is within 0.4 radians and turns in place otherwise. On entering the 0.1-unit catch radius, it stops and requests a catch. A newly spawned nearer target can preempt the previous target between catch operations.

The spawner is responsible for adding targets only after a successful spawn response and removing them from its authoritative list after the kill service responds.

## ROS 2 communication

### Topics

| Topic | Message | Publisher | Subscriber |
| --- | --- | --- | --- |
| `/turtle1/pose` | `turtlesim/msg/Pose` | Turtlesim | Controller |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Controller | Turtlesim |
| `/alive_turtles` | `turtle_catch_interfaces/msg/TurtleArray` | Spawner | Controller |

### Services

| Service | Interface | Client | Server |
| --- | --- | --- | --- |
| `/spawn` | `turtlesim/srv/Spawn` | Spawner | Turtlesim |
| `/catch_turtle` | `turtle_catch_interfaces/srv/CatchTurtle` | Controller | Spawner |
| `/kill` | `turtlesim/srv/Kill` | Spawner | Turtlesim |

### Package structure

```text
src/
├── turtlesim_catch_them_all/   # Controller and spawner nodes
├── turtle_catch_interfaces/    # Turtle, TurtleArray and CatchTurtle
└── turtle_catch_bringup/       # XML launch and YAML parameters
docs/                          # ROS graph screenshot
```

## Build

The repository is a ROS 2 workspace. Install ROS 2 Jazzy, the standard ROS development tools, and Turtlesim on Ubuntu 24.04.

From the repository root, open a fresh shell:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch turtle_catch_bringup turtle_catch.launch.xml
```

The launch file starts Turtlesim, the controller and the spawner. Press Ctrl+C to stop the application.

To spawn two turtles per second:

```bash
ros2 launch turtle_catch_bringup turtle_catch.launch.xml spawn_frequency:=2.0
```

## Configuration

The parameter file is [turtle_catch.yaml](src/turtle_catch_bringup/config/turtle_catch.yaml).

| Node | Parameter | Default | Description |
| --- | --- | --- | --- |
| Controller | `catch_closest_turtle_first` | `true` | Closest target first; set to false for FIFO |
| Spawner | `spawn_frequency` | `0.5` | Spawns per second |
| Spawner | `turtle_name_prefix` | `my_turtle` | Prefix used to generate unique target names |

The launch file also declares a `spawn_frequency` argument, defaulting to 0.5 Hz, which overrides the value in YAML. Change the launch argument for a different frequency, or change its launch-file default if desired. Changes to other YAML parameters require restarting the application.

To inspect the running system, source the workspace in a separate terminal:

```bash
ros2 node list
ros2 topic echo /alive_turtles
ros2 param get /turtle_spawner spawn_frequency
```

## Scope and limitations

- Simulated stationary targets with known positions; not a physical robot or perception system.
- Nearest-target selection is greedy rather than globally optimal.
- Parameters are read at startup; runtime reconfiguration is not implemented.
- Service timeouts and recovery from externally removed targets are not implemented.
- Restart all nodes together for a clean simulation with unique target names.
- Course work was run locally as shown by earlier screenshots. This packaged version was reconstructed from the implementation discussed during the course because the original Turtlesim directory was not in the uploaded archive. Its code and configuration were checked statically but the packaged workspace has not been built or runtime-tested on ROS 2 Jazzy.

## Attribution

Personal implementation of the ROS 2 for Beginners final Turtlesim project. The code uses the ROS 2 Turtlesim simulation package and its standard interfaces. Course materials and recordings are not included.

The distribution license has not been selected. The package metadata contains a license placeholder and the user's original placeholder maintainer email; review both before publishing.
