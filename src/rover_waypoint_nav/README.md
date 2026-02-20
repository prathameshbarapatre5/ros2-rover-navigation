# Author: Prathmesh Barapatre

# Rover Waypoint Navigation

A ROS 2 (Humble) package that simulates a configurable 4-wheel differential-drive rover navigating through specific waypoints in Gazebo.

## Features

- **4-Wheel Differential Drive**: Configured using Gazebo ROS plug-ins with precisely calculated custom inertia and geometries suitable for Skid-Steer movement.
- **Dynamic Waypoint Injection**: The navigator node reads `[x]` and `[y]` waypoint arrays from ROS 2 Node parameters (instead of hardcoded indices).
- **Proportional Controller**: Implements a highly stable tracking methodology, computing and minimizing both distance and heading errors concurrently from `/odom`.
- **Integrated Gazebo Simulation**: Launches custom obstacles corresponding to waypoint nodes correctly inside the world matrix.

## Technical Specifications

### Kinematics and Physical Properties
- **Architecture**: 4-Wheel Skid-Steer geometry.
- **Dimensions**: Chassis is 0.6m (L) x 0.4m (W) x 0.15m (H).
- **Mass Distribution**: 10.0 kg chassis with four 1.0 kg continuous wheels.
- **Wheel Metrics**: 0.1m radius, 0.45m separation (track width) between left and right axles.

### Control System Strategy
- **Type**: Dual-Error Proportional (P) Tracking Controller layered beneath a threshold-based state machine.
- **Execution Rate**: Control loop evaluates Odometry quaternions and computes trigonometry offsets at 10Hz (0.1s timer).
- **Maneuver States**:
  - **State 1 (Align)**: If the heading error exceeds `0.15` radians, linear velocity (`X`) is killed, applying pure rotational thrust targeting the waypoint coordinate.
  - **State 2 (Traverse)**: Once aligned, a proportional forward thrust is triggered (capped safely at `0.6 m/s`) alongside sub-degree angular corrections to combat simulated Gazebo wheel-slip.

### ROS 2 Interface
- **Subscribed Topics**: `/odom` (`nav_msgs/Odometry`) for live spatial positional feedback.
- **Published Topics**: `/cmd_vel` (`geometry_msgs/Twist`) for direct kinematic motor commands.

## Installation 

1. Create a `src` directory in your ROS 2 workspace (if not created).
2. Clone this repository inside `src/`.
3. Build the workspace:
   ```bash
   colcon build --packages-select rover_waypoint_nav
   source install/setup.bash
   ```

## Usage

### Run with the Pre-configured Launch File
Start the entire simulation stack (Gazebo, robot spawner, TF publishers, and waypoint node).

```bash
ros2 launch rover_waypoint_nav rover_sim.launch.py
```

### Manual Waypoint Control Overrides
You can execute custom waypoints without bringing down Gazebo. The default waypoints execute and cleanly shut down immediately over their process lifespan.
To dispatch your own coordinates to the simulation at any given time (in a new terminal):

```bash
source install/setup.bash
ros2 run rover_waypoint_nav waypoint_node --ros-args -p waypoints_x:="[3.0, 3.0, 0.0]" -p waypoints_y:="[0.0, -3.0, 0.0]"
```

## File Structure & Directory Breakdown

Here is a breakdown of every important file in this repository and exactly what it does:

### `urdf/`
- **`rover.urdf.xacro`**: The physical blueprint of the rover. It defines the chassis (`base_link`), the 4 wheels, their physics properties (inertia and collisions), and contains the Gazebo Diff-Drive mathematical plug-in that publishes Odometry.

### `worlds/`
- **`rover.world`**: The 3D environment file for Gazebo. It spawns the light, the ground plane, and visually represents the custom physical waypoint markers (colored cylinders) that match the rover's trajectory path.

### `rover_waypoint_nav/`
- **`waypoint_node.py`**: The core logic software. This Python script subscribes to Gazebo's `/odom`, decodes the mathematical quaternion orientations into yaw angles, and computes proportional velocity commands (linear and angular) to publish back onto `/cmd_vel` to reach incoming waypoint arrays.

### `launch/`
- **`rover_sim.launch.py`**: The master startup script. With a single command, it automatically parses the URDF via `xacro`, spins up `robot_state_publisher`, starts the `gazebo` engine loaded with your `.world` file, drops the rover into the simulation, and kicks off your `waypoint_node.py` with default parameters.


