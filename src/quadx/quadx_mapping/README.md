# QuadX Mapping Package

SLAM mapping and localization for the QuadX quadruped robot using SLAM Toolbox.

## Features

- **Mapping Mode**: Create 2D maps of environments using SLAM Toolbox
- **Localization Mode**: Localize robot in pre-saved maps
- **Map Management**: Easy CLI commands to save/load maps

## Usage

### 1. Start Simulation with Testbed World

```bash
ros2 launch quadx_bringup testbed_world.launch.py rviz:=true joy:=true
```

### 2. Start SLAM Mapping

In a new terminal:

```bash
ros2 launch quadx_mapping slam_mapping.launch.py
```

### 3. Drive Robot Around to Map

Use joystick (left analog stick) or keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Drive the robot around the environment to build the map. You can monitor the map in RViz by adding a Map display with topic `/map`.

### 4. Save the Map

When mapping is complete:

```bash
ros2 run quadx_mapping save_map <map_name>
```

Example:

```bash
ros2 run quadx_mapping save_map testbed_map
```

Maps are saved to `quadx_gazebo/maps/` with `.posegraph` and `.data` files.

### 5. Use Saved Map for Localization

To use a saved map for localization:

```bash
# Start simulation
ros2 launch quadx_bringup testbed_world.launch.py

# Start localization with saved map
ros2 launch quadx_mapping localization.launch.py map:=testbed_map
```

## Map Storage

Maps are stored in `quadx_gazebo/maps/` directory:
- `<map_name>.posegraph` - SLAM graph structure
- `<map_name>.data` - Map data

## Configuration

SLAM parameters can be tuned in [config/slam_toolbox_params.yaml](config/slam_toolbox_params.yaml).

Key parameters:
- `odom_frame`: `odom`
- `map_frame`: `map`
- `base_frame`: `base_link`
- `scan_topic`: `/scan`
- `minimum_travel_distance`: 0.2m (movement threshold to add scan)
- `loop_search_maximum_distance`: 3.0m (loop closure range)

## Launch Files

- [slam_mapping.launch.py](launch/slam_mapping.launch.py) - Start mapping mode
- [localization.launch.py](launch/localization.launch.py) - Start localization mode with saved map

## Scripts

- `save_map` - Save current SLAM map to file

## Dependencies

- `slam_toolbox` - SLAM implementation
- `nav2_map_server` - Map loading/serving
