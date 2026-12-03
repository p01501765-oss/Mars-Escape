# Fix Guide: ROS 2 Humble Gazebo URDF Parser Bug

## Issue Summary
In ROS 2 Humble, the `gazebo_ros2_control` plugin contains a bug where its internal XML parser fails to handle certain special characters within **comments** (`<!-- ... -->`). This leads to a `Segmentation Fault (Segfault)` or a `Couldn't parse parameter override rule` error, causing the `controller_manager` to fail and Gazebo to crash.

## Triggers
The parser incorrectly attempts to interpret characters inside comment blocks as parameter rules. The main triggers are:
1.  **Colons (`:`)** inside comments. (e.g., `<!-- Note: Fix this -->`)
2.  **Semicolons (`;`)** inside comments.
3.  **Equals signs (`=`)** inside comments.

## Sanitization Steps

### Step 1: Automated Search and Replace
Run the following command from the root of your workspace (`/home/sai/ros_ws/quadx`) to strip these characters from all Xacro files:

```bash
find . -type f -name "*.xacro" -exec sed -i 's/<!--\(.*\)[:;=]\(.*\)-->/<!--\1 \2-->/g' {} +
```
*Note: You may need to run this multiple times if a single comment block contains more than one trigger character.*

### Step 2: Manual Check for Common Files
Specifically inspect the following files, as they often contain legacy comments:
- `quadx_description/xacro/robot.xacro`
- `quadx_description/xacro/leg.xacro`
- `quadx_description/xacro/gazebo.xacro`
- `quadx_description/xacro/ros2_control.xacro`

### Step 3: Rebuild and Verify
1.  Clean and rebuild the description package:
    ```bash
    colcon build --packages-select quadx_description --allow-overriding quadx_description
    source install/setup.bash
    ```
2.  Kill any lingering Gazebo processes:
    ```bash
    pkill -9 -f gazebo; pkill -9 -f gzserver; pkill -9 -f gzclient
    ```
3.  Launch the position control:
    ```bash
    ros2 launch quadx_locomotion position_control.launch.py
    ```

## Expected Result
When fixed, the Gazebo terminal will no longer show the `parser error` and you will see:
`[gzserver-1] [INFO] [gazebo_ros2_control]: Loaded gazebo_ros2_control.`
This confirms the `controller_manager` is alive and ready to load your controllers.
