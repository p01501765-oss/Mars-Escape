# Fix: ros2_control URDF Parsing Error

## Issue Description
When attempting to launch the QuadX robot in Gazebo with the `gazebo_ros2_control` plugin, the following error was encountered in the terminal:

```
[gzserver-1] [ERROR] [gazebo_ros2_control]: parser error Couldn't parse parameter override rule: '--param robot_description:=<?xml version="1.0" ?>...
```

This error prevented the `controller_manager` from initializing correctly, leading to failures when trying to load or switch controllers.

## Root Cause
The `gazebo_ros2_control` plugin (specifically in ROS 2 Humble) uses a parser that is extremely sensitive to the content of the `robot_description` parameter. It was discovered that having **colons (`:`)** or **semicolons (`;`)** within XML comments (`<!-- ... -->`) in the Xacro/URDF file triggers this parsing error.

Even harmless comments like `<!-- Note: ROS 1 transmission removed -->` can cause the entire plugin to fail because it mistakenly interprets the colon as a parameter override delimiter or a malformed rule.

## Solution
The solution is to remove or replace all colons and semicolons within XML comments in the robot description files.

### Implementation
Run the following command in the `xacro` directory to sanitize the files:

```bash
find . -type f -name "*.xacro" -exec sed -i 's/<!--\(.*\)[:;]\(.*\)-->/<!--\1 \2-->/g' {} +
```

This command replaces colons and semicolons with spaces inside any comment blocks.

## Prevention
When documenting URDF/Xacro files for use with `gazebo_ros2_control`, avoid using special characters like `:`, `;`, or `=` within comments. Use plain text or alternative punctuation like dashes (`-`) or commas (`,`).
