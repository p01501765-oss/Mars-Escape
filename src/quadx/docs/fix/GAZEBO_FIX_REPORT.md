# Fix: Gazebo Robot Stability and Orientation

## Issue Description
The robot exhibited unstable behavior in Gazebo, including "flying away" or "spawning upside down." A major contributor was a large drop height (0.6m) and starting in a "straight leg" configuration that caused high-impact forces and physics explosions.

## Root Causes
1.  **Ground Clipping**: Spawning too low with extended legs causes collision mesh overlap with the ground.
2.  **Impact Velocity**: Spawning at 0.6m created too much downward momentum.
3.  **Default Zero Pose**: The robot initially tried to hold 0.0 positions (straight legs), which is an unstable and unnatural pose for landing.

## Solution: Start in Standing Pose
To ensure the robot is stable from the first frame, we will spawn it already in its "standing" configuration.

### Implementation Plan
1.  **Joint Angles**: Use the `STAND` pose values:
    - **Hip**: 0.0
    - **Thigh**: 0.9
    - **Calf**: -1.7
2.  **Optimized Height**: Reduce spawn height to **0.38m**. This height closely matches the distance from the trunk to the feet in the stand pose, minimizing the drop while ensuring no ground clipping occurs at frame zero.
3.  **Explicit Orientation**: Maintain `-R 0.0 -P 0.0 -Y 0.0` to prevent any initial tilt.

### 2. Modular Sitting Spawn - Final Implementation
- **Action**: Updated `position_control.launch.py` to be modular (removed Gazebo launch) and set initial state to `SIT`.
- **Details**:
  - **Modular**: The file now assumes Gazebo is already running (e.g., via `ros2 launch quadx_description gazebo.launch.py`).
  - `z=0.2`: Optimized height for the sitting pose to prevent ground clipping while minimizing the drop.
  - `-initial_joint_positions`: Set to the `SIT` pose values (Front: 0.0, 0.4, -0.9 | Rear: 0.0, 1.5, -2.5).
- **Result**: The robot spawns in a stable sitting position. High-impact forces are avoided, and control is initialized cleanly.

### 4. How to run the Simulation
1.  **Launch Gazebo first**:
    `ros2 launch quadx_description gazebo.launch.py`
2.  **Launch the Control setup**:
    `ros2 launch quadx_locomotion position_control.launch.py`


