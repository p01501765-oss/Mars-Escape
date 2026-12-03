# Robot Controller (Gazebo) - Deep Dive

This document provides a comprehensive, step-by-step breakdown of the `robot_controller_gazebo.py` script in the quadx project. The goal is to help you understand the high-level flow, the main components, and the detailed roles of each method and class, so you can reason about the robot control pipeline from start to finish.

---

## High-Level Overview

The `robot_controller_gazebo.py` script is the main entry point for controlling a quadruped robot in a Gazebo simulation using ROS 2. It acts as a bridge between high-level robot commands (like mode and velocity) and the low-level joint commands that move the robot's legs. The script is structured as a ROS 2 node, subscribing to command topics, running a control loop, and publishing joint angle commands to the robot in simulation.

**Key responsibilities:**
- Initialize the robot's geometry and control logic
- Subscribe to robot command topics (mode, velocity)
- Run a periodic control loop
- Compute joint angles using inverse kinematics
- Publish joint commands to Gazebo

---

## Main Components and Their Roles

### 1. ROS 2 Node: `RobotControllerNode`
This is the core class that encapsulates all robot control logic. It inherits from `rclpy.node.Node` and manages the lifecycle of the controller.

#### **Initialization (`__init__` method):**
- **Startup Delay:** Waits a few seconds before sending commands to ensure the simulation is ready.
- **Parameters:** Reads parameters like `verbose` (for logging) and `robot_id` (for multi-robot setups).
- **Robot Geometry:** Defines the robot's body and leg dimensions.
- **Robot Logic:** Instantiates the main robot control object (`RobotController.Robot`) and the inverse kinematics solver (`robot_IK.InverseKinematics`).
- **Publishers/Subscribers:**
  - Publishes joint commands to the simulation.
  - Subscribes to mode and velocity command topics.
- **Timer:** Sets up a periodic timer to run the control loop at a fixed rate (e.g., 60 Hz).

#### **Control Loop (`control_loop` method):**
This is the heart of the controller, called periodically by the timer.
- **Startup Check:** Ensures the startup delay has passed before sending commands.
- **Run Robot Logic:** Calls the robot's main `run()` method to compute desired leg positions.
- **Controller Switching:** Optionally changes the control mode if needed.
- **State Extraction:** Reads the robot's current body position and orientation.
- **Inverse Kinematics:** Uses the IK solver to convert leg positions and body pose into joint angles.
- **Publishing:** Sends the computed joint angles to the simulation.
- **Error Handling:** Logs any errors that occur during the loop.

### 2. Robot Logic: `RobotController.Robot`
This object encapsulates the robot's state, control logic, and callback methods for handling incoming commands.
- **State Management:** Tracks the robot's current mode, velocity, and body pose.
- **Callbacks:**
  - `mode_callback`: Handles incoming mode commands (e.g., stand, walk).
  - `velocity_callback`: Handles incoming velocity commands.
- **Main Logic:** The `run()` method computes the desired leg positions based on the current state and commands.
- **Controller Switching:** The `change_controller()` method allows dynamic switching between different control strategies if needed.

### 3. Inverse Kinematics: `robot_IK.InverseKinematics`
This object is responsible for converting desired leg tip positions and body pose into joint angles for each leg.
- **Initialization:** Takes the robot's geometry as input.
- **Computation:** The `inverse_kinematics()` method calculates the required joint angles for all legs, given the desired positions and orientation.

### 4. ROS 2 Communication
- **Publishers:**
  - `joint_command_publisher`: Publishes joint angle arrays to the Gazebo simulation.
- **Subscribers:**
  - Listens for mode and velocity commands to update the robot's behavior in real time.

### 5. Main Entry Point
- The `main()` function initializes the ROS 2 system, creates the node, and starts spinning (processing callbacks and timers).

---

## Detailed Flow: Step by Step

1. **Startup:**
   - The script is launched as a ROS 2 node.
   - Waits for a startup delay to ensure Gazebo is ready.
   - Initializes robot geometry, control logic, and communication interfaces.

2. **Listening for Commands:**
   - Subscribes to topics for robot mode and velocity.
   - Incoming messages update the robot's internal state via callback methods.

3. **Periodic Control Loop:**
   - Runs at a fixed rate (e.g., 60 Hz).
   - If startup is complete, proceeds to control logic.
   - Calls the robot's `run()` method to determine desired leg positions.
   - Optionally switches control strategies if needed.
   - Extracts the robot's current body position and orientation.
   - Uses the inverse kinematics solver to compute joint angles for all legs.
   - Publishes the joint angles to the simulation.

4. **Error Handling and Logging:**
   - Any exceptions in the control loop are logged for debugging.
   - Verbose mode provides additional logging for development and debugging.

5. **Shutdown:**
   - On exit, the node is destroyed and ROS 2 is cleanly shut down.

---

## Summary Table: Key Classes and Methods

| Component                        | Role/Responsibility                                                                 |
|-----------------------------------|-----------------------------------------------------------------------------------|
| `RobotControllerNode`             | Main ROS 2 node, manages lifecycle, communication, and control loop                |
| `__init__`                        | Initialization: parameters, geometry, robot logic, publishers/subscribers, timer   |
| `control_loop`                    | Periodic control: runs robot logic, computes IK, publishes joint commands          |
| `RobotController.Robot`           | Encapsulates robot state, control logic, and command callbacks                     |
| `run()`                           | Computes desired leg positions based on current state and commands                 |
| `change_controller()`             | Switches between control strategies if needed                                      |
| `mode_callback`, `velocity_callback` | Handle incoming mode and velocity commands                                         |
| `robot_IK.InverseKinematics`      | Computes joint angles from leg positions and body pose                             |
| `inverse_kinematics()`            | Main IK computation method                                                         |

---

## Conclusion

The `robot_controller_gazebo.py` script is a well-structured ROS 2 node that bridges high-level robot commands and low-level joint actuation in simulation. It leverages modular components for robot logic and inverse kinematics, and uses ROS 2's communication infrastructure to interact with the rest of the system. Understanding each component and their interactions is key to extending or debugging the robot control pipeline.

For further details, refer to the source code and the documentation of the `RobotController` and `robot_IK` modules.

---

# Data Flow and Format Intuition

This section provides concrete examples and intuition for the format of data at each step and method in the robot controller pipeline.

---

## 1. Initialization and Parameters

**Parameters:**
- `verbose`: bool (e.g., `True` or `False`)
- `robot_id`: int (e.g., `1`)

**Example:**
```python
self.verbose = True
self.robot_id = 1
```

---

## 2. ROS 2 Communication

### Subscribed Topics
- `robot_mode`: `RobotModeCommand` message
- `robot_velocity`: `RobotVelocity` message

**Example: RobotModeCommand**
```python
# RobotModeCommand.msg
string mode  # e.g., "STAND"
uint16 robot_id  # e.g., 1
```

**Example: RobotVelocity**
```python
# RobotVelocity.msg
float64 linear_x  # e.g., 0.2
float64 linear_y  # e.g., 0.0
float64 angular_z # e.g., 0.1
uint16 robot_id   # e.g., 1
```

### Published Topic
- `joint_group_controller/commands`: `Float64MultiArray`

**Example: Float64MultiArray**
```python
# Float64MultiArray
float64[] data  # e.g., [0.1, -0.2, 0.3, ...] (12 joint angles for 4 legs)
```

---

## 3. Callbacks

### mode_callback(msg: RobotModeCommand)
- **Input:**
   - `msg.mode`: e.g., "STAND"
   - `msg.robot_id`: e.g., 1
- **Effect:** Updates robot's mode state.

### velocity_callback(msg: RobotVelocity)
- **Input:**
   - `msg.linear_x`: e.g., 0.2
   - `msg.linear_y`: e.g., 0.0
   - `msg.angular_z`: e.g., 0.1
   - `msg.robot_id`: e.g., 1
- **Effect:** Updates robot's velocity state.

---

## 4. Control Loop Data Flow

### Step-by-Step Example

#### a. Robot State
- `body_local_position`: `[dx, dy, dz]` (e.g., `[0.0, 0.0, 0.25]`)
- `body_local_orientation`: `[roll, pitch, yaw]` (e.g., `[0.0, 0.0, 0.0]`)

#### b. run() Method
- **Output:**
   - `leg_positions`: `np.ndarray` shape (4, 3), e.g.,
      ```python
      array([
         [0.2,  0.1, -0.25],  # FL
         [0.2, -0.1, -0.25],  # FR
         [-0.2, 0.1, -0.25],  # RL
         [-0.2, -0.1, -0.25], # RR
      ])
      ```

#### c. change_controller() Method
- **Effect:** May switch internal control strategy (no direct data output, but may affect future `run()` results).

#### d. Inverse Kinematics
- **Input:**
   - `leg_positions`: as above
   - `dx, dy, dz, roll, pitch, yaw`: as above
- **Output:**
   - `joint_angles`: `list[float]` (length 12), e.g.,
      ```python
      [0.1, -0.2, 0.3, 0.1, -0.2, 0.3, 0.1, -0.2, 0.3, 0.1, -0.2, 0.3]
      # [FL_hip, FL_thigh, FL_knee, FR_hip, ..., RR_knee]
      ```

#### e. Publishing
- **Message:**
   - `Float64MultiArray.data`: as above

---

## 5. Error Handling
- **If an exception occurs:**
   - Error message is logged, e.g.,
      ```
      Error in control loop: IK failed for leg 2
      ```

---

## 6. Main Entry Point
- **No data transformation here, just node lifecycle management.**

---

## Summary Table: Data Formats

| Method/Component         | Input Data Example                                      | Output Data Example                                   |
|-------------------------|---------------------------------------------------------|-------------------------------------------------------|
| mode_callback           | RobotModeCommand(mode="STAND", robot_id=1)             | Updates internal mode state                           |
| velocity_callback       | RobotVelocity(linear_x=0.2, angular_z=0.1, robot_id=1)  | Updates internal velocity state                       |
| run()                   | Internal state                                         | np.ndarray (4,3) leg positions                       |
| change_controller()     | None                                                    | Switches control logic (no direct output)             |
| inverse_kinematics()    | leg_positions, dx, dy, dz, roll, pitch, yaw             | list[float] (12 joint angles)                         |
| publish (Float64MultiArray) | joint_angles (list[float])                          | Publishes to topic as Float64MultiArray               |

---

## Intuitive Example: Full Cycle

1. **Receive mode command:**
    - `{mode: "STAND", robot_id: 1}`
2. **Receive velocity command:**
    - `{linear_x: 0.2, linear_y: 0.0, angular_z: 0.1, robot_id: 1}`
3. **Control loop runs:**
    - Robot state: position `[0,0,0.25]`, orientation `[0,0,0]`
    - `run()` computes leg positions:
       ```
       [[0.2, 0.1, -0.25], [0.2, -0.1, -0.25], [-0.2, 0.1, -0.25], [-0.2, -0.1, -0.25]]
       ```
    - IK computes joint angles:
       ```
       [0.1, -0.2, 0.3, 0.1, -0.2, 0.3, 0.1, -0.2, 0.3, 0.1, -0.2, 0.3]
       ```
    - Publishes joint angles as `Float64MultiArray` to Gazebo.

---

## Conclusion

At every step, data is transformed from high-level commands (mode, velocity) into low-level joint angles, with clear, structured formats. This section should help you visualize and reason about the data as it flows through the robot controller pipeline.
