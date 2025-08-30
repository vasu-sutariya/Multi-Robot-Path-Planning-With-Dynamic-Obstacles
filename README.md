# Multi Robot Path Planning With Dynamic Obstacles

![Multi Robot Path Planning](BOW.gif)

## Description

This repository implements and compares various path planning algorithms for multi-robot systems with dynamic obstacle detection. 

- **Sample-based algorithms**: RRT, RRT*, and RRT*FN
- **Grid-based algorithms**: Weighted A* path planning
- **Testing on real hardware**: UR10e and UR3 robots

## Features

- **3D Path Planning**: Advanced 3D path planning algorithms with obstacle avoidance
- **Multi-Robot Coordination**: Simultaneous control of UR10e and UR3 robots
- **Real-time Visualization**: 3D path visualization with matplotlib
- **ROS2 Integration**: Full ROS2 compatibility with proper node architecture
- **Safety Features**: Built-in safety limits and collision detection

## Algorithms Implemented

### Sample-Based Methods
- **RRT (Rapidly-exploring Random Trees)**: Fast exploration of configuration space
- **RRT***: Optimal variant with rewiring for path optimization
- **RRT*FN**: Fixed node variant for memory efficiency

### Grid-Based Methods
- **Weighted A***: Grid-based pathfinding with heuristic optimization


## Requirements

### System Requirements
- Ubuntu 20.04+ or Windows 10+
- Python 3.8+
- ROS2 Humble or newer

### Dependencies
```bash
# Core ROS2 packages
sudo apt install ros-humble-ur-description
sudo apt install ros-humble-robot-state-publisher
sudo apt install ros-humble-joint-state-publisher-gui
sudo apt install ros-humble-rviz2

# Python dependencies
pip install numpy matplotlib tf-transformations
```

## Installation

1. **Clone the repository**
```bash
git clone <repository-url>
cd MRS_ws
```

2. **Build the workspace**
```bash
colcon build --packages-select ur_dual_sim
source install/setup.bash
```

3. **Launch the simulation**
```bash
ros2 launch ur_dual_sim dual_ur.launch.py
```

## Usage

### Path Planning Algorithms

The repository implements several path planning algorithms that can be used for different scenarios:

#### A* Algorithm (Grid-based)
```python
# Plan path using A* algorithm
path, time_taken = robot_mover.a_star_3d(
    start=[0, 0, 0],
    goal=[2, 2, 2],
    robot_type='ur10e',
    grid_size=[5, 5, 5],
    step_size=0.2
)

# Visualize the planned path
robot_mover.visualize_path(start, goal, path, grid_size)
```

#### RRT Algorithm (Sample-based)
```python
# Plan path using RRT algorithm
path, time_taken = robot_mover.rrt_3d(
    start=[0, 0, 0],
    goal=[2, 2, 2],
    robot_type='ur10e',
    grid_size=[5, 5, 5],
    step_size=0.2,
    max_iterations=10000,
    goal_bias=0.1
)
```

#### RRT* Algorithm (Optimal sample-based)
```python
# Plan path using RRT* algorithm with rewiring
path, time_taken = robot_mover.rrt_star_3d(
    start=[0, 0, 0],
    goal=[2, 2, 2],
    robot_type='ur10e',
    grid_size=[5, 5, 5],
    step_size=0.025,
    max_iterations=10000,
    goal_bias=0.1,
    rewire_radius=0.1
)
```

#### RRT-Connect Algorithm (Bidirectional)
```python
# Plan path using RRT-Connect algorithm
path, time_taken = robot_mover.rrt_connect_3d(
    start=[0, 0, 0],
    goal=[2, 2, 2],
    robot_type='ur10e',
    grid_size=[5, 5, 5],
    step_size=0.2,
    max_iterations=10000,
    goal_bias=0.1
)
```

### Robot Control

#### Move Robots to Joint Positions
```python
# Move UR10e to specific joint angles
robot_mover.move_robot('ur10e', [0, -math.pi/4, math.pi/4, 0, 0, 0])

# Move UR3 to specific joint angles
robot_mover.move_robot('ur3', [0, -math.pi/4, 0, 0, 0, 0])
```

#### Get Robot End-Effector Pose
```python
# Get current end-effector position and orientation
position, orientation = robot_mover.get_end_effector_pose('ur10e')
print(f"Position: {position}")
print(f"Orientation (RPY): {orientation}")
```

#### Real Robot Control (via Socket)
```python
# Connect to real robots
s_UR10e, s_UR3 = robot_mover.connect_to_robots(
    ROBOT_IP_UR10e="192.168.0.51",
    ROBOT_IP_UR3="192.168.0.50",
    PORT=30003
)

# Move real robot with collision checking
success = robot_mover.move_real_robot('ur10e', joint_positions, s_UR10e, s_UR3)
if success:
    print("Movement completed successfully")
else:
    print("Collision detected!")
```

### Collision Detection and Safety

#### Check for Robot Collisions
```python
# Check for collisions between robot links
collisions = robot_mover.check_collisions()
if collisions:
    print(f"Collisions detected: {collisions}")
else:
    print("No collisions detected")
```

#### Obstacle Avoidance
```python
# Define obstacles as rectangular cuboids
obstacles = [
    {'center': (0.0, 0.4, 0.1), 'size': (0.2, 0.1, 0.2)},
    {'center': (0.5, 0.0, 0.3), 'size': (0.1, 0.3, 0.1)}
]

# Check if a position is collision-free
is_safe = not robot_mover.is_in_obstacle([0.1, 0.1, 0.1], 'ur10e')
```

### Visualization

#### 3D Path Visualization
```python
# Visualize the planned path with obstacles
robot_mover.visualize_path(start, goal, path, grid_size)
```

#### Robot Link Markers
```python
# Publish robot link markers for RViz visualization
robot_mover.publish_markers('ur10e')
robot_mover.publish_markers('ur3')
```

## Project Structure

```
MRS_ws/
├── src/
│   ├── ur_dual_sim/           # Main package
│   │   ├── scripts/           # Python scripts
│   │   │   ├── move_robots.py # Core path planning logic
│   │   │   └── sockets.py     # Communication utilities
│   │   ├── launch/            # Launch files
│   │   │   └── dual_ur.launch.py
│   │   └── ur_dual_sim/       # Python package
│   └── Universal_Robots_ROS2_Description/  # Robot descriptions
├── build/                     # Build artifacts
├── install/                   # Installation files
└── log/                       # Log files
```


