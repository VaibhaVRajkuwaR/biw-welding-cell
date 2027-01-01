# BIW Side-Body Welding Cell

![Welding cell demo, 8x speed](docs/demo.gif)

Two-robot car body welding simulation using ROS 2 Jazzy, MoveIt 2,
Gazebo Harmonic and Python.

- Handling robot loads and unloads the side body
- Welding robot places 12 spot welds using PTP and LIN motions
- Automatic sequence with a cycle time report

## Cycle time (simulation)

| Load | Weld | Unload | Total |
|---|---|---|---|
| 23.8 s | 50.1 s | 22.5 s | 96.4 s |

## Run

```bash
mkdir -p ~/biw_ws/src && cd ~/biw_ws/src
git clone https://github.com/VaibhaVRajkuwaR/biw-welding-cell.git biw_cell
cd ~/biw_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch biw_cell moveit.launch.py
```

In a second terminal:

```bash
source ~/biw_ws/install/setup.bash
ros2 run biw_cell cell_controller --ros-args -p use_sim_time:=true
```

## Limitations

The grip is kinematic and welds are visual marks.
