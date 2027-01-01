"""Robot description (URDF), built from layout.py."""
import math
from . import layout

# (offset from previous joint, rotation axis, lower limit, upper limit)
CHAIN = [
    ((0.00, 0, 0.50), '0 0 1', -3.14, 3.14),   # J1 base swivel
    ((0.00, 0, 0.30), '0 1 0', -1.60, 1.60),   # J2 shoulder
    ((0.00, 0, 1.10), '0 1 0', -2.40, 2.40),   # J3 elbow
    ((0.35, 0, 0.00), '1 0 0', -3.14, 3.14),   # J4 forearm roll
    ((0.75, 0, 0.00), '0 1 0', -2.10, 2.10),   # J5 wrist bend
    ((0.10, 0, 0.00), '1 0 0', -6.28, 6.28),   # J6 flange roll
]
DARK = (0.12, 0.12, 0.12)


def joint_names(robot):
    return [f'{robot}_joint{i}' for i in range(1, 7)]


def _shape(tag, size, xyz, extra=''):
    return (f'<{tag}><origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}"/>'
            f'<geometry><box size="{size[0]} {size[1]} {size[2]}"/></geometry>{extra}</{tag}>')


def _link(name, boxes):
    body = ''
    for i, (size, xyz, c) in enumerate(boxes):
        material = f'<material name="{name}_m{i}"><color rgba="{c[0]} {c[1]} {c[2]} 1"/></material>'
        body += _shape('visual', size, xyz, material) + _shape('collision', size, xyz)
    return (f'<link name="{name}"><inertial><mass value="10"/>'
            '<inertia ixx="0.5" ixy="0" ixz="0" iyy="0.5" iyz="0" izz="0.5"/></inertial>'
            f'{body}</link><gazebo reference="{name}"><gravity>false</gravity></gazebo>')


def _robot(robot):
    cfg = layout.ROBOTS[robot]
    c, tool = cfg['color'], cfg['tool_length']
    x, y, yaw = cfg['base']
    # Boxes of link0 (base) to link5: (size, position, colour)
    boxes = [
        [((0.6, 0.6, 0.1), (0, 0, 0.05), DARK), ((0.35, 0.35, 0.4), (0, 0, 0.3), DARK)],
        [((0.36, 0.36, 0.3), (0, 0, 0.15), c)],
        [((0.2, 0.24, 1.1), (0, 0, 0.55), c), ((0.26, 0.34, 0.26), (0, 0, 0), DARK)],
        [((0.35, 0.22, 0.22), (0.17, 0, 0), c), ((0.24, 0.3, 0.24), (0, 0, 0), DARK)],
        [((0.75, 0.16, 0.16), (0.375, 0, 0), c)],
        [((0.14, 0.18, 0.14), (0.02, 0, 0), DARK)],
    ]
    if robot == 'welder':      # spot welding gun
        flange = [((0.1, 0.16, 0.16), (0.08, 0, 0), DARK),
                  ((0.14, 0.1, 0.2), (0.18, 0, 0.04), (0.6, 0.6, 0.65)),
                  ((0.16, 0.035, 0.035), (tool - 0.08, 0, 0), (0.85, 0.4, 0.15))]
    else:                      # gripper beam with two pads
        flange = [((0.1, 0.16, 0.16), (0.08, 0, 0), DARK),
                  ((0.06, 0.6, 0.08), (tool - 0.08, 0, 0), (0.6, 0.6, 0.65)),
                  ((0.05, 0.08, 0.08), (tool - 0.025, 0.26, 0), DARK),
                  ((0.05, 0.08, 0.08), (tool - 0.025, -0.26, 0), DARK)]
    boxes.append(flange)

    # Bolt the base to the floor, then add links and joints
    parts = [f'<joint name="{robot}_fix" type="fixed"><parent link="world"/>'
             f'<child link="{robot}_link0"/><origin xyz="{x} {y} 0" rpy="0 0 {yaw}"/></joint>']
    parts += [_link(f'{robot}_link{i}', b) for i, b in enumerate(boxes)]
    for i, (name, (p, axis, lo, hi)) in enumerate(zip(joint_names(robot), CHAIN)):
        parts.append(
            f'<joint name="{name}" type="revolute"><parent link="{robot}_link{i}"/>'
            f'<child link="{robot}_link{i + 1}"/><origin xyz="{p[0]} {p[1]} {p[2]}"/>'
            f'<axis xyz="{axis}"/>'
            f'<limit lower="{lo}" upper="{hi}" effort="5000" velocity="3.0"/></joint>')
    # Tool centre point (TCP)
    parts.append(f'<link name="{robot}_tcp"/><joint name="{robot}_tool" type="fixed">'
                 f'<parent link="{robot}_link6"/><child link="{robot}_tcp"/>'
                 f'<origin xyz="{tool} 0 0"/></joint>')
    return ''.join(parts)


def urdf(controllers_file=None):
    xml = '<?xml version="1.0"?><robot name="biw_cell"><link name="world"/>'
    xml += ''.join(_robot(r) for r in layout.ROBOTS)
    if controllers_file:       # only needed for Gazebo
        xml += _control(controllers_file)
    return xml + '</robot>'


def _control(controllers_file):
    xml = ('<ros2_control name="cell_system" type="system"><hardware>'
           '<plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>')
    for robot in layout.ROBOTS:
        for name, home in zip(joint_names(robot), layout.HOME):
            xml += (f'<joint name="{name}"><command_interface name="position"/>'
                    f'<state_interface name="position"><param name="initial_value">{home}'
                    '</param></state_interface><state_interface name="velocity"/></joint>')
    return xml + ('</ros2_control><gazebo><plugin filename="libgz_ros2_control-system.so" '
                  'name="gz_ros2_control::GazeboSimROS2ControlPlugin">'
                  f'<parameters>{controllers_file}</parameters></plugin></gazebo>')



# ---------------- Gazebo world ----------------
def _box(name, size, xyz, color, yaw=0.0, glow=False):
    rgba = f'{color[0]} {color[1]} {color[2]} 1'
    emissive = f'<emissive>{rgba}</emissive>' if glow else ''
    return (f'<visual name="{name}"><pose>{xyz[0]} {xyz[1]} {xyz[2]} 0 0 {yaw}</pose>'
            f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
            f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>{emissive}</material>'
            '</visual>')


def _model(name, xyz, visuals):
    return (f'<model name="{name}"><static>true</static><pose>{xyz[0]} {xyz[1]} {xyz[2]} 0 0 0</pose>'
            f'<link name="link">{"".join(visuals)}</link></model>')


def _panel():
    visuals = []
    t = layout.PANEL_THICKNESS
    for i, (name, ((x1, y1), (x2, y2), width)) in enumerate(layout.PANEL_PARTS.items()):
        height = t - 0.001 * i     # avoids flicker where parts overlap
        visuals.append(_box(name, (math.hypot(x2 - x1, y2 - y1), width, height),
                            ((x1 + x2) / 2, (y1 + y2) / 2, height / 2),
                            (0.55, 0.65, 0.75), math.atan2(y2 - y1, x2 - x1)))
    return _model('side_body', layout.INPUT_STAND, visuals)


def _stand(name, spot, color):
    x, y, z = spot
    corners = [(-0.45, -0.38), (0.45, -0.38), (-0.45, 0.38), (0.45, 0.38)]
    posts = [_box(f'post{i}', (0.1, 0.1, z), (dx, dy, z / 2), color)
             for i, (dx, dy) in enumerate(corners)]
    posts.append(_box('zone', (2.0, 1.1, 0.005), (0, 0, 0.003), tuple(0.5 * v for v in color)))
    return _model(name, (x, y, 0), posts)


def world():
    models = [_stand('input_stand', layout.INPUT_STAND, (0.1, 0.3, 0.8)),
              _stand('weld_fixture', layout.FIXTURE, (0.8, 0.1, 0.1)),
              _stand('output_stand', layout.OUTPUT_STAND, (0.1, 0.6, 0.2)),
              _panel()]
    # Weld marks wait below the floor until they are needed
    dot, orange = (0.035, 0.035, 0.012), (1.0, 0.35, 0.0)
    models += [_model(f'spot{i}', (i * 0.1, 0, -1.0),
                      [_box('dot', dot, (0, 0, 0), orange, glow=True)])
               for i in range(len(layout.WELD_SPOTS))]
    models.append(_model('weld_seam', (0, 1.0, -1.0), [
        _box(f'dot{i}', dot, (x, y, layout.PANEL_THICKNESS), orange, glow=True)
        for i, (x, y) in enumerate(layout.WELD_SPOTS)]))

    yellow = (0.9, 0.8, 0.0)
    fence = [_box(f'bar{i}', (0.06, 0.06, 1.8), (-3.6 + 0.6 * i, 2.6, 0.9), yellow)
             for i in range(13)]
    fence += [_box(f'rail{i}', (7.2, 0.04, 0.04), (0, 2.6, z), yellow)
              for i, z in enumerate((0.4, 1.1, 1.8))]
    models.append(_model('safety_fence', (0, 0, 0), fence))

    return f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="biw_cell">
  <physics name="default" type="ignored"><max_step_size>0.004</max_step_size>
    <real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.3 -0.9</direction></light>
  <model name="floor"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry>
      <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material></visual>
  </link></model>
  {''.join(models)}
</world></sdf>
"""
