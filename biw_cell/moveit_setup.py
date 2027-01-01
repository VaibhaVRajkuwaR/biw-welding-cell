"""Controller and MoveIt settings."""
from . import layout
from .models import joint_names


def controllers_yaml():
    text = """controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
"""
    for robot in layout.ROBOTS:
        text += f"""    {robot}_controller:
      type: joint_trajectory_controller/JointTrajectoryController
"""
    text += """gz_ros_control:
  ros__parameters:
    position_proportional_gain: 0.5
"""
    for robot in layout.ROBOTS:
        joints = ''.join(f'      - {j}\n' for j in joint_names(robot))
        text += f"""{robot}_controller:
  ros__parameters:
    joints:
{joints}    command_interfaces: [position]
    state_interfaces: [position, velocity]
"""
    return text


def srdf():
    """Planning groups, and link pairs that never need a collision check."""
    xml = '<?xml version="1.0"?><robot name="biw_cell">'
    for robot in layout.ROBOTS:
        xml += (f'<group name="{robot}_arm">'
                f'<chain base_link="{robot}_link0" tip_link="{robot}_tcp"/></group>')
        xml += f'<group_state name="{robot}_home" group="{robot}_arm">'
        for name, value in zip(joint_names(robot), layout.HOME):
            xml += f'<joint name="{name}" value="{value}"/>'
        xml += '</group_state>'
        for i in range(7):
            for j in range(i + 1, min(i + 3, 7)):
                xml += (f'<disable_collisions link1="{robot}_link{i}" '
                        f'link2="{robot}_link{j}" reason="Adjacent"/>')
    return xml + '</robot>'


def moveit_parameters(urdf):
    groups = [f'{r}_arm' for r in layout.ROBOTS]
    joints = [j for r in layout.ROBOTS for j in joint_names(r)]
    controllers = {'controller_names': [f'{r}_controller' for r in layout.ROBOTS]}
    for robot in layout.ROBOTS:
        controllers[f'{robot}_controller'] = {
            'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
            'default': True, 'joints': joint_names(robot)}

    return {
        'use_sim_time': True,
        'robot_description': urdf,
        'robot_description_semantic': srdf(),
        'robot_description_kinematics': {g: {
            'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_timeout': 0.2} for g in groups},
        'robot_description_planning': {
            'joint_limits': {j: {
                'has_velocity_limits': True, 'max_velocity': 2.0,
                'has_acceleration_limits': True, 'max_acceleration': 3.0} for j in joints},
            'cartesian_limits': {
                'max_trans_vel': 1.0, 'max_trans_acc': 2.0,
                'max_trans_dec': -2.0, 'max_rot_vel': 1.57}},
        'planning_pipelines': ['pilz_industrial_motion_planner'],
        'default_planning_pipeline': 'pilz_industrial_motion_planner',
        'pilz_industrial_motion_planner': {
            'planning_plugins': ['pilz_industrial_motion_planner/CommandPlanner'],
            'default_planner_config': 'PTP'},
        'moveit_controller_manager':
            'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': controllers,
        'publish_robot_description_semantic': True,
    }
