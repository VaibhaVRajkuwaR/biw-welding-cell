"""Cell PLC: load -> weld -> unload. MoveIt plans and runs every motion."""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from . import layout
from .models import joint_names

GRIP_HEIGHT = layout.PANEL_THICKNESS + 0.01   # TCP height above the part origin
HIDDEN = (0.0, 0.0, -1.0)


def make_pose(xyz, yaw=0.0, tool_down=False):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
    if tool_down:     # 90 degrees about Y: tool X axis points at the floor
        pose.orientation.y = pose.orientation.w = math.sqrt(0.5)
    else:
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def add(a, b):
    return tuple(i + j for i, j in zip(a, b))


class CellController(Node):
    def __init__(self):
        super().__init__('cell_controller')
        self.cycles = self.declare_parameter('cycles', 1).value
        self.joints = {}
        self.create_subscription(
            JointState, '/joint_states',
            lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.pose_client = self.create_client(SetEntityPose, '/world/biw_cell/set_pose')
        self.executor_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.status_pub = self.create_publisher(String, '/cell/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/cell/markers', 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)

        self.part = layout.INPUT_STAND
        self.carrying = False
        self.welds = []          # weld spots done, as (x, y) on the part
        self.on_part = []        # Gazebo models that travel with the part
        self.pending = {}
        self.times = []

    # ---------- small helpers ----------
    def status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _spin(self, done):
        """Wait for done(), keeping the carried part and RViz markers up to date."""
        last = 0.0
        while rclpy.ok() and not done():
            rclpy.spin_once(self, timeout_sec=0.01)
            if time.monotonic() - last > 0.05:
                last = time.monotonic()
                if self.carrying:
                    self._follow_gripper()
                self._publish_markers()
        if not rclpy.ok():
            raise KeyboardInterrupt

    def wait(self, seconds):
        end = self.now() + seconds
        self._spin(lambda: self.now() >= end)

    def _call(self, client, request):
        future = client.call_async(request)
        self._spin(future.done)
        return future.result()

    # ---------- part handling (Gazebo and RViz) ----------
    def _set_pose(self, name, xyz):
        request = SetEntityPose.Request()
        request.entity.name = name
        request.entity.type = request.entity.MODEL
        request.pose = make_pose(xyz)
        return self.pose_client.call_async(request)

    def _place_model(self, name, xyz):
        for _ in range(3):           # retry if a reply is lost
            future = self._set_pose(name, xyz)
            end = time.monotonic() + 2.0
            self._spin(lambda: future.done() or time.monotonic() > end)
            if future.done():
                return
        self.get_logger().warning(f'No reply while moving {name}')

    def _follow_gripper(self):
        if not self.tf.can_transform('world', 'handler_tcp', rclpy.time.Time()):
            return
        t = self.tf.lookup_transform('world', 'handler_tcp', rclpy.time.Time()).transform
        self.part = (t.translation.x, t.translation.y, t.translation.z - GRIP_HEIGHT)
        for name in ['side_body'] + self.on_part:
            if name not in self.pending or self.pending[name].done():
                self.pending[name] = self._set_pose(name, self.part)

    def _publish_markers(self):
        markers = MarkerArray()

        def cube(i, xyz, size, color, yaw=0.0):
            m = Marker(id=i, type=Marker.CUBE, action=Marker.ADD, pose=make_pose(xyz, yaw))
            m.header.frame_id = 'world'
            m.scale.x, m.scale.y, m.scale.z = size
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.0
            markers.markers.append(m)

        t = layout.PANEL_THICKNESS
        for i, ((x1, y1), (x2, y2), width) in enumerate(layout.PANEL_PARTS.values()):
            cube(i, add(self.part, ((x1 + x2) / 2, (y1 + y2) / 2, t / 2)),
                 (math.hypot(x2 - x1, y2 - y1), width, t - 0.001 * i),
                 (0.55, 0.65, 0.75), math.atan2(y2 - y1, x2 - x1))
        for i, (x, y) in enumerate(layout.WELD_SPOTS):
            xyz = add(self.part, (x, y, t + 0.005)) if (x, y) in self.welds else HIDDEN
            cube(100 + i, xyz, (0.035, 0.035, 0.012), (1.0, 0.35, 0.0))
        self.marker_pub.publish(markers)

    def add_obstacles(self):
        """Give MoveIt the stand posts and fence so it can check for collisions."""
        scene = PlanningScene(is_diff=True)

        def box(name, xyz, size):
            obj = CollisionObject(id=name, operation=CollisionObject.ADD)
            obj.header.frame_id = 'world'
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                             dimensions=[float(v) for v in size])]
            obj.primitive_poses = [make_pose(xyz)]
            scene.world.collision_objects.append(obj)

        stations = {'input': layout.INPUT_STAND, 'fixture': layout.FIXTURE,
                    'output': layout.OUTPUT_STAND}
        for name, (x, y, z) in stations.items():
            for i, (dx, dy) in enumerate([(-.45, -.38), (.45, -.38), (-.45, .38), (.45, .38)]):
                box(f'{name}_post{i}', (x + dx, y + dy, z / 2), (0.1, 0.1, z))
        box('fence', (0, 2.6, 0.9), (7.2, 0.06, 1.8))
        self._call(self.scene_client, ApplyPlanningScene.Request(scene=scene))

    # ---------- motion with MoveIt ----------
    def _inverse_kinematics(self, robot, xyz):
        """Ask MoveIt for joint angles. The seed keeps the arm posture consistent."""
        bx, by, byaw = layout.ROBOTS[robot]['base']
        heading = math.atan2(xyz[1] - by, xyz[0] - bx) - byaw
        seed = dict(self.joints)
        seed.update(zip(joint_names(robot), layout.HOME))
        seed[f'{robot}_joint1'] = math.atan2(math.sin(heading), math.cos(heading))

        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = f'{robot}_arm'
        ik.ik_link_name = f'{robot}_tcp'
        ik.avoid_collisions = True
        ik.robot_state.joint_state.name = list(seed)
        ik.robot_state.joint_state.position = list(seed.values())
        ik.pose_stamped.header.frame_id = 'world'
        ik.pose_stamped.pose = make_pose(xyz, tool_down=True)
        ik.timeout.sec = 1
        response = self._call(self.ik_client, request)
        if response.error_code.val != 1:
            raise RuntimeError(f'No IK solution for {robot} at {xyz}')
        solution = response.solution.joint_state
        angles = dict(zip(solution.name, solution.position))
        return [angles[j] for j in joint_names(robot)]

    def move(self, robot, target, planner='PTP', speed=layout.SPEED):
        """target is a TCP position (x, y, z) or a list of 6 joint angles."""
        angles = self._inverse_kinematics(robot, target) if len(target) == 3 else target
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.pipeline_id = 'pilz_industrial_motion_planner'
        plan.planner_id = planner                 # PTP or LIN
        plan.group_name = f'{robot}_arm'
        plan.start_state.is_diff = True           # start from where the robot is
        plan.max_velocity_scaling_factor = speed
        plan.max_acceleration_scaling_factor = 0.5
        plan.allowed_planning_time = 5.0
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(a), tolerance_above=0.001,
                            tolerance_below=0.001, weight=1.0)
            for n, a in zip(joint_names(robot), angles)])]
        result = self._call(self.plan_client, request).motion_plan_response
        if result.error_code.val != 1:
            raise RuntimeError(f'{robot} {planner} planning failed: {result.error_code.val}')

        sent = self.executor_client.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=result.trajectory))
        self._spin(sent.done)
        finished = sent.result().get_result_async()
        self._spin(finished.done)
        code = finished.result().result.error_code.val
        if code != 1:
            raise RuntimeError(f'{robot} execution failed: {code}')
        self.wait(0.15)                           # let the robot settle

    # ---------- process steps ----------
    def transfer(self, source, destination):
        pick, place = add(source, (0, 0, GRIP_HEIGHT)), add(destination, (0, 0, GRIP_HEIGHT))
        above_pick = (pick[0], pick[1], layout.LIFT_Z)
        above_place = (place[0], place[1], layout.LIFT_Z)

        self.move('handler', above_pick)
        self.move('handler', pick, 'LIN', 0.3)
        self.carrying = True
        self.status('Gripper closed')
        self.move('handler', above_pick, 'LIN', 0.4)
        self.move('handler', above_place, 'LIN', 0.5)
        self.move('handler', place, 'LIN', 0.2)
        self.carrying = False
        self.wait(0.2)
        self.part = destination                   # locating pins seat the part
        for name in ['side_body'] + self.on_part:
            self._place_model(name, destination)
        self.status('Gripper opened')
        self.move('handler', above_place, 'LIN', 0.4)
        self.move('handler', layout.HOME)

    def weld_all(self):
        top = layout.PANEL_THICKNESS
        for i, (x, y) in enumerate(layout.WELD_SPOTS):
            spot = add(layout.FIXTURE, (x, y, top))
            above = add(spot, (0, 0, layout.APPROACH))
            self.move('welder', above)
            self.move('welder', spot, 'LIN', 0.2)
            self.wait(layout.WELD_TIME)
            self.welds.append((x, y))
            self._place_model(f'spot{i}', add(layout.FIXTURE, (x, y, top)))
            self.status(f'Weld {i + 1}/{len(layout.WELD_SPOTS)} done')
            self.move('welder', above, 'LIN', 0.3)
        self.move('welder', layout.HOME)

        # Swap the separate marks for one model, so only 2 models travel together
        self.on_part = ['weld_seam']
        self._place_model('weld_seam', layout.FIXTURE)
        for i in range(len(layout.WELD_SPOTS)):
            self._place_model(f'spot{i}', HIDDEN)

    def reset_part(self):
        self._place_model('weld_seam', HIDDEN)
        self.welds, self.on_part, self.part = [], [], layout.INPUT_STAND
        self._place_model('side_body', self.part)

    def run(self):
        self.status('Waiting for Gazebo and MoveIt...')
        clients = [self.ik_client, self.plan_client, self.scene_client, self.pose_client]
        self._spin(lambda: all(c.service_is_ready() for c in clients)
                   and self.executor_client.server_is_ready()
                   and len(self.joints) >= 12 and self.now() > 0)
        self.wait(3.0)
        self.add_obstacles()

        for cycle in range(1, self.cycles + 1):
            if cycle > 1:
                self.reset_part()
            row = {'cycle': cycle}
            start = self.now()
            for key, text, step in [
                    ('load_s', 'LOADING',
                     lambda: self.transfer(layout.INPUT_STAND, layout.FIXTURE)),
                    ('weld_s', 'WELDING', self.weld_all),
                    ('unload_s', 'UNLOADING',
                     lambda: self.transfer(layout.FIXTURE, layout.OUTPUT_STAND))]:
                self.status(f'Cycle {cycle}: {text}')
                began = self.now()
                step()
                row[key] = round(self.now() - began, 1)
            row['total_s'] = round(self.now() - start, 1)
            self.times.append(row)
            self.status(f'Cycle complete: {row}')

        path = os.path.expanduser('~/biw_cycle_report.csv')
        with open(path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=self.times[0].keys())
            writer.writeheader()
            writer.writerows(self.times)
        self.status(f'Report saved to {path}')
        self._spin(lambda: False)                 # keep showing the part in RViz


def main():
    rclpy.init()
    node = CellController()
    try:
        node.run()
        rclpy.try_shutdown()
    except KeyboardInterrupt:          # Ctrl+C: just exit quietly
        pass