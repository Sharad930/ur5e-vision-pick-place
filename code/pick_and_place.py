import sys
#!/usr/bin/env python3
import json
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String, Float64, Empty
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
    CollisionObject,
    PlanningScene,
    PlanningSceneComponents,
    AllowedCollisionEntry,
)
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene, GetCartesianPath
from shape_msgs.msg import SolidPrimitive

# +X facing into shelf (fingers open left/right along Y)
ORI_SHELF = (0.0, 0.7071068, 0.0, 0.7071068)
# +Y facing drop table (fingers open left/right along X, object stays upright)
ORI_TABLE = (-0.5, 0.5, 0.5, 0.5)


class ShelfPickAndPlace(Node):
    def __init__(self):
        super().__init__('shelf_pick_and_place')
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.exec_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.cart_cli = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.col_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.sub = self.create_subscription(String, '/detected_objects', self.det_cb, 10)

        self.all_detections = {}
        self.pending_orders = []
        self.placed_count = 0

        # Native ROS 2 publishers for gripper fingers and DetachableJoint triggers
        self.left_finger_pub = self.create_publisher(Float64, '/gripper/left_cmd', 10)
        self.right_finger_pub = self.create_publisher(Float64, '/gripper/right_cmd', 10)
        self.attach_pubs = {
            obj: self.create_publisher(Empty, f'/gripper/attach_{obj}', 10)
            for obj in ('red_box', 'blue_can', 'green_can')
        }
        self.detach_pubs = {
            obj: self.create_publisher(Empty, f'/gripper/detach_{obj}', 10)
            for obj in ('red_box', 'blue_can', 'green_can')
        }

        # /order interface: accepts comma-separated names or JSON list, e.g. "blue_can, red_box"
        self.create_subscription(String, '/order', self.order_cb, 10)
        self.gripper_pos = 0.024
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.js_timer = self.create_timer(0.1, self._pub_gripper_js)
        self.get_logger().info('Waiting for MoveIt 2 (/move_action) and /detected_objects...')

    def _spin_future(self, future, timeout_sec=90.0):
        deadline = time.time() + timeout_sec
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() > deadline:
                return False
        return future.done()

    def _sleep_spin(self, duration):
        deadline = time.time() + duration
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _pub_gripper_js(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_finger_joint', 'right_finger_joint']
        msg.position = [float(self.gripper_pos), float(self.gripper_pos)]
        self.js_pub.publish(msg)

    def _gz_pub_burst(self, topic_msg_pairs, bursts=2):
        for _ in range(bursts):
            procs = [
                subprocess.Popen(
                    ['gz', 'topic', '-t', t, '-m', m, '-p', p],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                for t, m, p in topic_msg_pairs
            ]
            for proc in procs:
                proc.wait()
            self._sleep_spin(0.05)

    def _cmd_fingers(self, pos):
        self.finger_pos = float(pos)
        msg = Float64()
        msg.data = self.finger_pos
        for _ in range(3):
            self.left_finger_pub.publish(msg)
            self.right_finger_pub.publish(msg)
            self._pub_gripper_js()
            rclpy.spin_once(self, timeout_sec=0.05)

    def open_gripper(self):
        self._cmd_fingers(0.05)

    def close_gripper(self):
        self._cmd_fingers(0.0)

    def attach_object(self, name):
        pub = self.attach_pubs.get(name)
        if pub is not None:
            for _ in range(3):
                pub.publish(Empty())
                rclpy.spin_once(self, timeout_sec=0.05)

    def detach_object(self, name):
        pub = self.detach_pubs.get(name)
        if pub is not None:
            for _ in range(3):
                pub.publish(Empty())
                rclpy.spin_once(self, timeout_sec=0.05)

    def order_cb(self, msg):
        raw = msg.data.strip()
        if not raw:
            return
        try:
            parsed = json.loads(raw)
            items = [str(x).strip() for x in parsed if str(x).strip()] if isinstance(parsed, list) else [raw]
        except Exception:
            items = [x.strip() for x in raw.split(',') if x.strip()]
        if items:
            self.pending_orders.append(items)
            self.get_logger().info(f'Received /order: {items}')

    def reset_shelf_objects(self):
        shelf_poses = {
            'blue_can': (0.68, 0.15, 0.45),
            'green_can': (0.68, 0.00, 0.80),
            'red_box': (0.68, -0.15, 0.45),
        }
        self._gz_pub_burst(
            [(f'/gripper/detach_{obj}', 'gz.msgs.Empty', 'unused: true') for obj in shelf_poses],
            bursts=3
        )
        procs = []
        for obj, (x, y, z) in shelf_poses.items():
            req = f'name: "{obj}", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: 0, y: 0, z: 0, w: 1}}'
            procs.append(subprocess.Popen(
                ['gz', 'service', '-s', '/world/retail_shelf_world/set_pose',
                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '1500', '--req', req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ))
        for proc in procs:
            proc.wait()
        self._sleep_spin(1.2)

    def det_cb(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.all_detections.update(data)
        except Exception:
            pass

    def _make_box(self, dims, pos):
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(d) for d in dims]
        pose = Pose()
        pose.position.x = float(pos[0])
        pose.position.y = float(pos[1])
        pose.position.z = float(pos[2])
        pose.orientation.w = 1.0
        return prim, pose

    def add_world_collisions(self, include_shelf=True):
        table = CollisionObject()
        table.header.frame_id = 'world'
        table.id = 'drop_table'
        table.operation = CollisionObject.ADD
        p, pose = self._make_box([0.52, 0.42, 0.37], [0.0, 0.55, 0.185])
        table.primitives.append(p)
        table.primitive_poses.append(pose)

        shelf = CollisionObject()
        shelf.header.frame_id = 'world'
        shelf.id = 'retail_shelf'
        if include_shelf:
            shelf.operation = CollisionObject.ADD
            shelf_parts = [
                ([0.34, 0.80, 0.02], [0.755, 0.0, 0.40]),
                ([0.34, 0.80, 0.02], [0.755, 0.0, 0.75]),
                ([0.03, 0.03, 0.80], [0.91, 0.38, 0.40]),
                ([0.03, 0.03, 0.80], [0.59, 0.38, 0.40]),
                ([0.03, 0.03, 0.80], [0.91, -0.38, 0.40]),
                ([0.03, 0.03, 0.80], [0.59, -0.38, 0.40]),
            ]
            for dims, pos in shelf_parts:
                p, pose = self._make_box(dims, pos)
                shelf.primitives.append(p)
                shelf.primitive_poses.append(pose)
        else:
            shelf.operation = CollisionObject.REMOVE

        for _ in range(4):
            self.col_pub.publish(table)
            self.col_pub.publish(shelf)
            self._sleep_spin(0.08)

    def recover_from_collision(self):
        self.get_logger().warn('Recovering from -10 collision state...')
        self.add_world_collisions(include_shelf=False)
        self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc='recovery home', allow_recover=False)
        self.add_world_collisions(include_shelf=True)

    def allow_gripper_collisions(self):
        get_cli = self.create_client(GetPlanningScene, '/get_planning_scene')
        apply_cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not get_cli.wait_for_service(timeout_sec=5.0) or not apply_cli.wait_for_service(timeout_sec=5.0):
            return

        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        future = get_cli.call_async(req)
        if not self._spin_future(future, timeout_sec=5.0):
            return
        acm = future.result().scene.allowed_collision_matrix

        gripper_links = ['gripper_base_link', 'left_finger_link', 'right_finger_link']
        new_links = [l for l in gripper_links if l not in acm.entry_names]
        if new_links:
            acm.entry_names.extend(new_links)
            for row in acm.entry_values:
                row.enabled.extend([True] * len(new_links))
            total = len(acm.entry_names)
            for _ in new_links:
                entry = AllowedCollisionEntry()
                entry.enabled = [True] * total
                acm.entry_values.append(entry)
        for i, ni in enumerate(acm.entry_names):
            for j, nj in enumerate(acm.entry_names):
                if ni in gripper_links or nj in gripper_links:
                    acm.entry_values[i].enabled[j] = True

        ps = PlanningScene()
        ps.is_diff = True
        ps.allowed_collision_matrix = acm
        apply_req = ApplyPlanningScene.Request()
        apply_req.scene = ps
        apply_fut = apply_cli.call_async(apply_req)
        self._spin_future(apply_fut, timeout_sec=5.0)
        self.get_logger().info('Updated MoveIt ACM for gripper links')

    def move_to_pose(self, x, y, z, ori=ORI_SHELF, desc='', tol=0.25, allow_recover=True):
        self.get_logger().info(f'Planning [{desc}] -> ({x:.3f}, {y:.3f}, {z:.3f})')
        goal = MoveGroup.Goal()
        goal.request.group_name = 'ur_manipulator'
        goal.request.num_planning_attempts = 8
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.50
        goal.request.max_acceleration_scaling_factor = 0.50

        pos_c = PositionConstraint()
        pos_c.header.frame_id = 'world'
        pos_c.link_name = 'tool0'
        pos_c.weight = 1.0
        bv = BoundingVolume()
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.015]
        bv.primitives.append(sphere)
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        bv.primitive_poses.append(pose)
        pos_c.constraint_region = bv

        c = Constraints()
        c.position_constraints.append(pos_c)

        if ori is not None:
            ori_c = OrientationConstraint()
            ori_c.header.frame_id = 'world'
            ori_c.link_name = 'tool0'
            ori_c.orientation.x = float(ori[0])
            ori_c.orientation.y = float(ori[1])
            ori_c.orientation.z = float(ori[2])
            ori_c.orientation.w = float(ori[3])
            ori_c.absolute_x_axis_tolerance = tol
            ori_c.absolute_y_axis_tolerance = tol
            ori_c.absolute_z_axis_tolerance = tol
            ori_c.parameterization = OrientationConstraint.ROTATION_VECTOR
            ori_c.weight = 1.0
            c.orientation_constraints.append(ori_c)

        goal.request.goal_constraints.append(c)

        future = self.move_client.send_goal_async(goal)
        if not self._spin_future(future, timeout_sec=10.0):
            self.get_logger().warn(f'Timeout sending goal [{desc}]')
            return False
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().warn(f'Goal rejected for [{desc}]')
            return False

        res_future = handle.get_result_async()
        if not self._spin_future(res_future, timeout_sec=90.0):
            self.get_logger().warn(f'Timeout executing [{desc}] - canceling goal')
            cancel_fut = handle.cancel_goal_async()
            self._spin_future(cancel_fut, timeout_sec=5.0)
            return False
        err = res_future.result().result.error_code.val
        if err == 1:
            self.get_logger().info(f'Success [{desc}]')
            return True
        self.get_logger().warn(f'Failed [{desc}] (MoveIt error code: {err})')
        if err == -10 and allow_recover:
            self.recover_from_collision()
        return False

    def move_cartesian(self, x, y, z, ori=ORI_SHELF, desc=''):
        self.get_logger().info(f'Cartesian [{desc}] -> ({x:.3f}, {y:.3f}, {z:.3f})')
        if self.cart_cli.wait_for_service(timeout_sec=1.0) and self.exec_client.wait_for_server(timeout_sec=1.0):
            target = Pose()
            target.position.x = float(x)
            target.position.y = float(y)
            target.position.z = float(z)
            target.orientation.x = float(ori[0])
            target.orientation.y = float(ori[1])
            target.orientation.z = float(ori[2])
            target.orientation.w = float(ori[3])

            req = GetCartesianPath.Request()
            req.header.frame_id = 'world'
            req.group_name = 'ur_manipulator'
            req.link_name = 'tool0'
            req.waypoints = [target]
            req.max_step = 0.01
            req.jump_threshold = 0.0
            req.avoid_collisions = True

            fut = self.cart_cli.call_async(req)
            if self._spin_future(fut, timeout_sec=6.0):
                res = fut.result()
                if res and res.fraction >= 0.90 and len(res.solution.joint_trajectory.points) > 0:
                    exec_goal = ExecuteTrajectory.Goal()
                    exec_goal.trajectory = res.solution
                    gh_fut = self.exec_client.send_goal_async(exec_goal)
                    if self._spin_future(gh_fut, timeout_sec=8.0) and gh_fut.result().accepted:
                        gh = gh_fut.result()
                        ex_res_fut = gh.get_result_async()
                        if self._spin_future(ex_res_fut, timeout_sec=90.0):
                            if ex_res_fut.result().result.error_code.val == 1:
                                self.get_logger().info(f'Success Cartesian [{desc}]')
                                return True
                        else:
                            self.get_logger().warn(f'Timeout Cartesian [{desc}] - canceling')
                            self._spin_future(gh.cancel_goal_async(), timeout_sec=5.0)

        return self.move_to_pose(x, y, z, ori=ori, desc=f'{desc} (fallback)', tol=0.25)

    def _collect_detections(self, timeout=8.0, required_items=None, min_count=3):
        self.all_detections.clear()
        deadline = time.time() + timeout
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if required_items is not None:
                if all(item in self.all_detections for item in required_items):
                    break
            elif len(self.all_detections) >= min_count:
                break

    def _execute_pick_list(self, ordered_items):
        drop_spots = [
            (0.00, 0.44),
            (-0.13, 0.44),
            (0.13, 0.44),
        ]

        for name, pos in ordered_items:
            y = float(pos['y'])
            z = float(pos['z'])
            is_upper = z > 0.65
            grasp_x = 0.578 if is_upper else 0.585
            gz = 0.805 if is_upper else 0.455
            lift_dz = 0.015 if is_upper else 0.025
            dx, dy = drop_spots[self.placed_count % len(drop_spots)]

            self.open_gripper()
            if is_upper:
                self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc=f'{name} upper-shelf elbow reset')
            self.get_logger().info(f'=== Picking {name} at (x_tier={grasp_x:.3f}, y={y:.3f}, z_tier={gz:.3f}) ===')

            if not self.move_to_pose(0.44, y, gz, ori=ORI_SHELF, desc=f'{name} pre-grasp', tol=0.10):
                self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc='pre-grasp recovery home')
                if not self.move_to_pose(0.44, y, gz, ori=ORI_SHELF, desc=f'{name} pre-grasp (retry)', tol=0.30):
                    continue

            if not self.move_cartesian(grasp_x, y, gz, ori=ORI_SHELF, desc=f'{name} grasp'):
                if not self.move_cartesian(grasp_x - 0.008, y, gz, ori=ORI_SHELF, desc=f'{name} grasp (retry)'):
                    self.move_cartesian(0.44, y, gz, ori=ORI_SHELF, desc=f'{name} backout')
                    continue

            self.close_gripper()
            self.attach_object(name)
            self._cmd_fingers(-0.008)
            self.get_logger().info(f'Grasped and locked {name}')

            self.move_cartesian(grasp_x, y, gz + lift_dz, ori=ORI_SHELF, desc=f'{name} lift')
            if not self.move_cartesian(0.44, y, gz + lift_dz, ori=ORI_SHELF, desc=f'{name} retreat'):
                self.move_to_pose(0.40, y, gz + lift_dz, ori=ORI_SHELF, desc=f'{name} retreat (retry)', tol=0.35)

            placed = self.move_to_pose(dx, dy, 0.56, ori=ORI_TABLE, desc=f'{name} above table', tol=0.30)
            if not placed:
                self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc='recovery home')
                placed = self.move_to_pose(dx, dy, 0.56, ori=ORI_TABLE, desc=f'{name} above table (retry)', tol=0.40)

            if placed:
                lowered = self.move_cartesian(dx, dy, 0.450, ori=ORI_TABLE, desc=f'{name} lower to table')
                self.detach_object(name)
                self.open_gripper()
                self.placed_count += 1
                self.get_logger().info(f'Placed {name} at ({dx:.2f}, {dy + 0.115:.2f}, 0.39)')
                backout_z = 0.460 if lowered else 0.560
                self.move_cartesian(dx, 0.30, backout_z, ori=ORI_TABLE, desc=f'{name} backout table')
                self.move_cartesian(dx, 0.30, 0.62, ori=ORI_TABLE, desc=f'{name} clear table')
            else:
                self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc='safe release home')
                self.detach_object(name)
                self.open_gripper()

        self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc='final home')

    def run(self):
        self.move_client.wait_for_server()
        self.reset_shelf_objects()
        self.allow_gripper_collisions()

        self.add_world_collisions(include_shelf=False)
        self.open_gripper()
        self.move_to_pose(0.22, 0.32, 0.60, ori=None, desc='clear camera home', allow_recover=False)
        self.add_world_collisions(include_shelf=True)

        if '--all' in sys.argv:
            self._collect_detections(timeout=8.0, min_count=3)
            ordered_items = sorted(self.all_detections.items(), key=lambda kv: float(kv[1]['z']))
            self.get_logger().info(f'Locked onto {len(ordered_items)} objects: {[k for k, _ in ordered_items]}')
            self._execute_pick_list(ordered_items)
            self.get_logger().info('All items picked and placed!')
            return

        self.get_logger().info("Ready for /order! Example: ros2 topic pub --once /order std_msgs/msg/String \"data: red_box, blue_can, green_can\"")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if not self.pending_orders:
                continue

            requested = self.pending_orders.pop(0)
            self._collect_detections(timeout=8.0, required_items=requested)

            ordered_items = []
            for item_name in requested:
                if item_name in self.all_detections:
                    ordered_items.append((item_name, self.all_detections[item_name]))
                else:
                    self.get_logger().warn(f'Requested item "{item_name}" not detected on shelf; skipping.')

            if ordered_items:
                self._execute_pick_list(ordered_items)
                self.get_logger().info(f'Completed /order: {[k for k, _ in ordered_items]}')
            else:
                self.get_logger().warn('No requested items were found on the shelf.')


def main():
    rclpy.init()
    node = ShelfPickAndPlace()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
