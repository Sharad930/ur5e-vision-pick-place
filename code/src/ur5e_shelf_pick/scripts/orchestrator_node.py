#!/usr/bin/env python3
import time, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Pose
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit.planning import MoveItPy
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from perception_node import PerceptionNode

class PickPlaceOrchestrator(Node):
    def __init__(self, perception_node):
        super().__init__('pick_place_orchestrator')
        self.perception = perception_node
        self.ur5e = MoveItPy(node_name='moveit_py')
        self.arm = self.ur5e.get_planning_component('ur_manipulator')
        self.gripper_client = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.create_subscription(String, '/order', self.order_cb, 10)
        self.get_logger().info('Orchestrator ready. Publish item names to /order.')

    def set_gripper(self, position: float):
        self.gripper_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['left_finger_joint', 'right_finger_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [position, position]
        pt.time_from_start.sec = 1
        goal.trajectory.points.append(pt)
        self.gripper_client.send_goal_async(goal)
        time.sleep(1.2)

    def move_to_pose(self, x, y, z):
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        pose.pose.orientation.x, pose.pose.orientation.y = 0.0, 0.7071
        pose.pose.orientation.z, pose.pose.orientation.w = 0.0, 0.7071
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(pose_stamped_msg=pose, pose_link='tool0')
        plan = self.arm.plan()
        if plan:
            self.ur5e.execute(plan.trajectory, controllers=[])
            return True
        self.get_logger().error(f'Planning failed for ({x:.2f}, {y:.2f}, {z:.2f})')
        return False

    def order_cb(self, msg: String):
        items = [i.strip() for i in msg.data.split(',') if i.strip()]
        for item in items:
            pose = self.perception.locate_item(item)
            if pose is None:
                self.get_logger().warn(f'Item "{item}" not found on shelf.')
                continue
            tx, ty, tz = pose.pose.position.x, pose.pose.position.y, pose.pose.position.z
            self.set_gripper(0.0)
            if not self.move_to_pose(tx - 0.15, ty, tz): continue
            if not self.move_to_pose(tx - 0.09, ty, tz): continue
            self.set_gripper(0.022)
            self.move_to_pose(tx - 0.15, ty, tz + 0.08)
            self.move_to_pose(0.0, 0.55, 0.45)
            self.set_gripper(0.0)
            self.get_logger().info(f'Completed pick-and-place for {item}.')

def add_shelf_collision(orchestrator):
    with orchestrator.ur5e.get_planning_scene_monitor().read_write() as scene:
        shelf = CollisionObject()
        shelf.header.frame_id = 'world'
        shelf.id = 'retail_shelf'
        shelf.operation = CollisionObject.ADD
        for z_height in [0.40, 0.75]:
            box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.35, 0.80, 0.02])
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = 0.75, 0.0, z_height
            pose.orientation.w = 1.0
            shelf.primitives.append(box)
            shelf.primitive_poses.append(pose)
        scene.apply_collision_object(shelf)

def main():
    rclpy.init()
    perception = PerceptionNode()
    orchestrator = PickPlaceOrchestrator(perception)
    add_shelf_collision(orchestrator)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(perception)
    executor.add_node(orchestrator)
    try:
        executor.spin()
    finally:
        orchestrator.destroy_node()
        perception.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
