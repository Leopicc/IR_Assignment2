#!/usr/bin/env python3

# 1. Ask the Vision Node for the cubes positions (service)
# 2. Orchestrate the swapby calling 3 times the action MoveAndGrasp
# 3. Bring back the arm in home position (service Trigger)

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Point
from std_srvs.srv import Trigger

from group11_assignment_2.srv import GetCubePositions
from group11_assignment_2.action import MoveAndGrasp


class BrainNode(Node):
    def __init__(self):
        super().__init__('brain_node')

        # Vision service client
        self.vision_client = self.create_client(
            GetCubePositions, 'get_cube_positions'
        )

        # Pick_and_place action client
        self.manipulator_client = ActionClient(
            self, MoveAndGrasp, 'move_and_grasp'
        )

        # Go_home service client
        self.home_client = self.create_client(Trigger, 'go_home')

        # Posizione temporanea di appoggio per lo swap
        self.pos_temp = Point(x=0.50, y=0.10, z=0.39)

    # --------------------------------
    #  Waiting for nodes
    # --------------------------------
    def wait_for_dependencies(self):
        self.get_logger().info('Waiting for Vision Node...')
        while not self.vision_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('  ...Vision Node not available yet')

        self.get_logger().info('Wait for Manipulator Node...')
        while not self.manipulator_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('  ...Manipulator Node not available yet')

        self.get_logger().info('waitng for go_home service...')
        while not self.home_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('  ...go_home not available yet')

        self.get_logger().info('All nodes are online!')

    # --------------------------------
    #  Main sequence
    # --------------------------------
    def run_task(self):
        # 1. Get cubes positions from Vision Node
        positions = self.get_cube_positions()
        if positions is None:
            self.get_logger().error('Cubes detection failed. Terminating...')
            return

        pos_red, pos_blue = positions
        pos_red = Point(x=pos_red.pose.position.x, y=pos_red.pose.position.y, z=pos_red.pose.position.z)
        pos_blue = Point(x=pos_blue.pose.position.x, y=pos_blue.pose.position.y, z=pos_blue.pose.position.z)
        self.get_logger().info('Cubes detected. starting swap...')

        # 2. Esegui lo swap
        self.execute_swap(pos_red, pos_blue)

    # --------------------------------
    # Call vision service. Return (pos_red, pos_blue) or None
    # --------------------------------
    def get_cube_positions(self):
        req = GetCubePositions.Request()
        future = self.vision_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()
        if response is None or not response.success:
            return None

        return response.cube_red, response.cube_blue

    # --------------------------------
    #  Swap logic                                                 
    # --------------------------------
    def execute_swap(self, pos_red, pos_blue):
        self.get_logger().info('Beginning swap sequence')

        # Movement 1: blue -> temp
        if not self.move_and_grasp(pos_blue, self.pos_temp):
            self.get_logger().error('Failed movement blue -> temp')
            return

        # Movement 2: red -> old blue pose
        if not self.move_and_grasp(pos_red, pos_blue):
            self.get_logger().error('Failed movement red -> old blue')
            return

        # Movement 3: bleu temp -> old red pose
        if not self.move_and_grasp(self.pos_temp, pos_red):
            self.get_logger().error('Failed movement blue -> old red')
            return

        self.get_logger().info('Swap completed')

        import time
        time.sleep(0.5)
        
        # Return home
        self.go_home()

    # ------------------------------------
    #  Call to action MoveAndGrasp 
    # ------------------------------------
    def move_and_grasp(self, pos_iniziale, pos_finale) -> bool:
        goal = MoveAndGrasp.Goal()
        goal.pos_iniziale = pos_iniziale
        goal.pos_finale = pos_finale

        self.get_logger().info(
            f'Invio goal: ({pos_iniziale.x:.2f}, {pos_iniziale.y:.2f}, '
            f'{pos_iniziale.z:.2f}) -> ({pos_finale.x:.2f}, '
            f'{pos_finale.y:.2f}, {pos_finale.z:.2f})'
        )

        # Send goal and wait for acceptance
        send_goal_future = self.manipulator_client.send_goal_async(
            goal, feedback_callback=self.feedback_callback
        )
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal refected by Manipulator Node')
            return False

        # Wait execution result
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        if result.success:
            self.get_logger().info('Movement executed with success')
        else:
            self.get_logger().error(f'Movement failed: {result.message}')

        return result.success

    def feedback_callback(self, feedback_msg):
        """Stampa lo step corrente comunicato dall'action server."""
        step = feedback_msg.feedback.current_step
        self.get_logger().info(f'  [feedback] {step}')

    # ------------------------------------
    # Return to initial configuration
    # ------------------------------------
    def go_home(self):
        # Ask Manipulator Node dto return in initial pose
        self.get_logger().info('Return home...')
        req = Trigger.Request()
        future = self.home_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()
        if response is not None and response.success:
            self.get_logger().info('Arm in home position.')
        else:
            self.get_logger().error('Return home failed.')


def main(args=None):
    rclpy.init(args=args)
    node = BrainNode()

    # Wait all dependent node to be ready
    node.wait_for_dependencies()

    # Execute task
    node.run_task()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
