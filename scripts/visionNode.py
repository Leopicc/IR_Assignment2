#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from group11_assignment_2.srv import GetCubePositions
from geometry_msgs.msg import PoseStamped
import tf2_ros
import time
from rclpy.executors import MultiThreadedExecutor

class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')
        
        # Declare parameters (default values if not passed by launch file)
        self.declare_parameter('cube_height', 0.1)
        self.declare_parameter('tag_size', 0.05)
        
        # Read the parameters (height and tag size of cubes)
        self.cube_height = self.get_parameter('cube_height').get_parameter_value().double_value
        self.tag_size = self.get_parameter('tag_size').get_parameter_value().double_value
        
        self.get_logger().info(f'Parameters loades -> Cube height: {self.cube_height}m, Tag size: {self.tag_size}m')

        # Service Server
        self.srv = self.create_service(GetCubePositions, 'get_cube_positions', self.get_cube_positions_callback)
        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # ------------------------------------
    # Service callback, get the cubes poses
    # ------------------------------------
    def get_cube_positions_callback(self, request, response):
        self.get_logger().info('Request received from Brain Node! Start looking for TF...')
    
        max_attempts = 30  # Try for max 10 seconds
        attempt = 0
        
        while rclpy.ok() and attempt < max_attempts:
            try:
                # Try to take red cube transform
                tf_red = self.tf_buffer.lookup_transform('base_link', 'tag36h11:1', rclpy.time.Time())
                self.get_logger().info('Red found')
                
                # Try to take blue cube transform
                tf_blue = self.tf_buffer.lookup_transform('base_link', 'tag36h11:10', rclpy.time.Time())
                self.get_logger().info('Blue found')
                
                # If you are here, both cubes have been detected!
                response.cube_red = self.transform_to_pose_stamped(tf_red)
                response.cube_red.pose.position.z -= (self.cube_height / 2.0)
                response.cube_red.pose.position.x += 0.065/2
                #response.cube_red.pose.position.y += 0.01 
                
                response.cube_blue = self.transform_to_pose_stamped(tf_blue)
                response.cube_blue.pose.position.z -= (self.cube_height / 2.0)
                response.cube_blue.pose.position.x += 0.065/2
                #response.cube_blue.pose.position.y += 0.005
                
                response.success = True
                self.get_logger().info('Both cubes found!')
                return response   # Respond to Brain and quit Service
                
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                # If the trasnforms are not ready \et, we wait a bit
                attempt += 1
                self.get_logger().warn(f'TF not ready (Attemp {attempt}/{max_attempts}). wait 1 second...')
                time.sleep(1.0)

        # Max time expired
        self.get_logger().error('Maximum time expired. Impossible to find the cubes.')
        response.success = False
        return response

    # ------------------------------------
    # HELPER Get the pose from the transform 
    # ------------------------------------
    def transform_to_pose_stamped(self, transform):
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
