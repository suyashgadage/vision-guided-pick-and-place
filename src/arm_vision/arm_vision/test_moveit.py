#!/usr/bin/env python3                                                                                                                                                                 
"""                                                                                                                                                                                    
test_moveit.py — Basic MoveIt motion test for the EC66 arm.                                                                                                                            
Sends the arm to a couple of joint configurations to verify                                                                                                                            
programmatic control works.                                                                                                                                                            
"""                                                                                                                                                                                    
                                                                                                                                                                                        
import rclpy                                                                                                                                                                           
from rclpy.node import Node                                                                                                                                                            
from pymoveit2 import MoveIt2                                                                                                                                                          
                                                                                                                                                                                        
def main():                                                                                                                                                                            
    rclpy.init()                                                                                                                                                                       
                                                                                                                                                                                        
    # Create a ROS 2 node                                                                                                                                                              
    node = Node("test_moveit")                                                                                                                                                         
                                                                                                                                                                                        
    # Create MoveIt2 interface for the "arm" planning group                                                                                                                            
    # You need to provide: joint names and the base/end-effector link names                                                                                                            
    moveit2 = MoveIt2(                                                                                                                                                                 
        node=node,                                                                                                                                                                     
        joint_names=[                                                                                                                                                                  
            "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"                                                                                                                 
        ],                                                                                                                                                                             
        base_link_name="base_link",                                                                                                                                                    
        end_effector_name="link6",                                                                                                                                                     
    )                                                                                                                                                                                  
                                                                                                                                                                                        
    # Use sim time (important when running with Gazebo)                                                                                                                                
    #node.declare_parameter("use_sim_time", True)                                                                                                                                       
                                                                                                                                                                                        
    # --- Move to the "home" joint configuration from the SRDF ---                                                                                                                     
    node.get_logger().info("Moving to home position...")                                                                                                                               
    moveit2.move_to_configuration(                                                                                                                                                     
        [-0.6596, -1.0409, 0.0, 0.0, 0.0, 0.0]                                                                                                                                         
    )                                                                                                                                                                                  
    moveit2.wait_until_executed()                                                                                                                                                      
    node.get_logger().info("Reached home position!")                                                                                                                                   
                                                                                                                                                                                        
    # --- Move to a custom position (try your own values!) ---                                                                                                                         
    node.get_logger().info("Moving to custom position...")                                                                                                                             
    moveit2.move_to_configuration(                                                                                                                                                     
        [0.0, -1.5, 1.0, -0.5, 0.0, 0.0]                                                                                                                                               
    )                                                                                                                                                                                  
    moveit2.wait_until_executed()                                                                                                                                                      
    node.get_logger().info("Reached custom position!")                                                                                                                                 
                                                                                                                                                                                        
    node.get_logger().info("Test complete!")                                                                                                                                           
    rclpy.shutdown()                                                                                                                                                                   
                                                                                                                                                                                        
if __name__ == "__main__":                                                                                                                                                             
    main()                                                                                                                                                                             
                