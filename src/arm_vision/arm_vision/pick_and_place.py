#!/usr/bin/env python3                                                                                                                                                                 
"""                                                                                                                                                                                    
pick_and_place.py — Full vision-guided pick-and-place pipeline.                                                                                                                        
                                                                                                                                                                                        
Flow:                                                                                                                                                                                  
    1. Capture one frame from the overhead camera                                                                                                                                        
    2. Detect all colored cubes (pixel centroids)                                                                                                                                        
    3. Transform each centroid through H → world (x, y)                                                                                                                                  
    4. Build a target pose: (x, y, TABLE_Z + HOVER_HEIGHT, pointing down)                                                                                                                
    5. Command MoveIt to move the arm to each detected object in turn                                                                                                                    
                                                                                                                                                                                        
Run with Gazebo + MoveIt both running:                                                                                                                                                 
    python3 pick_and_place.py                                                                                                                                                            
"""                                                                                                                                                                                    
                                                                                                                                                                                        
import rclpy                                                                                                                                                                           
from rclpy.node import Node                                                                                                                                                            
from sensor_msgs.msg import Image                                                                                                                                                      
from cv_bridge import CvBridge                                                                                                                                                         
from geometry_msgs.msg import PoseStamped                                                                                                                                              
from pymoveit2 import MoveIt2                                                                                                                                                          
import cv2                                                                                                                                                                             
import numpy as np                                                                                                                                                                     
from detect import detect_objects   # reuse our detector                                                                                                                               
                                                                                                                                                                                        
# -------------------------------------------------------                                                                                                                              
# Configuration                                                                                                                                                                        
# -------------------------------------------------------                                                                                                                              
# base_link frame: table surface = z≈0.0, cube tops = z≈0.03
# We hover 8cm above cube top
TARGET_Z = 0.11   # in base_link frame
                                                                                                                                    
                                                                                                                                                                                        
# Fixed downward orientation (quaternion: pointing straight down = 180° around X)                                                                                                      
# In the EC66 frame, end-effector pointing down is:                                                                                                                                    
# Read from tf2_echo when arm was near red cube with Z-axis pointing down
ORIENTATION_XYZW = [-0.479, 0.878, -0.022, -0.022]  # xyzw
                                                                                                              
                                                                                                                                                                                        
H = np.load("H.npy")   # load our calibration matrix                                                                                                                                   
                                                                                                                                                                                        
                                                                                                                                                                                        
class PickAndPlaceNode(Node):                                                                                                                                                          
                                                                                                                                                                                        
    def __init__(self):                                                                                                                                                                
        super().__init__('pick_and_place_node')                                                                                                                                        
        self.bridge = CvBridge()                                                                                                                                                       
        self.latest_frame = None                                                                                                                                                       
        self.done = False                                                                                                                                                              
                                                                                                                                                                                        
        # Camera subscriber                                                                                                                                                            
        self.sub = self.create_subscription(                                                                                                                                           
            Image, '/overhead_cam/image_raw',                                                                                                                                          
            self.image_callback, 10                                                                                                                                                    
        )                                                                                                                                                                              
                                                                                                                                                                                        
        # MoveIt2 interface                                                                                                                                                            
        self.moveit2 = MoveIt2(                                                                                                                                                        
            node=self,                                                                                                                                                                 
            joint_names=["joint1","joint2","joint3","joint4","joint5","joint6"],                                                                                                       
            base_link_name="base_link",                                                                                                                                                
            end_effector_name="link6",                                                                                                                                                 
        )                                                                                                                                                                              
                                                                                                                                                                                        
        self.get_logger().info("Pick and place node ready. Waiting for camera...")                                                                                                     
                                                                                                                                                                                        
    def image_callback(self, msg):                                                                                                                                                     
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')                                                                                                    
                                                                                                                                                                                        
    def pixel_to_world(self, cx, cy):                                                                                                                                                  
        """Transform a pixel centroid to world (x, y) using H."""                                                                                                                      
        pixel = np.array([[[cx, cy]]], dtype=np.float32)                                                                                                                               
        world = cv2.perspectiveTransform(pixel, H)                                                                                                                                     
        return float(world[0][0][0]), float(world[0][0][1])                                                                                                                            
                                                                                                                                                                                        
    def move_to_object(self, world_x, world_y, color):                                                                                                                                 
        """Command the arm to hover above the detected object position."""                                                                                                             
        self.get_logger().info(                                                                                                                                                        
            f"Moving to {color} cube at world ({world_x:.3f}, {world_y:.3f})"                                                                                                          
        )                                                                                                                                                                              
                                                                                                                                                                                        
        # Build the target pose                                                                                                                                                        
        target_pose = PoseStamped()                                                                                                                                                    
        target_pose.header.frame_id = "base_link"                                                                                                                                      
        target_pose.pose.position.x = world_x                                                                                                                                          
        target_pose.pose.position.y = world_y                                                                                                                                          
        target_pose.pose.position.z = TARGET_Z                                                                                                                                         
                                                                                                                                                                                        
        # Pointing straight down orientation                                                                                                                                           
        target_pose.pose.orientation.x = ORIENTATION_XYZW[0]                                                                                                                           
        target_pose.pose.orientation.y = ORIENTATION_XYZW[1]                                                                                                                           
        target_pose.pose.orientation.z = ORIENTATION_XYZW[2]                                                                                                                           
        target_pose.pose.orientation.w = ORIENTATION_XYZW[3]                                                                                                                           
                                                                                                                                                                                        
        # Send to MoveIt                                                                                                                                                               
        self.moveit2.move_to_pose(                                                                                                                                                     
            position=[world_x, world_y, TARGET_Z],                                                                                                                                     
            quat_xyzw=ORIENTATION_XYZW,                                                                                                                                                
        )                                                                                                                                                                              
        self.moveit2.wait_until_executed()                                                                                                                                             
        self.get_logger().info(f"Reached {color} cube position!")                                                                                                                      
                                                                                                                                                                                        
    def run_pipeline(self):                                                                                                                                                            
        """Main pipeline: detect → transform → move."""                                                                                                                                
        # Wait for first frame                                                                                                                                                         
        while rclpy.ok() and self.latest_frame is None:                                                                                                                                
            rclpy.spin_once(self, timeout_sec=0.1)                                                                                                                                     
        self.get_logger().info("Camera feed acquired. Running detection...")                                                                                                           
                                                                                                                                                                                        
        # Detect objects                                                                                                                                                               
        detections, debug_img = detect_objects(self.latest_frame)                                                                                                                      
        self.get_logger().info(f"Detected {len(detections)} objects.")                                                                                                                 
                                                                                                                                                                                        
        # Show what was detected                                                                                                                                                       
        cv2.imshow("Detected objects", debug_img)                                                                                                                                      
        cv2.waitKey(2000)   # show for 2 seconds                                                                                                                                       
                                                                                                                                                                                        
        if not detections:                                                                                                                                                             
            self.get_logger().warn("No objects detected! Exiting.")                                                                                                                    
            return                                                                                                                                                                     
                                                                                                                                                                                        
        # Process each detection                                                                                                                                                       
        for obj in detections:                                                                                                                                                         
            color = obj["color"]                                                                                                                                                       
            cx, cy = obj["cx"], obj["cy"]                                                                                                                                              
                                                                                                                                                                                        
            # Transform pixel → world                                                                                                                                                  
            wx, wy = self.pixel_to_world(cx, cy)                                                                                                                                       
            self.get_logger().info(                                                                                                                                                    
                f"{color}: pixel ({cx},{cy}) → world ({wx:.3f}, {wy:.3f})"
            )

            # Move arm to that position
            self.move_to_object(wx, wy, color)

            # Pause briefly before next object
            import time; time.sleep(1.0)

        self.get_logger().info("All objects visited! Pipeline complete.")
        cv2.destroyAllWindows()


def main():
    rclpy.init()
    node = PickAndPlaceNode()

    try:
        node.run_pipeline()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
