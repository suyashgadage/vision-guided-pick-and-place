#!/usr/bin/env python3                                                                                                                                                                 
"""                                                                                                                                                                                    
calibrate.py — Compute the homography matrix H.                                                                                                                                        
                                                                                                                                                                                        
How it works:                                                                                                                                                                          
    1. Subscribe to the overhead camera topic                                                                                                                                            
    2. Display the image in a window                                                                                                                                                     
    3. You click on each calibration marker (cube center) in the image                                                                                                                   
    4. Those pixel (u,v) clicks are matched to their known world (x,y) positions                                                                                                         
    5. cv2.findHomography() solves for the 3x3 matrix H                                                                                                                                  
    6. H is saved to H.npy for use by all other scripts                                                                                                                                  
                                                                                                                                                                                        
Run with both Gazebo running:                                                                                                                                                          
    python3 calibrate.py                                                                                                                                                                 
"""                                                                                                                                                                                    
                                                                                                                                                                                        
import rclpy                                                                                                                                                                           
from rclpy.node import Node                                                                                                                                                            
from sensor_msgs.msg import Image                                                                                                                                                      
from cv_bridge import CvBridge                                                                                                                                                         
import cv2                                                                                                                                                                             
import numpy as np                                                                                                                                                                     
                                                                                                                                                                                        
# -------------------------------------------------------                                                                                                                              
# KNOWN WORLD COORDINATES (from our SDF file, in meters)                                                                                                                               
# Order matters — you must click the cubes in this SAME order                                                                                                                          
# -------------------------------------------------------                                                                                                                              
WORLD_POINTS = np.array([                                                                                                                                                              
    [0.30, -0.10],   # red_cube                                                                                                                                                        
    [0.50, -0.35],   # green_cube                                                                                                                                                      
    [0.18,  0.22],   # blue_cube                                                                                                                                                       
    [0.45,  0.25],   # yellow_cube                                                                                                                                                     
], dtype=np.float32)                                                                                                                                                                   
                                                                                                                                                                                        
# We'll collect pixel clicks here                                                                                                                                                      
pixel_points = []                                                                                                                                                                      
current_frame = None   # holds the latest camera image                                                                                                                                 
                                                                                                                                                                                        
                                                                                                                                                                                        
def mouse_callback(event, x, y, flags, param):                                                                                                                                         
    """Called whenever the mouse does something in the OpenCV window."""                                                                                                               
    global pixel_points, current_frame                                                                                                                                                 
                                                                                                                                                                                        
    if event == cv2.EVENT_LBUTTONDOWN:                                                                                                                                                 
        # Left-click: record this pixel coordinate                                                                                                                                     
        pixel_points.append([x, y])                                                                                                                                                    
        print(f"  Clicked point {len(pixel_points)}: pixel ({x}, {y})")                                                                                                                
                                                                                                                                                                                        
        # Draw a circle and number at the clicked point for visual feedback                                                                                                            
        cv2.circle(current_frame, (x, y), 6, (0, 255, 255), -1)                                                                                                                        
        cv2.putText(current_frame, str(len(pixel_points)),                                                                                                                             
                    (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX,                                                                                                                          
                    0.6, (0, 255, 255), 2)                                                                                                                                             
        cv2.imshow("Calibration", current_frame)                                                                                                                                       
                                                                                                                                                                                        
                                                                                                                                                                                        
class CalibrateNode(Node):                                                                                                                                                             
                                                                                                                                                                                        
    def __init__(self):                                                                                                                                                                
        super().__init__('calibrate_node')                                                                                                                                             
        self.bridge = CvBridge()                                                                                                                                                       
                                                                                                                                                                                        
        # Subscribe to the overhead camera                                                                                                                                             
        self.sub = self.create_subscription(                                                                                                                                           
            Image,                                                                                                                                                                     
            '/overhead_cam/image_raw',                                                                                                                                                 
            self.image_callback,                                                                                                                                                       
            10                                                                                                                                                                         
        )                                                                                                                                                                              
        self.get_logger().info("Waiting for camera feed...")                                                                                                                           
                                                                                                                                                                                        
    def image_callback(self, msg):                                                                                                                                                     
        """Receives each camera frame and updates current_frame."""                                                                                                                    
        global current_frame                                                                                                                                                           
        # CvBridge converts ROS Image message → OpenCV numpy array (BGR)                                                                                                               
        current_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')                                                                                                        
                                                                                                                                                                                        
                                                                                                                                                                                        
def main():                                                                                                                                                                            
    global current_frame, pixel_points                                                                                                                                                 
                                                                                                                                                                                        
    rclpy.init()                                                                                                                                                                       
    node = CalibrateNode()                                                                                                                                                             
                                                                                                                                                                                        
    # ---- Wait until we have a frame ----                                                                                                                                             
    print("Waiting for first camera frame...")                                                                                                                                         
    while rclpy.ok() and current_frame is None:                                                                                                                                        
        rclpy.spin_once(node, timeout_sec=0.1)                                                                                                                                         
    print("Camera feed received! Opening calibration window.")                                                                                                                         
                                                                                                                                                                                        
    # ---- Set up the OpenCV window and mouse callback ----                                                                                                                            
    cv2.namedWindow("Calibration")                                                                                                                                                     
    cv2.setMouseCallback("Calibration", mouse_callback)                                                                                                                                
                                                                                                                                                                                        
    print("\n=== CALIBRATION INSTRUCTIONS ===")                                                                                                                                        
    print(f"Click on the CENTER of each cube in this order:")                                                                                                                          
    print(f"  1. RED cube    → world ({WORLD_POINTS[0]})")                                                                                                                             
    print(f"  2. GREEN cube  → world ({WORLD_POINTS[1]})")                                                                                                                             
    print(f"  3. BLUE cube   → world ({WORLD_POINTS[2]})")                                                                                                                             
    print(f"  4. YELLOW cube → world ({WORLD_POINTS[3]})")                                                                                                                             
    print(f"Press 'c' to compute H after clicking all 4 points.")                                                                                                                      
    print(f"Press 'r' to reset and start over.")                                                                                                                                       
    print(f"Press 'q' to quit.\n")                                                                                                                                                     
                                                                                                                                                                                        
    while rclpy.ok():                                                                                                                                                                  
        rclpy.spin_once(node, timeout_sec=0.01)                                                                                                                                        
                                                                                                                                                                                        
        if current_frame is not None:                                                                                                                                                  
            # Show a copy so our drawings persist between frames                                                                                                                       
            display = current_frame.copy()                                                                                                                                             
                                                                                                                                                                                        
            # Show how many points collected so far                                                                                                                                    
            cv2.putText(display,                                                                                                                                                       
                        f"Points: {len(pixel_points)}/4  |  r=reset  c=compute  q=quit",                                                                                               
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)                                                                                                     
            cv2.imshow("Calibration", display)                                                                                                                                         
                                                                                                                                                                                        
        key = cv2.waitKey(1) & 0xFF                                                                                                                                                    
                                                                                                                                                                                        
        if key == ord('q'):                                                                                                                                                            
            print("Quitting.")                                                                                                                                                         
            break                                                                                                                                                                      
                                                                                                                                                                                        
        elif key == ord('r'):                                                                                                                                                          
            # Reset — clear all collected clicks                                                                                                                                       
            pixel_points = []                                                                                                                                                          
            print("Reset! Click the 4 cubes again.")                                                                                                                                   
                                                                                                                                                                                        
        elif key == ord('c'):                                                                                                                                                          
            # Compute homography                                                                                                                                                       
            if len(pixel_points) < 4:                                                                                                                                                  
                print(f"Need 4 points, only have {len(pixel_points)}. Keep clicking!")                                                                                                 
                continue

            pts_px = np.array(pixel_points[:4], dtype=np.float32)
            pts_world = WORLD_POINTS

            print("\nPixel points collected:")
            for i, (px, wd) in enumerate(zip(pts_px, pts_world)):
                print(f"  {i+1}: pixel {px}  →  world {wd}")

            # THE KEY LINE — compute the homography matrix
            H, mask = cv2.findHomography(pts_px, pts_world)

            print(f"\nHomography matrix H:\n{H}")
            print(f"\nInlier mask: {mask.ravel()}")

            # Save to file
            np.save("H.npy", H)
            print("\n✅ H saved to H.npy")
            print("You can now run validate.py to check the accuracy.")
            break

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
