#!/usr/bin/env python3                                                                                                                                                                 
"""                                                                                                                                                                                    
validate.py — Test how accurate our homography matrix H is.                                                                                                                            
                                                                                                                                                                                        
Strategy:                                                                                                                                                                              
    - Load H from H.npy                                                                                                                                                                  
    - Click a point in the camera image                                                                                                                                                  
    - H transforms that pixel → predicted world (x, y)                                                                                                                                   
    - You manually compare against the known world position                                                                                                                              
    - We compute the error in centimeters                                                                                                                                                
                                                                                                                                                                                        
Run with Gazebo running:                                                                                                                                                               
    python3 validate.py                                                                                                                                                                  
"""                                                                                                                                                                                    
                                                                                                                                                                                        
import rclpy                                                                                                                                                                           
from rclpy.node import Node                                                                                                                                                            
from sensor_msgs.msg import Image                                                                                                                                                      
from cv_bridge import CvBridge                                                                                                                                                         
import cv2                                                                                                                                                                             
import numpy as np                                                                                                                                                                     
                                                                                                                                                                                        
# Load the homography we computed                                                                                                                                                      
H = np.load("H.npy")                                                                                                                                                                   
print(f"Loaded H:\n{H}\n")                                                                                                                                                             
                                                                                                                                                                                        
current_frame = None                                                                                                                                                                   
bridge = CvBridge()                                                                                                                                                                    
                                                                                                                                                                                        
                                                                                                                                                                                        
def mouse_callback(event, x, y, flags, param):                                                                                                                                         
    if event == cv2.EVENT_LBUTTONDOWN:                                                                                                                                                 
        # Transform pixel → world using H                                                                                                                                              
        # cv2.perspectiveTransform needs shape (1, 1, 2)                                                                                                                               
        pixel = np.array([[[x, y]]], dtype=np.float32)                                                                                                                                 
        world = cv2.perspectiveTransform(pixel, H)                                                                                                                                     
        wx, wy = world[0][0]                                                                                                                                                           
                                                                                                                                                                                        
        print(f"\nPixel clicked : ({x}, {y})")                                                                                                                                         
        print(f"Predicted world: ({wx:.4f}, {wy:.4f}) meters")                                                                                                                         
        print(f"Now measure the actual world position of that point")                                                                                                                  
        print(f"and compute: error = sqrt((pred_x - true_x)² + (pred_y - true_y)²)")                                                                                                   
                                                                                                                                                                                        
        # Draw on image                                                                                                                                                                
        cv2.circle(current_frame, (x, y), 6, (0, 255, 255), -1)                                                                                                                        
        cv2.putText(current_frame,                                                                                                                                                     
                    f"({wx:.3f}, {wy:.3f})m",                                                                                                                                          
                    (x + 8, y - 8),                                                                                                                                                    
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)                                                                                                                   
        cv2.imshow("Validation", current_frame)                                                                                                                                        
                                                                                                                                                                                        
                                                                                                                                                                                        
class ValidateNode(Node):                                                                                                                                                              
    def __init__(self):                                                                                                                                                                
        super().__init__('validate_node')                                                                                                                                              
        self.sub = self.create_subscription(                                                                                                                                           
            Image, '/overhead_cam/image_raw',                                                                                                                                          
            self.image_callback, 10)                                                                                                                                                   
                                                                                                                                                                                        
    def image_callback(self, msg):                                                                                                                                                     
        global current_frame                                                                                                                                                           
        current_frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')                                                                                                             
                                                                                                                                                                                        
                                                                                                                                                                                        
def main():                                                                                                                                                                            
    global current_frame                                                                                                                                                               
                                                                                                                                                                                        
    rclpy.init()                                                                                                                                                                       
    node = ValidateNode()                                                                                                                                                              
                                                                                                                                                                                        
    print("Waiting for camera feed...")                                                                                                                                                
    while rclpy.ok() and current_frame is None:                                                                                                                                        
        rclpy.spin_once(node, timeout_sec=0.1)                                                                                                                                         
                                                                                                                                                                                        
    cv2.namedWindow("Validation")                                                                                                                                                      
    cv2.setMouseCallback("Validation", mouse_callback)                                                                                                                                 
                                                                                                                                                                                        
    print("\n=== VALIDATION INSTRUCTIONS ===")                                                                                                                                         
    print("Click on any known point in the image.")                                                                                                                                    
    print("The script prints the predicted world (x, y).")                                                                                                                             
    print("Compare against the known SDF position — that error is your accuracy.")                                                                                                     
    print("Press 'q' to quit.\n")                                                                                                                                                      
                                                                                                                                                                                        
    # Known test points (from SDF) — click these and verify                                                                                                                            
    print("Suggested test points (click their centers):")                                                                                                                              
    print("  Red cube    → should predict (0.30, -0.10)")                                                                                                                              
    print("  Green cube  → should predict (0.50, -0.35)")
    print("  Blue cube   → should predict (0.18,  0.22)")
    print("  Yellow cube → should predict (0.45,  0.25)")
    print("  Also try clicking the TABLE CORNERS to test outside calibration points!\n")

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        if current_frame is not None:
            cv2.imshow("Validation", current_frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
