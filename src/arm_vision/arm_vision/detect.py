#!/usr/bin/env python3                                                                                                                                                                 
"""                                                                                                                                                                                    
detect.py — Detect colored cubes in the overhead camera feed.                                                                                                                          
                                                                                                                                                                                        
Pipeline per frame:                                                                                                                                                                    
    BGR image → convert to HSV → threshold by color range (mask)                                                                                                                         
    → find contours → filter small ones → compute centroid via moments                                                                                                                   
    → draw on debug image → publish debug image                                                                                                                                          
                                                                                                                                                                                        
Run with Gazebo running:                                                                                                                                                               
    python3 detect.py                                                                                                                                                                    
"""                                                                                                                                                                                    
                                                                                                                                                                                        
import rclpy                                                                                                                                                                           
from rclpy.node import Node                                                                                                                                                            
from sensor_msgs.msg import Image                                                                                                                                                      
from cv_bridge import CvBridge                                                                                                                                                         
import cv2                                                                                                                                                                             
import numpy as np                                                                                                                                                                     
                                                                                                                                                                                        
# -------------------------------------------------------                                                                                                                              
# HSV color ranges for each cube                                                                                                                                                       
# Format: (lower_bound, upper_bound) — both are [H, S, V]                                                                                                                              
# H: 0-179, S: 0-255, V: 0-255  (OpenCV's scale)                                                                                                                                       
# -------------------------------------------------------                                                                                                                              
COLOR_RANGES = {                                                                                                                                                                       
    "red":    (np.array([0,   150, 150]), np.array([10,  255, 255])),                                                                                                                  
    "green":  (np.array([50,  150, 150]), np.array([80,  255, 255])),                                                                                                                  
    "blue":   (np.array([110, 150, 150]), np.array([130, 255, 255])),                                                                                                                  
    "yellow": (np.array([25,  150, 150]), np.array([35,  255, 255])),                                                                                                                  
}                                                                                                                                                                                      
                                                                                                                                                                                        
# Color for drawing — BGR format                                                                                                                                                       
DRAW_COLOR = {                                                                                                                                                                         
    "red":    (0, 0, 255),                                                                                                                                                             
    "green":  (0, 255, 0),                                                                                                                                                             
    "blue":   (255, 0, 0),                                                                                                                                                             
    "yellow": (0, 255, 255),                                                                                                                                                           
}                                                                                                                                                                                      
                                                                                                                                                                                        
# Minimum contour area in pixels — filters out noise                                                                                                                                   
MIN_AREA = 50                                                                                                                                                                          
                                                                                                                                                                                        
                                                                                                                                                                                        
def detect_objects(bgr_frame):                                                                                                                                                         
    """                                                                                                                                                                                
    Takes a BGR image, returns list of detected objects:                                                                                                                               
        [{"color": str, "cx": int, "cy": int, "area": float}, ...]                                                                                                                       
    Also returns a debug image with detections drawn on it.                                                                                                                            
    """                                                                                                                                                                                
    # Step 1: Convert BGR → HSV                                                                                                                                                        
    hsv = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2HSV)                                                                                                                                   
                                                                                                                                                                                        
    detections = []                                                                                                                                                                    
    debug_img = bgr_frame.copy()                                                                                                                                                       
                                                                                                                                                                                        
    for color_name, (lower, upper) in COLOR_RANGES.items():                                                                                                                            
                                                                                                                                                                                        
        # Step 2: Create a binary mask — white where color matches, black elsewhere                                                                                                    
        mask = cv2.inRange(hsv, lower, upper)                                                                                                                                          
                                                                                                                                                                                        
        # Step 3: Find contours in the mask                                                                                                                                            
        # RETR_EXTERNAL: only outermost contours                                                                                                                                       
        # CHAIN_APPROX_SIMPLE: compress horizontal/vertical segments                                                                                                                   
        contours, _ = cv2.findContours(                                                                                                                                                
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE                                                                                                                           
        )                                                                                                                                                                              
                                                                                                                                                                                        
        for contour in contours:                                                                                                                                                       
            area = cv2.contourArea(contour)                                                                                                                                            
                                                                                                                                                                                        
            # Step 4: Filter noise — skip tiny contours                                                                                                                                
            if area < MIN_AREA:                                                                                                                                                        
                continue                                                                                                                                                               
                                                                                                                                                                                        
            # Step 5: Compute centroid using image moments                                                                                                                             
            M = cv2.moments(contour)                                                                                                                                                   
            if M["m00"] == 0:                                                                                                                                                          
                continue  # avoid division by zero                                                                                                                                     
                                                                                                                                                                                        
            # m00 = area, m10 = sum of x*pixel, m01 = sum of y*pixel                                                                                                                   
            cx = int(M["m10"] / M["m00"])                                                                                                                                              
            cy = int(M["m01"] / M["m00"])                                                                                                                                              
                                                                                                                                                                                        
            detections.append({                                                                                                                                                        
                "color": color_name,                                                                                                                                                   
                "cx": cx,                                                                                                                                                              
                "cy": cy,                                                                                                                                                              
                "area": area                                                                                                                                                           
            })                                                                                                                                                                         
                                                                                                                                                                                        
            # Step 6: Draw on debug image                                                                                                                                              
            draw_col = DRAW_COLOR[color_name]                                                                                                                                          
            cv2.circle(debug_img, (cx, cy), 8, draw_col, -1)                                                                                                                           
            cv2.drawContours(debug_img, [contour], -1, draw_col, 2)                                                                                                                    
            cv2.putText(debug_img,                                                                                                                                                     
                        f"{color_name} ({cx},{cy})",                                                                                                                                   
                        (cx + 10, cy - 10),                                                                                                                                            
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, draw_col, 1)                                                                                                                    
                                                                                                                                                                                        
    return detections, debug_img                                                                                                                                                       
                                                                                                                                                                                        
                                                                                                                                                                                        
class DetectNode(Node):                                                                                                                                                                
                                                                                                                                                                                        
    def __init__(self):                                                                                                                                                                
        super().__init__('detect_node')                                                                                                                                                
        self.bridge = CvBridge()                                                                                                                                                       
                                                                                                                                                                                        
        self.sub = self.create_subscription(                                                                                                                                           
            Image, '/overhead_cam/image_raw',                                                                                                                                          
            self.image_callback, 10                                                                                                                                                    
        )                                                                                                                                                                              
        self.get_logger().info("Detection node started. Press 'q' to quit.")                                                                                                           
                                                                                                                                                                                        
    def image_callback(self, msg):                                                                                                                                                     
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')                                                                                                                
                                                                                                                                                                                        
        detections, debug_img = detect_objects(frame)                                                                                                                                  
                                                                                                                                                                                        
        # Print detections to terminal                                                                                                                                                 
        if detections:                                                                                                                                                                 
            for d in detections:                                                                                                                                                       
                self.get_logger().info(                                                                                                                                                
                    f"  {d['color']:7s}: pixel ({d['cx']:3d}, {d['cy']:3d})  area={d['area']:.0f}"
                )

        cv2.imshow("Detections", debug_img)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = DetectNode()

    print("\nLook at the 'Detections' window.")
    print("Colored circles = detected cube centroids.")
    print("Press Ctrl+C to quit.\n")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass 

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
