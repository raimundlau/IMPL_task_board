#!/usr/bin/env python3
import cv2
import numpy as np
import os

# --- 1. Setup Parameters from Metadata ---
DEPTH_W, DEPTH_H = 424, 240 
intrinsics = {
    'fx': 957.6, 
    'fy': 957.6, 
    'ppx': 954.6, 
    'ppy': 538.992
}

# --- 2. Load Data ---
# Load raw depth (16-bit Z16 format)
depth_raw = np.fromfile('/home/impl-user/grp1/depth-pictures/depth_Depth.raw', dtype=np.uint16).reshape((DEPTH_H, DEPTH_W))
color_image_path = '/home/impl-user/grp1/depth-pictures/color_Color.png' 

if not os.path.exists(color_image_path):
    print(f"Error: '{color_image_path}' not found.")
else:
    color_img = cv2.imread(color_image_path)
    COLOR_H, COLOR_W = color_img.shape[:2]

    # Calculate Scaling Factors for Coordinate Mapping
    scale_x = DEPTH_W / COLOR_W
    scale_y = DEPTH_H / COLOR_H

    # --- 3. Board Localization (Bounding Box) ---
    gray = cv2.cvtColor(color_img, cv2.COLOR_BGR2GRAY)
    # Applying a threshold to isolate the darker task board from the background
    _, thresh = cv2.threshold(gray, 60, 255, cv2.THRESH_BINARY_INV)
    board_contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    if board_contours:
        # The board is assumed to be the largest contour in the frame
        board_cnt = max(board_contours, key=cv2.contourArea)
        bx, by, bw, bh = cv2.boundingRect(board_cnt)
        
        # Draw Blue Bounding Box for the Task Board
        cv2.rectangle(color_img, (bx, by), (bx + bw, by + bh), (255, 0, 0), 3)
        cv2.putText(color_img, "TASK BOARD", (bx, by - 10), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
        print(f"Board Bounding Box (Pixels): X={bx}, Y={by}, W={bw}, H={bh}")

    # --- 4. Button Detection & 3D Localization ---
    hsv = cv2.cvtColor(color_img, cv2.COLOR_BGR2HSV)
    masks = {
        'Red Button': cv2.inRange(hsv, np.array([0, 150, 100]), np.array([10, 255, 255])),
        'Blue Button': cv2.inRange(hsv, np.array([100, 200, 100]), np.array([130, 255, 220]))
    }

    print(f"\n{'Target':<15} | {'Pixel (U,V)':<12} | {'Depth (mm)':<10} | {'3D (X, Y, Z meters)':<20}")
    print("-" * 85)

    for name, mask in masks.items():
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            cnt = max(contours, key=cv2.contourArea)
            M = cv2.moments(cnt)
            if M["m00"] > 0:
                # Color Image Pixel coordinates
                u_c, v_c = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
                
                # Scaled Depth Image coordinates
                u_d = min(max(int(u_c * scale_x), 0), DEPTH_W - 1)
                v_d = min(max(int(v_c * scale_y), 0), DEPTH_H - 1)
                
                # 3D Math
                d_val = depth_raw[v_d, u_d]
                z = d_val / 1000.0 # Convert to meters
                # Use color pixel coordinates (u_c, v_c) because intrinsics match the color resolution (1920x1080)
                x = (u_c - intrinsics['ppx']) * z / intrinsics['fx']
                y = (v_c - intrinsics['ppy']) * z / intrinsics['fy']
                
                print(f"{name:<15} | ({u_c:>3}, {v_c:>3})   | {d_val:>8} | ({x:>6.3f}, {y:>6.3f}, {z:>6.3f})")
                
                # Draw Green Circles for Buttons
                cv2.circle(color_img, (u_c, v_c), 10, (0, 255, 0), -1)
                cv2.putText(color_img, name, (u_c + 15, v_c), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    # --- 5. Display Result ---
    cv2.imshow("Board and Button Localization", color_img)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
exit()
