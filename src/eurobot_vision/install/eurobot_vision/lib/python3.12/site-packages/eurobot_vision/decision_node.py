
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
import json

ARUCO_DICT = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters_create()

class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')

        
        self.sub_camera = self.create_subscription(
            Image, '/camera/image_raw', self.cb_image, 10
        )

        
        self.pub_aruco = self.create_publisher(Image, '/aruco_detection/image', 10)
        self.pub_object = self.create_publisher(Image, '/object_detection/image', 10)
        self.pub_metadata = self.create_publisher(String, '/decision/metadata', 10)

        
        self.bridge = CvBridge()

        # Obstacle color thresholds (HSV) - example: red objects
        self.lower_color = np.array([0, 120, 70])
        self.upper_color = np.array([10, 255, 255])

        # Parameters
        self.aruco_downscale = 2  # factor to downscale frame for quick ArUco detection
        self.obstacle_pixel_thresh = 500  # number of pixels to trigger obstacle detection

    def cb_image(self, msg: Image):
        # Convert ROS Image to OpenCV BGR
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame_h, frame_w = frame.shape[:2]

        # --- ArUco Detection ---
        small_frame = cv2.resize(frame, (frame_w // self.aruco_downscale, frame_h // self.aruco_downscale))
        gray = cv2.cvtColor(small_frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, ARUCO_DICT, parameters=ARUCO_PARAMS)

        aruco_detected = False
        aruco_id = -1
        aruco_pose = {"x": None, "y": None, "angle_deg": None}

        if ids is not None and len(ids) > 0:
            aruco_detected = True
            aruco_id = int(ids[0][0])
            # Estimate approximate pose in image coordinates (scaled back to full-res)
            corner_avg = np.mean(corners[0], axis=0) * self.aruco_downscale
            aruco_pose['x'] = float(corner_avg[0])
            aruco_pose['y'] = float(corner_avg[1])
            # Angle estimation: simplified, angle of line between first two corners
            dx = corners[0][0][1][0] - corners[0][0][0][0]
            dy = corners[0][0][1][1] - corners[0][0][0][1]
            aruco_pose['angle_deg'] = float(np.degrees(np.arctan2(dy, dx)))

            # Publish full frame to ArUco detection node
            self.pub_aruco.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
            cv2.putText(frame, f"ArUco ID: {aruco_id}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,0), 2)

        # --- Obstacle Detection (color + contour) ---
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_color, self.upper_color)
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        obstacle_detected = False
        object_info = {"shape": None, "color": None, "distance_cm": None}

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > self.obstacle_pixel_thresh:
                obstacle_detected = True
                # Simple shape detection: use contour approximation
                approx = cv2.approxPolyDP(cnt, 0.04 * cv2.arcLength(cnt, True), True)
                if len(approx) == 3:
                    object_info['shape'] = 'triangle'
                elif len(approx) == 4:
                    object_info['shape'] = 'rectangle'
                else:
                    object_info['shape'] = 'circle'

                # Color: average HSV in contour mask
                mask_obj = np.zeros(mask.shape, dtype=np.uint8)
                cv2.drawContours(mask_obj, [cnt], -1, 255, -1)
                mean_hsv = cv2.mean(hsv, mask=mask_obj)
                object_info['color'] = f"H:{int(mean_hsv[0])} S:{int(mean_hsv[1])} V:{int(mean_hsv[2])}"

                # Approximate distance (simple heuristic, depends on area calibration)
                object_info['distance_cm'] = float(1000 / (area + 1))  # example: bigger contour → closer

                # Draw contour and text
                x, y, w, h = cv2.boundingRect(cnt)
                cv2.rectangle(frame, (x,y), (x+w, y+h), (0,0,255), 2)
                cv2.putText(frame, object_info['shape'], (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,0,255), 2)

                # Forward frame to object detection node
                self.pub_object.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
                break  # only detect first large obstacle for simplicity

        # --- Publish metadata ---
        metadata = {
            "timestamp": self.get_clock().now().to_msg().sec,
            "aruco_detected": aruco_detected,
            "aruco_id": aruco_id,
            "aruco_pose": aruco_pose,
            "obstacle_detected": obstacle_detected,
            "object_info": object_info
        }
        self.pub_metadata.publish(String(data=json.dumps(metadata)))

        # Optional debug display
        cv2.imshow("Decision Node", frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
