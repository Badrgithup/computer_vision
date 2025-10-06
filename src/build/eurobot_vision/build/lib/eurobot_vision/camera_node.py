import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image

from cv_bridge import CvBridge

import cv2
import time

class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')  

        self.pub = self.create_publisher(Image, '/camera/image_raw', 10)

        self.bridge = CvBridge()

        self.cap = cv2.VideoCapture(0)

        if not self.cap.isOpened():
            self.get_logger().error("Cannot open camera")
            exit(1)

        self.fps = 10
        self.timer = self.create_timer(1.0/self.fps, self.capture_frame)  

    
    def capture_frame(self):
        ret, frame = self.cap.read()  #
        if not ret:
            self.get_logger().warning("Failed to capture frame")
            return

        
        cv2.imshow("Camera", frame)
        cv2.waitKey(1)  

        ros_image = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

        self.pub.publish(ros_image)


def main(args=None):
    rclpy.init(args=args)  
    node = CameraNode()    
    try:
        rclpy.spin(node)   
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()  
        cv2.destroyAllWindows()  
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()