import rclpy
from rclpy.node import Node
import cv2
from cv_bridge import CvBridge
import numpy as np

from sensor_msgs.msg import Image
from sensor_msgs.msg import CameraInfo 


class CamRectNode(Node):

    def __init__(self):
        super().__init__('camera_rectifier')
        self.img_subscription = self.create_subscription(Image,'camera/color/image_raw',self.image_callback, 10)
        self.info_subscription = self.create_subscription(CameraInfo,'camera/color/camera_info',self.info_callback, 10)

        #TODO, put under camera/ ?
        self.img_publisher = self.create_publisher(Image, 'image_rect', 10)
        self.info_publisher = self.create_publisher(CameraInfo, 'info_rect', 10)
        self.test_publisher = self.create_publisher(CameraInfo, 'info_test', 10)

        self.info = None
        self.bridge = CvBridge()


    def info_callback(self, info):

        # Info shouldn't change, can just store a "latest version" to use
        self.info = info

    def image_callback(self, img):

        if not self.info:
            return 

        K = np.array(self.info.k) # intrinsic matrix
        K = K.reshape(3,3)
        D = np.array(self.info.d) # distortion matrix
        w,h = img.width, img.height # use incoming img wxh, should be the same as camera info


        # TODO: put in init, should only need to run once
        # Get rectified image mapping
        new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (w,h), 1, (w,h)) 
        mapx, mapy = cv2.initUndistortRectifyMap(K, D, None, new_K, (w, h), cv2.CV_32FC1)

        cv_input_img = self.bridge.imgmsg_to_cv2(img, desired_encoding=img.encoding)#"passthrough")
        cv_rect_img = cv2.remap(cv_input_img, mapx, mapy, cv2.INTER_LINEAR)
        rect_img = self.bridge.cv2_to_imgmsg(cv_rect_img, encoding=img.encoding)#"passthrough")

        rect_info = self.info
        rect_info.k = new_K.reshape(9)

        ts = self.get_clock().now().to_msg()

        # Convert to a ROS message (e.g., for std_msgs.msg.Header)
        #time_msg = now.to_msg()
        rect_img.header.stamp = ts
        rect_info.header.stamp = ts

        self.img_publisher.publish(rect_img)
        self.info_publisher.publish(rect_info)
        self.test_publisher.publish(self.info)




def main(args=None):
    rclpy.init(args=args)

    camera_rectifier = CamRectNode()

    rclpy.spin(camera_rectifier)

    camera_rectifier.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()