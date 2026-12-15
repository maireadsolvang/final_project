import rclpy
from rclpy.node import Node
import cv2
from cv_bridge import CvBridge
import numpy as np
import pickle

from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, CameraInfo, Joy
from tf2_msgs.msg import TFMessage

class ProcessedImage():

    def __init__(self):
        self.bridge = CvBridge()
    
    def process_info(self, info_msg):

        self.info_msg = info_msg
        K = np.array(self.info_msg.k) 
        self.K = K.reshape(3,3) # intrinsic matrix
        self.D = np.array(self.info_msg.d) # distortion matrix
        self.width,self.height = info_msg.width, info_msg.height 

    def process_image(self,  img_msg):
        self.img_msg = img_msg
        self.cv_img = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding=img_msg.encoding)#"passthrough")

    def set_tf(self, tf):
        self.tf = tf
        # we should only have one transform cause we're only working with one april tag
        self.T = tf.transforms[0].transform.translation
        self.R = tf.transforms[0].transform.rotation


class StereoNode(Node):

    def __init__(self):
        super().__init__('camera_rectifier')
        self.img_subscription = Subscriber(self, Image,'camera/color/image_raw', 10)
        self.info_subscription = Subscriber(self, CameraInfo,'camera/color/camera_info', 10)
        self.tf_subscription = Subscriber(self, TFMessage,'tf', 10)
        self.joy_subscription = Subscriber(self, Joy,'joy', 10)

        # use aprroximate time cause tf will have sight delay from computation TODO: find a way to fix this? Change max delay of 0.1?
        # TODO: try to get format working with tf instead of headerless?
        self.sync = ApproximateTimeSynchronizer([self.info_subscription, self.img_subscription, self.tf_subscription, self.joy_subscription], 10, 0.1, allow_headerless=True)
        self.sync.registerCallback(self.SyncCallback)

        self.stereo_publisher = self.create_publisher(Image, 'image_rect', 10)

        self.info = None
        self.pimg1 = ProcessedImage()
        self.pimg2 = ProcessedImage()


    def SyncCallback(self, info, img, tf, joy):

        # Do nothing if we can't get transform from april tag
        if len(tf.transforms) == 0:
            return

        if joy.buttons[0] == 1:
            self.pimg1.process_info(info)
            self.pimg1.process_image(img)
            self.pimg1.set_tf(tf)
            pickle.dump(self.pimg1, open('imgR.pkl', 'wb'))
            print("saved image")


        self.pimg2.process_info(info)
        self.pimg2.process_image(img)
        #self.pimg2.set_tf(tf)

        #self.set_left_right()

        '''        
        r1, r2, p1, p2, q, roi1, roi2 = cv2.stereoRectify(self.left.K, self.left.D, self.right.K, self.right.D, (info.width, info.height),R,T)

        map1x, map1y = cv2.initUndistortRectifyMap(
            cameraMatrix=k_left,
            distCoeffs=d_left,
            R=r1,
            newCameraMatrix=p1,
            size=(img_width, img_height),
            m1type=cv2.CV_32FC1)

        map2x, map2y = cv2.initUndistortRectifyMap(
            cameraMatrix=k_right,
            distCoeffs=d_right,
            R=r2,
            newCameraMatrix=p2,
            size=(img_width, img_height),
            m1type=cv2.CV_32FC1)
        img1_rect = cv2.remap(img1, map1x, map1y, cv2.INTER_LINEAR,cv2.BORDER_CONSTANT)
        img2_rect = cv2.remap(img2, map2x, map2y, cv2.INTER_LINEAR,cv2.BORDER_CONSTANT)
        '''

    def set_left_right(self):
        if self.pimg1.T.x > self.pimg2.T.x:
            self.left = self.pimg2
            self.right = self.pimg1
        else:
            self.left = self.pimg1
            self.right = self.pimg2


def main(args=None):
    rclpy.init(args=args)

    stereo_node = StereoNode()

    rclpy.spin(stereo_node)

    stereo_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()