import rclpy
from rclpy.node import Node
import cv2
from cv_bridge import CvBridge
import numpy as np
import pickle
import math

from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, CameraInfo, Joy
from tf2_msgs.msg import TFMessage

class ProcessedImage():

    def __init__(self):
        self.bridge = CvBridge()
        self.processed = False
    
    def process_info(self, info_msg):
        self.info_msg = info_msg
        K = np.array(self.info_msg.k) 
        self.K = K.reshape(3,3) # intrinsic matrix
        self.D = np.array(self.info_msg.d) # distortion matrix
        self.width,self.height = info_msg.width, info_msg.height 

    def process_image(self,  img_msg):
        self.img_msg = img_msg
        self.cv_img = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding=img_msg.encoding)#"passthrough")

    def process_tf(self, tf):
        self.tf = tf
        # we should only have one transform cause we're only working with one april tag
        self.trans = tf.transforms[0].transform.translation
        self.qt = tf.transforms[0].transform.rotation

        self.t = np.array([self.trans.x,self.trans.y,self.trans.z])

        # change from quarternion to axis-angle
        qt = self.qt
        theta = 2*math.acos(qt.w)
        scale = theta/math.sqrt(1-qt.w*qt.w)
        x = qt.x*scale
        y = qt.y*scale
        z = qt.z*scale

        self.rvec = np.array([x,y,z])
        self.R,_ = cv2.Rodrigues(self.rvec)

        # put together full transform
        T = np.zeros((4,4))
        T[3,3] = 1
        T[0:3,0:3] = self.R
        T[:3,3] = self.t
        self.T = T

    def process(self, info_msg, img_msg, tf):
        self.process_info(info_msg)
        self.process_image(img_msg)
        self.process_tf(tf)
        self.processed = True


class StereoNode(Node):

    def __init__(self):
        super().__init__('stereo_node')
        self.img_subscription = Subscriber(self, Image,'camera/color/image_raw', 10)
        self.info_subscription = Subscriber(self, CameraInfo,'camera/color/camera_info', 10)
        self.tf_subscription = Subscriber(self, TFMessage,'tf', 10)
        self.joy_subscription = Subscriber(self, Joy,'joy', 10)

        # use aprroximate time cause tf will have sight delay from computation 
        self.sync = ApproximateTimeSynchronizer([self.info_subscription, self.img_subscription, self.tf_subscription, self.joy_subscription], 10, 0.1, allow_headerless=True)
        self.sync.registerCallback(self.SyncCallback)

        self.stereo_publisher = self.create_publisher(Image, 'stereo_img', 10)

        self.imgL_pub = self.create_publisher(Image, 'imgL', 10)
        self.rect_imgL_pub = self.create_publisher(Image, 'imgL_rect', 10)

        self.imgR_pub = self.create_publisher(Image, 'imgR', 10)
        self.rect_imgR_pub = self.create_publisher(Image, 'imgR_rect', 10)

        self.pimg1 = ProcessedImage()
        self.pimg2 = ProcessedImage()


    def SyncCallback(self, info, img, tf, joy):

        # Do nothing if we can't get transform from april tag
        if len(tf.transforms) == 0:
            return

        if joy.buttons[0] == 1:
            self.pimg1.process(info,img,tf)
            pickle.dump(self.pimg1, open('imgR.pkl', 'wb'))
            print("saved image")

        # Don't start unless we have our base right image
        if not self.pimg1.processed:
            return


        self.pimg2.process(info,img,tf)

        pimgR = self.pimg1
        pimgL = self.pimg2


        width,height = pimgR.width, pimgR.height


        T = pimgL.T@np.linalg.inv(pimgR.T)
        R = T[0:3,0:3]
        t = T[:3,3]

        rvec,_ = cv2.Rodrigues(R)
        print("t", t)
        print("rvec", rvec)

        # Don't want to try and get stereo from the same image (x ~= 0), it will break stereoRectify
        if t[0] < 0.005:
            return


        #R = np.eye(3)
        #t = np.array([0.02, 0,0])
        r1, r2, p1, p2, q, roi1, roi2 = cv2.stereoRectify(pimgL.K, pimgL.D, pimgR.K, pimgR.D, (width, height),R,t)


        map1x, map1y = cv2.initUndistortRectifyMap(pimgL.K,pimgL.D, r1, p1, (width, height), cv2.CV_32FC1)#, pimgL.img_msg.encoding)
        cv_imgL_rect = cv2.remap(pimgL.cv_img, map1x, map1y, cv2.INTER_LINEAR,cv2.BORDER_CONSTANT)

        map2x, map2y = cv2.initUndistortRectifyMap(pimgR.K,pimgR.D, r2, p2, (width, height), cv2.CV_32FC1)#, CpimgR.img_msg.encoding)
        cv_imgR_rect = cv2.remap(pimgR.cv_img, map2x, map2y, cv2.INTER_LINEAR,cv2.BORDER_CONSTANT)

        # TODO: move conversion to gray up?
        cv_imgL_rect = cv2.cvtColor(cv_imgL_rect, cv2.COLOR_RGB2GRAY)
        cv_imgR_rect = cv2.cvtColor(cv_imgR_rect, cv2.COLOR_RGB2GRAY)

        stereo = cv2.StereoSGBM_create()
        stereo.setMinDisparity(0)
        stereo.setNumDisparities(14*16)
        stereo.setDisp12MaxDiff(20)
        stereo.setBlockSize(7)
        #disparity = stereo.compute(cv_imgL_rect, cv_imgR_rect)
        disparity = stereo.compute(pimgL.cv_img, pimgR.cv_img)


        imgL_rect = pimgL.bridge.cv2_to_imgmsg(cv_imgL_rect, encoding='mono8')
        imgR_rect = pimgR.bridge.cv2_to_imgmsg(cv_imgR_rect, encoding='mono8')


        valid_mask = disparity >= 0
        disparity_clean = np.where(valid_mask, disparity, 0.0)
        disparity_clean = np.uint8(disparity_clean)
        disparity_msg = pimgR.bridge.cv2_to_imgmsg(disparity_clean, encoding='mono8')


        self.imgL_pub.publish(pimgL.img_msg)
        self.rect_imgL_pub.publish(imgL_rect)

        self.imgR_pub.publish(pimgR.img_msg)
        self.rect_imgR_pub.publish(imgR_rect)

        self.stereo_publisher.publish(disparity_msg)


def main(args=None):
    rclpy.init(args=args)

    stereo_node = StereoNode()

    rclpy.spin(stereo_node)

    stereo_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()